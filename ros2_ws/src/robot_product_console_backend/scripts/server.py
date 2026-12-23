#!/usr/bin/env python3

import json
import logging
import math
import os
import threading
import urllib.error
import urllib.request
from collections import deque
from copy import deepcopy
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional

import rclpy
from ament_index_python.packages import get_package_share_directory
from flask import Flask, jsonify, render_template, request, send_from_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path as NavPath
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.qos import QoSProfile
from std_msgs.msg import Bool, Empty, Float32, String
from tf2_ros import Buffer, TransformException, TransformListener
from waitress.server import create_server


def iso_now() -> str:
    return datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")


def clamp_history(items: deque, limit: int = 20) -> List[Dict[str, Any]]:
    return list(items)[-limit:][::-1]


def yaw_to_quaternion(yaw: float) -> Dict[str, float]:
    half = yaw * 0.5
    return {
        "x": 0.0,
        "y": 0.0,
        "z": math.sin(half),
        "w": math.cos(half),
    }


def quaternion_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_log_level(level_value: Any) -> int:
    if isinstance(level_value, int):
        return level_value
    if isinstance(level_value, bytes):
        return int.from_bytes(level_value, byteorder="little", signed=False)
    if isinstance(level_value, str):
        try:
            return int(level_value)
        except ValueError:
            return 0
    try:
        return int(level_value)
    except (TypeError, ValueError):
        return 0


def read_meminfo() -> Dict[str, float]:
    result = {"memory_used_percent": 0.0, "memory_total_mb": 0.0, "memory_available_mb": 0.0}
    try:
        values: Dict[str, float] = {}
        with open("/proc/meminfo", "r", encoding="utf-8") as handle:
            for line in handle:
                key, raw = line.split(":", 1)
                values[key] = float(raw.strip().split()[0])
        total = values.get("MemTotal", 0.0)
        available = values.get("MemAvailable", 0.0)
        if total > 0:
            result["memory_used_percent"] = round((1.0 - available / total) * 100.0, 1)
            result["memory_total_mb"] = round(total / 1024.0, 1)
            result["memory_available_mb"] = round(available / 1024.0, 1)
    except OSError:
        pass
    return result


def get_public_dir() -> str:
    resolved = Path(__file__).resolve()
    symlink_path = resolved.parents[1] / "public"
    if symlink_path.exists():
        return str(symlink_path)
    return os.path.join(get_package_share_directory("robot_product_console_backend"), "public")


class ServerThread(threading.Thread):
    def __init__(self, app: Flask, host: str, port: int):
        super().__init__(daemon=True)
        self.app = app
        self.host = host
        self.port = port
        self._server = None

        self.log = logging.getLogger("waitress")
        self.log.setLevel(logging.INFO)
        if not self.log.handlers:
            handler = logging.StreamHandler()
            handler.setFormatter(
                logging.Formatter("[%(levelname)s] [%(asctime)s] [waitress]: %(message)s ")
            )
            self.log.addHandler(handler)

    def run(self):
        self._server = create_server(self.app, host=self.host, port=self.port)
        self._server.run()

    def shutdown(self):
        if self._server:
            self._server.close()


class RobotConsoleBridge(Node):
    def __init__(self):
        super().__init__("robot_product_console_backend")

        self.state_lock = threading.Lock()
        self._task_seq = 0
        self._prev_flags: Dict[str, bool] = {}

        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("port", 5055)
        self.declare_parameter("vizanti_port", 5000)
        self.declare_parameter("vizanti_path", "/")
        self.declare_parameter("robot_id", "scout-01")
        self.declare_parameter("map_name", "yuanqu")
        self.declare_parameter("robot_config_path", "/home/tom/Downloads/robot_config0430.json")
        self.declare_parameter("allow_remote_task_dispatch", True)
        self.declare_parameter("default_speed", 0.6)
        self.declare_parameter("auto_detour_enabled", True)
        self.declare_parameter("goal_topic", "/goal_pose")
        self.declare_parameter("pause_topic", "/pause_follow_path")
        self.declare_parameter("resume_topic", "/resume_follow_path")
        self.declare_parameter("stop_topic", "/stop_follow_path")
        self.declare_parameter("clear_topic", "/traj_clear_selected")
        self.declare_parameter("traj_next_topic", "/traj_next")
        self.declare_parameter("traj_execute_topic", "/traj_execute_selected")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("gps_quality_topic", "/gps/quality")
        self.declare_parameter("gps_rtk_available_topic", "/gps/rtk_available")
        self.declare_parameter("gps_status_text_topic", "/gps/status_text")
        self.declare_parameter("gps_diagnostic_topic", "/gps/diagnostic")
        self.declare_parameter("gps_fix_topic", "/gps/fix")
        self.declare_parameter("enable_rosout", False)
        self.declare_parameter("enable_tf_pose_lookup", False)
        self.declare_parameter("graph_refresh_sec", 10.0)
        self.declare_parameter("health_refresh_sec", 2.0)
        self.declare_parameter("pose_refresh_sec", 0.2)
        self.declare_parameter("rosout_flush_sec", 5.0)

        self.host = self.get_parameter("host").value
        self.enable_rosout = bool(self.get_parameter("enable_rosout").value)
        self.enable_tf_pose_lookup = bool(self.get_parameter("enable_tf_pose_lookup").value)
        self.graph_refresh_sec = float(self.get_parameter("graph_refresh_sec").value)
        self.health_refresh_sec = float(self.get_parameter("health_refresh_sec").value)
        self.pose_refresh_sec = float(self.get_parameter("pose_refresh_sec").value)
        self.rosout_flush_sec = float(self.get_parameter("rosout_flush_sec").value)
        self.port = int(self.get_parameter("port").value)
        self.vizanti_port = int(self.get_parameter("vizanti_port").value)
        self.vizanti_path = self.get_parameter("vizanti_path").value or "/"
        self.robot_config_path = self.get_parameter("robot_config_path").value
        self.tf_buffer = None
        self.tf_listener = None
        if self.enable_tf_pose_lookup:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)

        self.settings_state = {
            "robot_id": self.get_parameter("robot_id").value,
            "map_name": self.get_parameter("map_name").value,
            "default_speed": float(self.get_parameter("default_speed").value),
            "auto_detour_enabled": bool(self.get_parameter("auto_detour_enabled").value),
            "allow_remote_task_dispatch": bool(self.get_parameter("allow_remote_task_dispatch").value),
            "mqtt_reserved": False,
            "gps_reserved": False,
            "nav2_parameter_entry_reserved": True,
        }

        self.topic_map = {
            "goal_topic": self.get_parameter("goal_topic").value,
            "pause_topic": self.get_parameter("pause_topic").value,
            "resume_topic": self.get_parameter("resume_topic").value,
            "stop_topic": self.get_parameter("stop_topic").value,
            "clear_topic": self.get_parameter("clear_topic").value,
            "traj_next_topic": self.get_parameter("traj_next_topic").value,
            "traj_execute_topic": self.get_parameter("traj_execute_topic").value,
            "cmd_vel_topic": self.get_parameter("cmd_vel_topic").value,
            "gps_quality_topic": self.get_parameter("gps_quality_topic").value,
            "gps_rtk_available_topic": self.get_parameter("gps_rtk_available_topic").value,
            "gps_status_text_topic": self.get_parameter("gps_status_text_topic").value,
            "gps_diagnostic_topic": self.get_parameter("gps_diagnostic_topic").value,
            "gps_fix_topic": self.get_parameter("gps_fix_topic").value,
        }

        self.system_snapshot = {
            "online": False,
            "vizanti_http_ok": False,
            "ros_nodes": [],
            "cpu_load_1m": 0.0,
            "cpu_load_5m": 0.0,
            "cpu_load_15m": 0.0,
            "memory_used_percent": 0.0,
            "memory_total_mb": 0.0,
            "memory_available_mb": 0.0,
            "network_host": os.uname().nodename,
            "updated_at": iso_now(),
        }

        self.pose_state = {
            "frame": "odom",
            "x": 0.0,
            "y": 0.0,
            "z": 0.0,
            "yaw": 0.0,
            "source": "unavailable",
            "updated_at": None,
        }
        self.velocity_state = {
            "linear_x": 0.0,
            "linear_y": 0.0,
            "angular_z": 0.0,
            "speed": 0.0,
            "updated_at": None,
        }
        self.last_odom_wall_time = 0.0
        self.last_tf_wall_time = 0.0
        self.last_cmd_vel_wall_time = 0.0
        self.detour_active = False
        self.loop_status = ""
        self.traj_preview_points = 0
        self.local_plan_points = 0

        self.current_task: Optional[Dict[str, Any]] = None
        self.task_history: deque = deque(maxlen=50)
        self.operation_logs: deque = deque(maxlen=100)
        self.alerts: deque = deque(maxlen=100)
        self.ros_logs: deque = deque(maxlen=100)
        self._rosout_buffer: deque = deque(maxlen=100)
        self._graph_cache: List[str] = []
        self._graph_cache_ts = 0.0
        self._graph_cache_lock = threading.Lock()
        self._pose_lookup_order = [
            ("odom", "gimbal_yaw_fake"),
            ("odom", "base_footprint"),
            ("odom", "base_link"),
            ("map", "gimbal_yaw_fake"),
            ("map", "base_footprint"),
        ]
        self.config_summary = self._load_robot_config_summary(self.robot_config_path)
        self.gps_state = {
            "quality": None,
            "rtk_available": False,
            "status_text": "no gps observer data",
            "diagnostic": "",
            "gps_fix_available": False,
            "gps_source_topic": self.topic_map["gps_fix_topic"],
            "last_update_at": None,
        }

        self.goal_pub = self.create_publisher(PoseStamped, self.topic_map["goal_topic"], 10)
        self.pause_pub = self.create_publisher(Empty, self.topic_map["pause_topic"], 10)
        self.resume_pub = self.create_publisher(Empty, self.topic_map["resume_topic"], 10)
        self.stop_pub = self.create_publisher(Empty, self.topic_map["stop_topic"], 10)
        self.clear_pub = self.create_publisher(Empty, self.topic_map["clear_topic"], 10)
        self.traj_next_pub = self.create_publisher(Empty, self.topic_map["traj_next_topic"], 10)
        self.traj_execute_pub = self.create_publisher(Empty, self.topic_map["traj_execute_topic"], 10)
        self.cmd_vel_pub = self.create_publisher(Twist, self.topic_map["cmd_vel_topic"], 10)
        status_qos = QoSProfile(depth=1)

        self.create_subscription(Odometry, "/odom", self._odom_callback, status_qos)
        self.create_subscription(Odometry, "/aft_mapped_to_init", self._odom_callback, status_qos)
        self.create_subscription(Twist, self.topic_map["cmd_vel_topic"], self._cmd_vel_callback, status_qos)
        self.create_subscription(Bool, "/detour_manager/active", self._detour_callback, 20)
        self.create_subscription(String, "/loop/status", self._loop_status_callback, 20)
        self.create_subscription(NavPath, "/traj_preview", self._traj_preview_callback, 10)
        self.create_subscription(NavPath, "/local_plan", self._local_plan_callback, 10)
        if self.enable_rosout:
            self.create_subscription(Log, "/rosout", self._rosout_callback, 10)
            self.create_timer(self.rosout_flush_sec, self._flush_rosout_cache)
        self.create_subscription(Float32, self.topic_map["gps_quality_topic"], self._gps_quality_callback, 20)
        self.create_subscription(Bool, self.topic_map["gps_rtk_available_topic"], self._gps_rtk_callback, 20)
        self.create_subscription(String, self.topic_map["gps_status_text_topic"], self._gps_status_text_callback, 20)
        self.create_subscription(String, self.topic_map["gps_diagnostic_topic"], self._gps_diagnostic_callback, 20)

        if self.enable_tf_pose_lookup:
            self.create_timer(self.pose_refresh_sec, self._refresh_pose_from_tf)
        self.create_timer(self.health_refresh_sec, self._refresh_system_snapshot)
        self.create_timer(self.graph_refresh_sec, self._refresh_graph_cache)

        self._record_operation("Robot Product Console backend started.")

    def _load_robot_config_summary(self, path: str) -> Dict[str, Any]:
        summary = {
            "config_found": False,
            "map_topics": [],
            "goal_topic": self.topic_map["goal_topic"],
            "waypoints_topic": "/vizanti_waypoints_path",
            "path_topics": [],
            "button_topics": [],
            "camera_topic": None,
        }
        if not path or not os.path.exists(path):
            return summary

        try:
            with open(path, "r", encoding="utf-8") as handle:
                data = json.load(handle)
            summary["config_found"] = True
            for key, value in data.items():
                if not isinstance(value, dict):
                    continue
                topic = value.get("topic")
                if key.startswith("map_autoID_") and topic:
                    summary["map_topics"].append(topic)
                if key.startswith("path_autoID_") and topic:
                    summary["path_topics"].append(topic)
                if key.startswith("button_autoID_") and topic:
                    summary["button_topics"].append(topic)
                if key.startswith("waypoints_autoID_") and topic:
                    summary["waypoints_topic"] = topic
                if key.startswith("simplegoal_autoID_") and topic:
                    summary["goal_topic"] = topic
                if key.startswith("compressedimage_autoID_") and topic:
                    summary["camera_topic"] = topic
        except (OSError, json.JSONDecodeError) as exc:
            self.get_logger().warn(f"Failed to parse robot config {path}: {exc}")
        return summary

    def _record_operation(self, message: str, level: str = "info"):
        with self.state_lock:
            self.operation_logs.append(
                {"time": iso_now(), "level": level, "message": message}
            )

    def _record_alert(self, code: str, message: str, severity: str = "warning"):
        alert = {"time": iso_now(), "code": code, "severity": severity, "message": message}
        with self.state_lock:
            self.alerts.append(alert)

    def _archive_current_task(self):
        if self.current_task is not None:
            archived = deepcopy(self.current_task)
            archived["archived_at"] = iso_now()
            self.task_history.append(archived)

    def _set_current_task(self, task_type: str, name: str, status: str, metadata: Optional[Dict[str, Any]] = None):
        with self.state_lock:
            if self.current_task and self.current_task.get("status") in {"running", "pending", "paused", "detouring"}:
                self._archive_current_task()
            self._task_seq += 1
            self.current_task = {
                "id": f"TASK-{self._task_seq:04d}",
                "type": task_type,
                "name": name,
                "status": status,
                "created_at": iso_now(),
                "updated_at": iso_now(),
                "metadata": metadata or {},
            }

    def _update_current_task(self, status: str, extra: Optional[Dict[str, Any]] = None):
        with self.state_lock:
            if self.current_task is None:
                return
            self.current_task["status"] = status
            self.current_task["updated_at"] = iso_now()
            if extra:
                self.current_task["metadata"].update(extra)

    def _publish_empty(self, publisher):
        publisher.publish(Empty())

    def _publish_zero_cmd_vel(self):
        self.cmd_vel_pub.publish(Twist())

    def _odom_callback(self, msg: Odometry):
        yaw = quaternion_to_yaw(msg.pose.pose.orientation)
        speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        with self.state_lock:
            self.pose_state = {
                "frame": msg.header.frame_id or "odom",
                "x": round(msg.pose.pose.position.x, 3),
                "y": round(msg.pose.pose.position.y, 3),
                "z": round(msg.pose.pose.position.z, 3),
                "yaw": round(yaw, 3),
                "source": "odometry",
                "updated_at": iso_now(),
            }
            self.velocity_state = {
                "linear_x": round(msg.twist.twist.linear.x, 3),
                "linear_y": round(msg.twist.twist.linear.y, 3),
                "angular_z": round(msg.twist.twist.angular.z, 3),
                "speed": round(speed, 3),
                "updated_at": iso_now(),
            }
            self.last_odom_wall_time = self.get_clock().now().nanoseconds / 1e9

    def _cmd_vel_callback(self, msg: Twist):
        speed = math.hypot(msg.linear.x, msg.linear.y)
        with self.state_lock:
            self.velocity_state.update(
                {
                    "linear_x": round(msg.linear.x, 3),
                    "linear_y": round(msg.linear.y, 3),
                    "angular_z": round(msg.angular.z, 3),
                    "speed": round(speed, 3),
                    "updated_at": iso_now(),
                }
            )
            self.last_cmd_vel_wall_time = self.get_clock().now().nanoseconds / 1e9

    def _detour_callback(self, msg: Bool):
        became_active = False
        with self.state_lock:
            if msg.data and not self.detour_active:
                became_active = True
            self.detour_active = bool(msg.data)
        if became_active:
            self._update_current_task("detouring")
            self._record_alert("detour_active", "机器人进入绕障状态。", "warning")

    def _loop_status_callback(self, msg: String):
        with self.state_lock:
            self.loop_status = msg.data

    def _traj_preview_callback(self, msg: NavPath):
        with self.state_lock:
            self.traj_preview_points = len(msg.poses)

    def _local_plan_callback(self, msg: NavPath):
        with self.state_lock:
            self.local_plan_points = len(msg.poses)

    def _refresh_pose_from_tf(self):
        if self.tf_buffer is None:
            return
        timeout = rclpy.duration.Duration(seconds=0.05)
        for target_frame, source_frame in self._pose_lookup_order:
            try:
                transform = self.tf_buffer.lookup_transform(
                    target_frame,
                    source_frame,
                    rclpy.time.Time(),
                    timeout=timeout,
                )
            except TransformException:
                continue

            yaw = quaternion_to_yaw(transform.transform.rotation)
            now_sec = self.get_clock().now().nanoseconds / 1e9
            with self.state_lock:
                self.pose_state = {
                    "frame": transform.header.frame_id or target_frame,
                    "x": round(transform.transform.translation.x, 3),
                    "y": round(transform.transform.translation.y, 3),
                    "z": round(transform.transform.translation.z, 3),
                    "yaw": round(yaw, 3),
                    "source": f"tf:{source_frame}",
                    "updated_at": iso_now(),
                }
                self.last_tf_wall_time = now_sec
            return

    def _rosout_callback(self, msg: Log):
        level = normalize_log_level(msg.level)
        if level < 30:
            return
        level_name = "error" if level >= 40 else "warning"
        entry = {
            "time": iso_now(),
            "level": level_name,
            "node": msg.name,
            "message": msg.msg,
        }
        with self.state_lock:
            self.ros_logs.append(entry)

    def _gps_quality_callback(self, msg: Float32):
        with self.state_lock:
            self.gps_state["quality"] = round(float(msg.data), 2)
            self.gps_state["gps_fix_available"] = True
            self.gps_state["last_update_at"] = iso_now()

    def _gps_rtk_callback(self, msg: Bool):
        with self.state_lock:
            self.gps_state["rtk_available"] = bool(msg.data)
            self.gps_state["last_update_at"] = iso_now()

    def _gps_status_text_callback(self, msg: String):
        with self.state_lock:
            self.gps_state["status_text"] = msg.data
            self.gps_state["gps_fix_available"] = True
            self.gps_state["last_update_at"] = iso_now()

    def _gps_diagnostic_callback(self, msg: String):
        with self.state_lock:
            self.gps_state["diagnostic"] = msg.data
            self.gps_state["last_update_at"] = iso_now()

    def _probe_vizanti(self) -> bool:
        try:
            url = f"http://127.0.0.1:{self.vizanti_port}/"
            with urllib.request.urlopen(url, timeout=1.0) as response:
                return response.status == 200
        except (urllib.error.URLError, TimeoutError, ValueError):
            return False

    def _flag_transition_alert(self, key: str, is_ok: bool, message: str):
        previous = self._prev_flags.get(key)
        self._prev_flags[key] = is_ok
        if previous is True and not is_ok:
            self._record_alert(key, message, "error")

    def _refresh_graph_cache(self):
        now_sec = self.get_clock().now().nanoseconds / 1e9
        try:
            with self._graph_cache_lock:
                self._graph_cache = list(self.get_node_names())
                self._graph_cache_ts = now_sec
        except Exception as exc:
            self.get_logger().debug(f"graph cache refresh failed: {exc}")

    def _refresh_system_snapshot(self):
        node_names = set(self.get_node_names())
        now_sec = self.get_clock().now().nanoseconds / 1e9
        vizanti_http_ok = self._probe_vizanti()

        chassis_ok = any(token in name for name in node_names for token in ["chassis", "scout_base", "base_driver"])
        nav2_ok = any(
            token in name
            for name in node_names
            for token in ["planner_server", "controller_server", "bt_navigator", "behavior_server", "lifecycle_manager_navigation"]
        )
        detour_ok = any(token in name for name in node_names for token in ["detour_manager", "path_to_follow_path_node"])
        rosbridge_ok = any(token in name for name in node_names for token in ["vizanti_rosbridge", "rosbridge_websocket"])
        tf_ok = self.enable_tf_pose_lookup and (now_sec - self.last_tf_wall_time) < 3.0
        odom_ok = (now_sec - self.last_odom_wall_time) < 3.0
        online = odom_ok or tf_ok

        self._flag_transition_alert("chassis_offline", chassis_ok, "底盘驱动节点疑似离线。")
        self._flag_transition_alert("nav2_offline", nav2_ok, "Nav2 关键节点疑似离线。")
        self._flag_transition_alert("detour_offline", detour_ok, "detour_follow_path / detour_manager 疑似离线。")
        self._flag_transition_alert("vizanti_http", vizanti_http_ok, "原始 Vizanti 页面不可访问。")
        self._flag_transition_alert("robot_offline", online, "机器人位姿数据超时，疑似离线。")

        mem = read_meminfo()
        try:
            cpu_load_1m, cpu_load_5m, cpu_load_15m = os.getloadavg()
        except OSError:
            cpu_load_1m, cpu_load_5m, cpu_load_15m = (0.0, 0.0, 0.0)

        with self.state_lock:
            self.system_snapshot = {
                "online": online,
                "vizanti_http_ok": vizanti_http_ok,
                "ros_nodes": sorted(node_names),
                "cpu_load_1m": round(cpu_load_1m, 2),
                "cpu_load_5m": round(cpu_load_5m, 2),
                "cpu_load_15m": round(cpu_load_15m, 2),
                "memory_used_percent": mem["memory_used_percent"],
                "memory_total_mb": mem["memory_total_mb"],
                "memory_available_mb": mem["memory_available_mb"],
                "network_host": os.uname().nodename,
                "updated_at": iso_now(),
                "services": {
                    "chassis": "online" if chassis_ok else "offline",
                    "nav2": "online" if nav2_ok else "offline",
                    "vizanti": "online" if vizanti_http_ok else "offline",
                    "rosbridge": "online" if rosbridge_ok else "offline",
                    "detour_follow_path": "online" if detour_ok else "offline",
                    "tf": "online" if tf_ok else "offline",
                    "odom": "online" if odom_ok else "offline",
                },
            }

    def _derive_mode(self) -> str:
        if self.current_task is not None:
            status = self.current_task.get("status")
            task_type = self.current_task.get("type")
            if status == "paused":
                return "暂停"
            if status == "detouring" or self.detour_active:
                return "避障中"
            if status == "running" and task_type == "single_point_navigation":
                return "导航中"
            if status == "running" and task_type == "trajectory_follow":
                return "循迹中"
            if status in {"failed", "canceled"}:
                return "错误"
        if self.detour_active:
            return "避障中"
        return "空闲"

    def get_robot_status(self) -> Dict[str, Any]:
        with self.state_lock:
            snapshot = deepcopy(self.system_snapshot)
            pose = deepcopy(self.pose_state)
            velocity = deepcopy(self.velocity_state)
            current_task = deepcopy(self.current_task)
            gps_state = deepcopy(self.gps_state)
        return {
            "robot_id": self.settings_state["robot_id"],
            "online": snapshot["online"],
            "mode": self._derive_mode(),
            "map_name": self.settings_state["map_name"],
            "pose": pose,
            "velocity": velocity,
            "current_task": current_task,
            "services": snapshot.get("services", {}),
            "detour_active": self.detour_active,
            "loop_status": self.loop_status,
            "traj_preview_points": self.traj_preview_points,
            "local_plan_points": self.local_plan_points,
            "gps": gps_state,
            "updated_at": iso_now(),
        }

    def get_task_current(self) -> Dict[str, Any]:
        with self.state_lock:
            task = deepcopy(self.current_task)
        return {"current_task": task}

    def get_task_history(self) -> Dict[str, Any]:
        with self.state_lock:
            history = clamp_history(self.task_history, 30)
        return {"history": history}

    def get_alerts_payload(self) -> Dict[str, Any]:
        with self.state_lock:
            alerts = clamp_history(self.alerts, 20)
            ros_logs = clamp_history(self.ros_logs, 20)
            operations = clamp_history(self.operation_logs, 20)
        return {"alerts": alerts, "ros_logs": ros_logs, "operations": operations}

    def get_system_health(self) -> Dict[str, Any]:
        with self.state_lock:
            snapshot = deepcopy(self.system_snapshot)
            gps_state = deepcopy(self.gps_state)
        snapshot["gps"] = gps_state
        return snapshot

    def get_settings_payload(self) -> Dict[str, Any]:
        with self.state_lock:
            return deepcopy(self.settings_state)

    def get_frontend_config(self) -> Dict[str, Any]:
        return {
            "product_name": "Robot Operation Console",
            "vizanti_port": self.vizanti_port,
            "vizanti_path": self.vizanti_path,
            "robot_config_found": self.config_summary["config_found"],
            "config_summary": self.config_summary,
            "topics": deepcopy(self.topic_map),
        }

    def post_nav_goal(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        if not self.settings_state["allow_remote_task_dispatch"]:
            return {"ok": False, "message": "平台当前未允许下发任务。"}

        x = float(payload.get("x", 0.0))
        y = float(payload.get("y", 0.0))
        yaw = float(payload.get("yaw", 0.0))

        msg = PoseStamped()
        msg.header.frame_id = payload.get("frame_id", "odom")
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = float(payload.get("z", 0.0))
        quat = yaw_to_quaternion(yaw)
        msg.pose.orientation.x = quat["x"]
        msg.pose.orientation.y = quat["y"]
        msg.pose.orientation.z = quat["z"]
        msg.pose.orientation.w = quat["w"]
        self.goal_pub.publish(msg)

        self._set_current_task(
            "single_point_navigation",
            "单点导航",
            "running",
            {"target": {"x": x, "y": y, "yaw": yaw}, "dispatch_method": self.topic_map["goal_topic"]},
        )
        self._record_operation(f"下发导航目标到 {self.topic_map['goal_topic']}: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}")
        return {"ok": True, "message": "导航目标已下发。", "task": self.get_task_current()["current_task"]}

    def task_pause(self) -> Dict[str, Any]:
        self._publish_empty(self.pause_pub)
        self._update_current_task("paused")
        self._record_operation(f"已发送暂停指令 {self.topic_map['pause_topic']}")
        return {"ok": True, "message": "已发送暂停指令。"}

    def task_resume(self) -> Dict[str, Any]:
        self._publish_empty(self.resume_pub)
        self._update_current_task("running")
        self._record_operation(f"已发送继续指令 {self.topic_map['resume_topic']}")
        return {"ok": True, "message": "已发送继续指令。"}

    def task_stop(self) -> Dict[str, Any]:
        self._publish_empty(self.stop_pub)
        self._publish_zero_cmd_vel()
        self._update_current_task("canceled")
        self._record_operation(f"已发送停止指令 {self.topic_map['stop_topic']} 并下发零速。", "warning")
        return {"ok": True, "message": "已发送停止指令，并补发零速。"}

    def task_clear(self) -> Dict[str, Any]:
        self._publish_empty(self.clear_pub)
        self._update_current_task("canceled", {"cleared": True})
        self._record_operation(f"已发送清除轨迹指令 {self.topic_map['clear_topic']}", "warning")
        return {"ok": True, "message": "已发送清除轨迹指令。"}

    def task_traj_next(self) -> Dict[str, Any]:
        self._publish_empty(self.traj_next_pub)
        self._record_operation(f"已发送切换轨迹指令 {self.topic_map['traj_next_topic']}")
        return {"ok": True, "message": "已切换到下一条轨迹。"}

    def task_traj_execute(self) -> Dict[str, Any]:
        self._publish_empty(self.resume_pub)
        legacy_topic = self.topic_map["traj_execute_topic"]
        if legacy_topic and legacy_topic != self.topic_map["resume_topic"]:
            self._publish_empty(self.traj_execute_pub)
        self._set_current_task(
            "trajectory_follow",
            "轨迹循迹",
            "running",
            {
                "dispatch_method": self.topic_map["resume_topic"],
                "legacy_dispatch_method": legacy_topic,
            },
        )
        self._record_operation(
            f"已发送轨迹启动指令 {self.topic_map['resume_topic']}"
            + (f"，并兼容补发 {legacy_topic}" if legacy_topic and legacy_topic != self.topic_map["resume_topic"] else "")
        )
        return {
            "ok": True,
            "message": "已发送轨迹启动指令。",
            "task": self.get_task_current()["current_task"],
        }

    def emergency_stop(self) -> Dict[str, Any]:
        self._publish_empty(self.stop_pub)
        self._publish_zero_cmd_vel()
        self._update_current_task("canceled", {"emergency_stop": True})
        self._record_alert("emergency_stop", "触发急停，已发送停止与零速。", "critical")
        self._record_operation("触发急停。", "critical")
        return {"ok": True, "message": "急停已触发。"}

    def update_settings(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        allowed = {
            "robot_id",
            "map_name",
            "default_speed",
            "auto_detour_enabled",
            "allow_remote_task_dispatch",
            "mqtt_reserved",
            "gps_reserved",
            "nav2_parameter_entry_reserved",
        }
        with self.state_lock:
            for key, value in payload.items():
                if key in allowed:
                    self.settings_state[key] = value
        self._record_operation("已更新控制台设置。")
        return {"ok": True, "message": "设置已更新。", "settings": self.get_settings_payload()}


bridge_node: Optional[RobotConsoleBridge] = None
app = Flask(__name__, static_folder=get_public_dir(), template_folder=get_public_dir())


@app.route("/")
def index():
    return render_template("index.html")


@app.route("/<path:path>")
def serve_static(path: str):
    return send_from_directory(app.static_folder, path)


@app.route("/api/config")
def api_config():
    return jsonify(bridge_node.get_frontend_config())


@app.route("/api/robot/status")
def api_robot_status():
    return jsonify(bridge_node.get_robot_status())


@app.route("/api/task/current")
def api_task_current():
    return jsonify(bridge_node.get_task_current())


@app.route("/api/task/history")
def api_task_history():
    return jsonify(bridge_node.get_task_history())


@app.route("/api/nav/goal", methods=["POST"])
def api_nav_goal():
    return jsonify(bridge_node.post_nav_goal(request.get_json(silent=True) or {}))


@app.route("/api/task/pause", methods=["POST"])
def api_task_pause():
    return jsonify(bridge_node.task_pause())


@app.route("/api/task/resume", methods=["POST"])
def api_task_resume():
    return jsonify(bridge_node.task_resume())


@app.route("/api/task/stop", methods=["POST"])
def api_task_stop():
    return jsonify(bridge_node.task_stop())


@app.route("/api/task/clear", methods=["POST"])
def api_task_clear():
    return jsonify(bridge_node.task_clear())


@app.route("/api/task/trajectory/next", methods=["POST"])
def api_task_traj_next():
    return jsonify(bridge_node.task_traj_next())


@app.route("/api/task/trajectory/start", methods=["POST"])
def api_task_traj_start():
    return jsonify(bridge_node.task_traj_execute())


@app.route("/api/emergency/stop", methods=["POST"])
def api_emergency_stop():
    return jsonify(bridge_node.emergency_stop())


@app.route("/api/alerts")
def api_alerts():
    return jsonify(bridge_node.get_alerts_payload())


@app.route("/api/system/health")
def api_system_health():
    return jsonify(bridge_node.get_system_health())


@app.route("/api/settings", methods=["GET", "POST"])
def api_settings():
    if request.method == "POST":
        return jsonify(bridge_node.update_settings(request.get_json(silent=True) or {}))
    return jsonify(bridge_node.get_settings_payload())


def main(args=None):
    global bridge_node

    rclpy.init(args=args)
    bridge_node = RobotConsoleBridge()

    server = ServerThread(app, bridge_node.host, bridge_node.port)
    server.start()

    bridge_node.get_logger().info(
        f"Robot Product Console running at http://{bridge_node.host}:{bridge_node.port}/"
    )
    bridge_node.get_logger().info(
        f"Embedded Vizanti target uses browser host with port {bridge_node.vizanti_port}"
    )

    try:
        rclpy.spin(bridge_node)
    finally:
        server.shutdown()
        bridge_node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
