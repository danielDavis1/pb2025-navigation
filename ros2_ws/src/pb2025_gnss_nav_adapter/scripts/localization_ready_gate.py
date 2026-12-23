#!/usr/bin/env python3

import math
from typing import Callable, Dict, Optional

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener


class LocalizationReadyGate(Node):
    def __init__(self) -> None:
        super().__init__("localization_ready_gate")

        self.declare_parameter("ready_topic", "/localization_ready")
        self.declare_parameter("status_topic", "/localization_ready/status")
        self.declare_parameter("health_topic", "/localization_health")
        self.declare_parameter("health_status_topic", "/localization_health/status")
        self.declare_parameter("topic_timeout_sec", 2.0)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("imu_topic", "/imu")
        self.declare_parameter("local_odom_topic", "/odometry/local")
        self.declare_parameter("global_odom_topic", "/odometry/global")
        self.declare_parameter("gps_map_odom_topic", "/odometry/gps_map")
        self.declare_parameter("costmap_topic", "/local_costmap/costmap")
        self.declare_parameter("gps_fix_topic", "/gps/fix")
        self.declare_parameter("heading_imu_topic", "/gps/heading_imu")
        self.declare_parameter("gps_map_filter_status_topic", "/gps_map_filter/status")
        self.declare_parameter("require_gps_map_filter_ready", True)
        self.declare_parameter("gps_map_filter_error_threshold_m", 0.30)
        self.declare_parameter("gps_map_filter_ready_hold_count", 3)
        self.declare_parameter("require_global_gps_map_consistency", True)
        self.declare_parameter("global_gps_map_error_threshold_m", 0.50)
        self.declare_parameter("global_gps_map_ready_hold_count", 3)
        self.declare_parameter("enable_global_pose_seed", True)
        self.declare_parameter("global_set_pose_topic", "/ekf_global/set_pose")
        self.declare_parameter("global_pose_seed_error_threshold_m", 0.75)
        self.declare_parameter("global_pose_seed_max_attempts", 3)
        self.declare_parameter("global_pose_seed_cooldown_sec", 2.0)
        self.declare_parameter("global_pose_seed_max_speed_mps", 0.10)
        self.declare_parameter("map_odom_step_threshold_m", 0.05)
        self.declare_parameter("map_odom_ready_hold_count", 3)
        self.declare_parameter("runtime_map_odom_step_warn_m", 0.20)
        self.declare_parameter("runtime_gps_map_filter_error_warn_m", 0.70)
        self.declare_parameter("runtime_global_gps_map_error_warn_m", 1.00)
        self.declare_parameter("runtime_health_warning_hold_count", 3)
        self.declare_parameter("livox_topic", "/livox/lidar")
        self.declare_parameter("sensor_scan_topic", "/sensor_scan")
        self.declare_parameter("obstacle_scan_topic", "/obstacle_scan")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("expected_odom_child_frame", "base_footprint")
        self.declare_parameter("expected_sensor_scan_publishers", 1)
        self.declare_parameter("expected_obstacle_scan_publishers", 1)
        self.declare_parameter("expected_cmd_vel_publishers", 1)
        self.declare_parameter("check_lifecycle", True)
        self.declare_parameter(
            "managed_nodes",
            [
                "/controller_server",
                "/smoother_server",
                "/planner_server",
                "/behavior_server",
                "/bt_navigator",
                "/waypoint_follower",
                "/velocity_smoother",
                "/collision_monitor",
            ],
        )

        self.ready_topic = str(self.get_parameter("ready_topic").value)
        self.status_topic = str(self.get_parameter("status_topic").value)
        self.health_topic = str(self.get_parameter("health_topic").value)
        self.health_status_topic = str(self.get_parameter("health_status_topic").value)
        self.topic_timeout_sec = float(self.get_parameter("topic_timeout_sec").value)
        self.map_frame = str(self.get_parameter("map_frame").value)
        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.odom_topic = str(self.get_parameter("odom_topic").value)
        self.imu_topic = str(self.get_parameter("imu_topic").value)
        self.local_odom_topic = str(self.get_parameter("local_odom_topic").value)
        self.global_odom_topic = str(self.get_parameter("global_odom_topic").value)
        self.gps_map_odom_topic = str(self.get_parameter("gps_map_odom_topic").value)
        self.costmap_topic = str(self.get_parameter("costmap_topic").value)
        self.gps_fix_topic = str(self.get_parameter("gps_fix_topic").value)
        self.heading_imu_topic = str(self.get_parameter("heading_imu_topic").value)
        self.gps_map_filter_status_topic = str(
            self.get_parameter("gps_map_filter_status_topic").value
        )
        self.require_gps_map_filter_ready = bool(
            self.get_parameter("require_gps_map_filter_ready").value
        )
        self.gps_map_filter_error_threshold_m = float(
            self.get_parameter("gps_map_filter_error_threshold_m").value
        )
        self.gps_map_filter_ready_hold_count = int(
            self.get_parameter("gps_map_filter_ready_hold_count").value
        )
        self.require_global_gps_map_consistency = bool(
            self.get_parameter("require_global_gps_map_consistency").value
        )
        self.global_gps_map_error_threshold_m = float(
            self.get_parameter("global_gps_map_error_threshold_m").value
        )
        self.global_gps_map_ready_hold_count = int(
            self.get_parameter("global_gps_map_ready_hold_count").value
        )
        self.enable_global_pose_seed = bool(
            self.get_parameter("enable_global_pose_seed").value
        )
        self.global_set_pose_topic = str(self.get_parameter("global_set_pose_topic").value)
        self.global_pose_seed_error_threshold_m = float(
            self.get_parameter("global_pose_seed_error_threshold_m").value
        )
        self.global_pose_seed_max_attempts = int(
            self.get_parameter("global_pose_seed_max_attempts").value
        )
        self.global_pose_seed_cooldown_sec = float(
            self.get_parameter("global_pose_seed_cooldown_sec").value
        )
        self.global_pose_seed_max_speed_mps = float(
            self.get_parameter("global_pose_seed_max_speed_mps").value
        )
        self.map_odom_step_threshold_m = float(
            self.get_parameter("map_odom_step_threshold_m").value
        )
        self.map_odom_ready_hold_count = int(
            self.get_parameter("map_odom_ready_hold_count").value
        )
        self.runtime_map_odom_step_warn_m = float(
            self.get_parameter("runtime_map_odom_step_warn_m").value
        )
        self.runtime_gps_map_filter_error_warn_m = float(
            self.get_parameter("runtime_gps_map_filter_error_warn_m").value
        )
        self.runtime_global_gps_map_error_warn_m = float(
            self.get_parameter("runtime_global_gps_map_error_warn_m").value
        )
        self.runtime_health_warning_hold_count = int(
            self.get_parameter("runtime_health_warning_hold_count").value
        )
        self.livox_topic = str(self.get_parameter("livox_topic").value)
        self.sensor_scan_topic = str(self.get_parameter("sensor_scan_topic").value)
        self.obstacle_scan_topic = str(self.get_parameter("obstacle_scan_topic").value)
        self.cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)
        self.expected_odom_child_frame = str(self.get_parameter("expected_odom_child_frame").value)
        self.expected_sensor_scan_publishers = int(
            self.get_parameter("expected_sensor_scan_publishers").value
        )
        self.expected_obstacle_scan_publishers = int(
            self.get_parameter("expected_obstacle_scan_publishers").value
        )
        self.expected_cmd_vel_publishers = int(
            self.get_parameter("expected_cmd_vel_publishers").value
        )
        self.check_lifecycle = bool(self.get_parameter("check_lifecycle").value)
        self.managed_nodes = [str(v) for v in self.get_parameter("managed_nodes").value]

        self.ready_pub = self.create_publisher(Bool, self.ready_topic, 10)
        self.status_pub = self.create_publisher(String, self.status_topic, 10)
        self.health_pub = self.create_publisher(Bool, self.health_topic, 10)
        self.health_status_pub = self.create_publisher(String, self.health_status_topic, 10)
        self.global_set_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped,
            self.global_set_pose_topic,
            1,
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)

        self.last_seen: Dict[str, rclpy.time.Time] = {}
        self.last_odom_child_frame: Optional[str] = None
        self.lifecycle_clients = {
            node_name: self.create_client(GetState, f"{node_name}/get_state")
            for node_name in self.managed_nodes
        }
        self.lifecycle_futures: Dict[str, object] = {}
        self.lifecycle_states: Dict[str, str] = {
            node_name: "service_unavailable" for node_name in self.managed_nodes
        }
        self.gps_map_filter_status: Dict[str, str] = {}
        self.gps_map_filter_ready_count = 0
        self.latest_global_xy: Optional[tuple[float, float]] = None
        self.latest_gps_map_xy: Optional[tuple[float, float]] = None
        self.latest_global_odom: Optional[Odometry] = None
        self.latest_gps_map_odom: Optional[Odometry] = None
        self.latest_local_speed_mps = 0.0
        self.global_gps_map_error_m: Optional[float] = None
        self.global_gps_map_ready_count = 0
        self.global_pose_seed_attempts = 0
        self.last_global_pose_seed_ns: Optional[int] = None
        self.last_map_odom_xy: Optional[tuple[float, float]] = None
        self.map_odom_step_m: Optional[float] = None
        self.map_odom_ready_count = 0
        self.ready_latched = False
        self.runtime_health_warning_count = 0
        self.last_ready: Optional[bool] = None
        self.last_status: Optional[str] = None
        self.last_health: Optional[bool] = None
        self.last_health_status: Optional[str] = None

        self._subscribe(self.odom_topic, Odometry, "odom", qos_profile_sensor_data)
        self._subscribe(self.imu_topic, Imu, "imu", qos_profile_sensor_data)
        self.create_subscription(
            Odometry,
            self.local_odom_topic,
            self.local_odom_cb,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Odometry,
            self.global_odom_topic,
            self.global_odom_cb,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Odometry,
            self.gps_map_odom_topic,
            self.gps_map_odom_cb,
            qos_profile_sensor_data,
        )
        self._subscribe(self.costmap_topic, OccupancyGrid, "costmap", 10)
        self._subscribe(self.gps_fix_topic, NavSatFix, "gps_fix", qos_profile_sensor_data)
        self._subscribe(self.heading_imu_topic, Imu, "heading_imu", qos_profile_sensor_data)
        self.create_subscription(
            String,
            self.gps_map_filter_status_topic,
            self.gps_map_filter_status_cb,
            10,
        )

        self.create_timer(0.5, self.poll_lifecycle_states)
        self.create_timer(0.5, self.evaluate)

    def _subscribe(self, topic: str, msg_type, key: str, qos) -> None:
        self.create_subscription(msg_type, topic, self._touch(key), qos)

    def _touch(self, key: str) -> Callable:
        def callback(msg) -> None:
            self.last_seen[key] = self.get_clock().now()
            if key == "odom" and hasattr(msg, "child_frame_id"):
                self.last_odom_child_frame = msg.child_frame_id

        return callback

    def local_odom_cb(self, msg: Odometry) -> None:
        self.last_seen["local_odom"] = self.get_clock().now()
        vx = float(msg.twist.twist.linear.x)
        vy = float(msg.twist.twist.linear.y)
        self.latest_local_speed_mps = math.hypot(vx, vy)

    def global_odom_cb(self, msg: Odometry) -> None:
        self.last_seen["global_odom"] = self.get_clock().now()
        self.latest_global_odom = msg
        position = msg.pose.pose.position
        self.latest_global_xy = (float(position.x), float(position.y))

    def gps_map_odom_cb(self, msg: Odometry) -> None:
        self.last_seen["gps_map_odom"] = self.get_clock().now()
        self.latest_gps_map_odom = msg
        position = msg.pose.pose.position
        self.latest_gps_map_xy = (float(position.x), float(position.y))

    def gps_map_filter_status_cb(self, msg: String) -> None:
        self.last_seen["gps_map_filter_status"] = self.get_clock().now()
        fields = {}
        for token in msg.data.split():
            if "=" not in token:
                continue
            key, value = token.split("=", 1)
            fields[key] = value
        self.gps_map_filter_status = fields

    def _status_float(self, key: str, default: float = math.inf) -> float:
        try:
            return float(self.gps_map_filter_status.get(key, default))
        except (TypeError, ValueError):
            return default

    def _update_map_odom_stability(self, reasons: list[str]) -> None:
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.odom_frame,
                Time(),
                timeout=Duration(seconds=0.0),
            )
        except TransformException:
            self.last_map_odom_xy = None
            self.map_odom_step_m = None
            self.map_odom_ready_count = 0
            reasons.append(f"tf:{self.map_frame}->{self.odom_frame}")
            return

        translation = transform.transform.translation
        current_xy = (float(translation.x), float(translation.y))
        if self.last_map_odom_xy is None:
            self.map_odom_step_m = 0.0
            self.map_odom_ready_count = 1
        else:
            dx = current_xy[0] - self.last_map_odom_xy[0]
            dy = current_xy[1] - self.last_map_odom_xy[1]
            self.map_odom_step_m = math.hypot(dx, dy)
            if self.map_odom_step_m <= self.map_odom_step_threshold_m:
                self.map_odom_ready_count += 1
            else:
                self.map_odom_ready_count = 0
                reasons.append(f"map_odom_step:{self.map_odom_step_m:.3f}")
        self.last_map_odom_xy = current_xy

        if self.map_odom_ready_count < self.map_odom_ready_hold_count:
            reasons.append(
                f"map_odom_hold:{self.map_odom_ready_count}/"
                f"{self.map_odom_ready_hold_count}"
            )

    def _update_gps_map_filter_readiness(
        self,
        reasons: list[str],
        now_ns: int,
        timeout_ns: int,
    ) -> None:
        if not self.require_gps_map_filter_ready:
            return

        if not self._topic_recent("gps_map_filter_status", now_ns, timeout_ns):
            self.gps_map_filter_ready_count = 0
            reasons.append(f"topic:{self.gps_map_filter_status_topic}")
            return

        state = self.gps_map_filter_status.get("state", "unknown")
        error_m = self._status_float("raw_filtered_error_m")
        if state == "ready" and error_m <= self.gps_map_filter_error_threshold_m:
            self.gps_map_filter_ready_count += 1
        else:
            self.gps_map_filter_ready_count = 0
            reasons.append(f"gps_map_filter:{state}:err={error_m:.3f}")
            return

        if self.gps_map_filter_ready_count < self.gps_map_filter_ready_hold_count:
            reasons.append(
                f"gps_map_filter_hold:{self.gps_map_filter_ready_count}/"
                f"{self.gps_map_filter_ready_hold_count}"
            )

    def _update_global_gps_map_consistency(
        self,
        reasons: list[str],
        now_ns: int,
        timeout_ns: int,
    ) -> None:
        if not self.require_global_gps_map_consistency:
            return

        if not self._topic_recent("gps_map_odom", now_ns, timeout_ns):
            self.global_gps_map_ready_count = 0
            reasons.append(f"topic:{self.gps_map_odom_topic}")
            return
        if self.latest_global_xy is None or self.latest_gps_map_xy is None:
            self.global_gps_map_ready_count = 0
            reasons.append("global_gps_map:missing")
            return

        dx = self.latest_global_xy[0] - self.latest_gps_map_xy[0]
        dy = self.latest_global_xy[1] - self.latest_gps_map_xy[1]
        self.global_gps_map_error_m = math.hypot(dx, dy)
        if self.global_gps_map_error_m <= self.global_gps_map_error_threshold_m:
            self.global_gps_map_ready_count += 1
        else:
            self.global_gps_map_ready_count = 0
            self._seed_global_pose_if_needed(reasons, now_ns)
            reasons.append(f"global_gps_map_err:{self.global_gps_map_error_m:.3f}")
            return

        if self.global_gps_map_ready_count < self.global_gps_map_ready_hold_count:
            reasons.append(
                f"global_gps_map_hold:{self.global_gps_map_ready_count}/"
                f"{self.global_gps_map_ready_hold_count}"
            )

    def _seed_global_pose_if_needed(self, reasons: list[str], now_ns: int) -> None:
        if self.ready_latched:
            return
        if not self.enable_global_pose_seed:
            return
        if self.latest_global_odom is None or self.latest_gps_map_odom is None:
            return
        if self.global_gps_map_error_m is None:
            return
        if self.global_gps_map_error_m < self.global_pose_seed_error_threshold_m:
            return
        if self.gps_map_filter_status.get("state") != "ready":
            return
        if self._status_float("raw_filtered_error_m") > self.gps_map_filter_error_threshold_m:
            return
        if self.latest_local_speed_mps > self.global_pose_seed_max_speed_mps:
            reasons.append(f"global_seed_speed:{self.latest_local_speed_mps:.3f}")
            return
        if self.global_pose_seed_attempts >= self.global_pose_seed_max_attempts:
            reasons.append(f"global_seed_attempts:{self.global_pose_seed_attempts}")
            return

        cooldown_ns = int(self.global_pose_seed_cooldown_sec * 1_000_000_000)
        if (
            self.last_global_pose_seed_ns is not None and
            now_ns - self.last_global_pose_seed_ns < cooldown_ns
        ):
            return

        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = self.latest_gps_map_odom.header.frame_id or self.map_frame
        pose_msg.pose.pose.position = self.latest_gps_map_odom.pose.pose.position
        pose_msg.pose.pose.orientation = self.latest_global_odom.pose.pose.orientation
        pose_msg.pose.covariance = self.latest_gps_map_odom.pose.covariance
        pose_msg.pose.covariance[35] = max(pose_msg.pose.covariance[35], 1.0e6)

        self.global_set_pose_pub.publish(pose_msg)
        self.global_pose_seed_attempts += 1
        self.last_global_pose_seed_ns = now_ns
        reasons.append(f"global_seed_sent:{self.global_pose_seed_attempts}")
        self.get_logger().warning(
            "Seeded ekf_global pose from gps_map: "
            f"error_m={self.global_gps_map_error_m:.3f}, "
            f"attempt={self.global_pose_seed_attempts}/"
            f"{self.global_pose_seed_max_attempts}"
        )

    def _runtime_health_reasons(self, now_ns: int, timeout_ns: int) -> list[str]:
        reasons = []
        runtime_topics = [
            ("odom", self.odom_topic),
            ("local_odom", self.local_odom_topic),
            ("global_odom", self.global_odom_topic),
            ("gps_map_odom", self.gps_map_odom_topic),
            ("gps_map_filter_status", self.gps_map_filter_status_topic),
        ]
        for key, topic in runtime_topics:
            if not self._topic_recent(key, now_ns, timeout_ns):
                reasons.append(f"topic:{topic}")

        if (
            self.map_odom_step_m is not None and
            self.map_odom_step_m > self.runtime_map_odom_step_warn_m
        ):
            reasons.append(f"warn:map_odom_step:{self.map_odom_step_m:.3f}")

        gps_filter_error_m = self._status_float("raw_filtered_error_m", 0.0)
        if gps_filter_error_m > self.runtime_gps_map_filter_error_warn_m:
            reasons.append(f"warn:gps_map_filter:{gps_filter_error_m:.3f}")

        if (
            self.global_gps_map_error_m is not None and
            self.global_gps_map_error_m > self.runtime_global_gps_map_error_warn_m
        ):
            reasons.append(f"warn:global_gps_map:{self.global_gps_map_error_m:.3f}")

        return reasons

    def poll_lifecycle_states(self) -> None:
        finished = []
        for node_name, future in self.lifecycle_futures.items():
            if not future.done():
                continue
            state = "error"
            try:
                result = future.result()
                if result is not None:
                    state = str(result.current_state.label).lower()
            except Exception as exc:  # pragma: no cover - defensive
                state = f"error:{exc}"
            self.lifecycle_states[node_name] = state
            finished.append(node_name)

        for node_name in finished:
            del self.lifecycle_futures[node_name]

        for node_name, client in self.lifecycle_clients.items():
            if node_name in self.lifecycle_futures:
                continue
            if not client.wait_for_service(timeout_sec=0.5):
                if self.lifecycle_states.get(node_name) != "active":
                    self.lifecycle_states[node_name] = "service_unavailable"
                continue
            self.lifecycle_futures[node_name] = client.call_async(GetState.Request())

    def _topic_recent(self, key: str, now_ns: int, timeout_ns: int) -> bool:
        stamp = self.last_seen.get(key)
        if stamp is None:
            return False
        return (now_ns - stamp.nanoseconds) <= timeout_ns

    def evaluate(self) -> None:
        now_ns = self.get_clock().now().nanoseconds
        timeout_ns = int(self.topic_timeout_sec * 1_000_000_000)
        startup_reasons = []

        required_topics = [
            ("odom", self.odom_topic),
            ("imu", self.imu_topic),
            ("local_odom", self.local_odom_topic),
            ("global_odom", self.global_odom_topic),
            ("gps_map_odom", self.gps_map_odom_topic),
            ("costmap", self.costmap_topic),
            ("gps_fix", self.gps_fix_topic),
            ("heading_imu", self.heading_imu_topic),
        ]
        for key, topic in required_topics:
            if not self._topic_recent(key, now_ns, timeout_ns):
                startup_reasons.append(f"topic:{topic}")

        if self.count_publishers(self.livox_topic) == 0:
            startup_reasons.append(f"publisher:{self.livox_topic}")

        sensor_scan_publishers = self.count_publishers(self.sensor_scan_topic)
        if sensor_scan_publishers < self.expected_sensor_scan_publishers:
            startup_reasons.append(
                f"publishers:{self.sensor_scan_topic}={sensor_scan_publishers}"
            )

        obstacle_scan_publishers = self.count_publishers(self.obstacle_scan_topic)
        if obstacle_scan_publishers < self.expected_obstacle_scan_publishers:
            startup_reasons.append(
                f"publishers:{self.obstacle_scan_topic}={obstacle_scan_publishers}"
            )

        cmd_vel_publishers = self.count_publishers(self.cmd_vel_topic)
        if cmd_vel_publishers < self.expected_cmd_vel_publishers:
            startup_reasons.append(f"publishers:{self.cmd_vel_topic}={cmd_vel_publishers}")

        if self.last_odom_child_frame != self.expected_odom_child_frame:
            startup_reasons.append(
                f"odom_child:{self.last_odom_child_frame or 'none'}"
            )

        self._update_map_odom_stability(startup_reasons)

        if not self.tf_buffer.can_transform(
            self.odom_frame,
            self.base_frame,
            Time(),
            timeout=Duration(seconds=0.0),
        ):
            startup_reasons.append(f"tf:{self.odom_frame}->{self.base_frame}")

        self._update_gps_map_filter_readiness(startup_reasons, now_ns, timeout_ns)
        self._update_global_gps_map_consistency(startup_reasons, now_ns, timeout_ns)

        if self.check_lifecycle:
            for node_name in self.managed_nodes:
                state = self.lifecycle_states.get(node_name, "service_unavailable")
                if state != "active":
                    startup_reasons.append(f"lifecycle:{node_name}={state}")

        if not self.ready_latched and not startup_reasons:
            self.ready_latched = True

        ready = self.ready_latched
        status = (
            "latched_ready"
            if self.ready_latched else
            "startup_waiting:" + ",".join(startup_reasons[:8])
        )
        self.ready_pub.publish(Bool(data=ready))
        self.status_pub.publish(String(data=status))

        if ready != self.last_ready or status != self.last_status:
            if ready:
                self.get_logger().info("Localization ready gate is LATCHED OPEN.")
            else:
                self.get_logger().warning(f"Localization ready gate is CLOSED: {status}")
            self.last_ready = ready
            self.last_status = status

        runtime_reasons = self._runtime_health_reasons(now_ns, timeout_ns)
        if not self.ready_latched:
            self.runtime_health_warning_count = 0
            health = False
            health_status = "startup_waiting:" + ",".join(startup_reasons[:8])
        else:
            if runtime_reasons:
                self.runtime_health_warning_count += 1
                health_status = (
                    f"warn_hold:{self.runtime_health_warning_count}/"
                    f"{self.runtime_health_warning_hold_count}:"
                    + ",".join(runtime_reasons[:8])
                )
            else:
                self.runtime_health_warning_count = 0
                health_status = "healthy"
            health = self.runtime_health_warning_count < self.runtime_health_warning_hold_count

        self.health_pub.publish(Bool(data=health))
        self.health_status_pub.publish(String(data=health_status))

        if health != self.last_health or health_status != self.last_health_status:
            if health:
                self.get_logger().info(f"Localization health: {health_status}")
            else:
                self.get_logger().warning(f"Localization health: {health_status}")
            self.last_health = health
            self.last_health_status = health_status


def main() -> None:
    rclpy.init()
    node = LocalizationReadyGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
