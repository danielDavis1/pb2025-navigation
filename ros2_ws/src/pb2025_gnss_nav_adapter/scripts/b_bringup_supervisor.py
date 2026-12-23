#!/usr/bin/env python3

import os
import shlex
import signal
import subprocess
from pathlib import Path
from typing import Optional

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node


def bool_str(value: bool) -> str:
    return "true" if value else "false"


def as_bool(value) -> bool:
    if isinstance(value, bool):
        return value
    if value is None:
        return False
    return str(value).strip().lower() in ("1", "true", "yes", "on")


class BBringupSupervisor(Node):
    def __init__(self) -> None:
        super().__init__("b_bringup_supervisor")

        pkg_dir = Path(get_package_share_directory("pb2025_gnss_nav_adapter"))
        default_ws_setup = str(pkg_dir.parents[2] / "setup.bash")
        default_ekf_local = str(pkg_dir / "config" / "diagnostics" / "ekf_local_no_point_lio.yaml")
        default_ekf_global = str(pkg_dir / "config" / "robot_localization" / "ekf_global.yaml")

        self.declare_parameter("start_scout_base", True)
        self.declare_parameter("scout_setup_bash", "/home/tom/Downloads/zdw/ros2_ws/install/setup.bash")
        self.declare_parameter("scout_can_interface", "can0")
        self.declare_parameter("scout_is_scout_mini", True)
        self.declare_parameter("scout_is_omni_wheel", False)
        self.declare_parameter("scout_base_frame_id", "base_footprint")
        self.declare_parameter("scout_odom_frame_id", "odom")
        self.declare_parameter("scout_odom_topic", "/odom")
        self.declare_parameter("scout_cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("scout_publish_tf", False)
        self.declare_parameter("wait_topics", ["/odom", "/imu"])
        self.declare_parameter("restart_delay_sec", 3.0)
        self.declare_parameter("ws_setup_bash", default_ws_setup)
        self.declare_parameter("nav_launch_file", "gnss_followpath_bringup.launch.py")
        self.declare_parameter("imu_topic", "/imu")
        self.declare_parameter("ekf_local_params_file", default_ekf_local)
        self.declare_parameter("ekf_global_params_file", default_ekf_global)
        self.declare_parameter("publish_livox_imu_static_tf", False)
        self.declare_parameter("require_localization_ready", True)
        self.declare_parameter("enable_detour_manager", True)
        self.declare_parameter("enable_collision_monitor", True)
        self.declare_parameter("use_fast_livox_obstacle_filter", True)
        self.declare_parameter("livox_obstacle_output_stamp_mode", "cloud")
        self.declare_parameter("resample_interval", 0.5)

        self.start_scout_base = as_bool(self.get_parameter("start_scout_base").value)
        self.scout_setup_bash = str(self.get_parameter("scout_setup_bash").value)
        self.scout_can_interface = str(self.get_parameter("scout_can_interface").value)
        self.scout_is_scout_mini = as_bool(self.get_parameter("scout_is_scout_mini").value)
        self.scout_is_omni_wheel = as_bool(self.get_parameter("scout_is_omni_wheel").value)
        self.scout_base_frame_id = str(self.get_parameter("scout_base_frame_id").value)
        self.scout_odom_frame_id = str(self.get_parameter("scout_odom_frame_id").value)
        self.scout_odom_topic = str(self.get_parameter("scout_odom_topic").value)
        self.scout_cmd_vel_topic = str(self.get_parameter("scout_cmd_vel_topic").value)
        self.scout_publish_tf = as_bool(self.get_parameter("scout_publish_tf").value)
        self.wait_topics = [str(v) for v in self.get_parameter("wait_topics").value]
        self.restart_delay_sec = float(self.get_parameter("restart_delay_sec").value)
        self.ws_setup_bash = str(self.get_parameter("ws_setup_bash").value)
        self.nav_launch_file = str(self.get_parameter("nav_launch_file").value)
        self.imu_topic = str(self.get_parameter("imu_topic").value)
        self.ekf_local_params_file = str(self.get_parameter("ekf_local_params_file").value)
        self.ekf_global_params_file = str(self.get_parameter("ekf_global_params_file").value)
        self.publish_livox_imu_static_tf = as_bool(self.get_parameter("publish_livox_imu_static_tf").value)
        self.require_localization_ready = as_bool(self.get_parameter("require_localization_ready").value)
        self.enable_detour_manager = as_bool(self.get_parameter("enable_detour_manager").value)
        self.enable_collision_monitor = as_bool(
            self.get_parameter("enable_collision_monitor").value
        )
        self.use_fast_livox_obstacle_filter = as_bool(
            self.get_parameter("use_fast_livox_obstacle_filter").value
        )
        self.livox_obstacle_output_stamp_mode = str(
            self.get_parameter("livox_obstacle_output_stamp_mode").value
        )
        self.resample_interval = float(self.get_parameter("resample_interval").value)

        self.scout_proc: Optional[subprocess.Popen] = None
        self.nav_proc: Optional[subprocess.Popen] = None
        self.last_scout_start_ns = 0
        self.last_nav_start_ns = 0
        self.last_wait_log_ns = 0

        if self.start_scout_base:
            self.ensure_scout_process()

        self.create_timer(0.5, self.on_timer)

    def now_ns(self) -> int:
        return self.get_clock().now().nanoseconds

    def env_exports(self) -> str:
        exports = {
            "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID", "42"),
            "ROS_LOCALHOST_ONLY": os.environ.get("ROS_LOCALHOST_ONLY", "0"),
            "RMW_FASTRTPS_USE_SHM": os.environ.get("RMW_FASTRTPS_USE_SHM", "0"),
            "FASTDDS_BUILTIN_TRANSPORTS": os.environ.get("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4"),
            "GZ_SIM_RESOURCE_PATH": os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
            "IGN_GAZEBO_RESOURCE_PATH": os.environ.get("IGN_GAZEBO_RESOURCE_PATH", ""),
            "IGN_FILE_PATH": os.environ.get("IGN_FILE_PATH", ""),
            "SDF_PATH": os.environ.get("SDF_PATH", ""),
        }
        parts = []
        for key, value in exports.items():
            if value == "":
                continue
            parts.append(f"export {key}={shlex.quote(value)}")
        return " && ".join(parts)

    def build_scout_cmd(self) -> str:
        return (
            "source /opt/ros/humble/setup.bash && "
            f"source {shlex.quote(self.scout_setup_bash)} && "
            f"{self.env_exports()} && "
            "ros2 run scout_base scout_base_node --ros-args "
            f"-p can_interface:={shlex.quote(self.scout_can_interface)} "
            f"-p is_scout_mini:={bool_str(self.scout_is_scout_mini)} "
            f"-p is_omni_wheel:={bool_str(self.scout_is_omni_wheel)} "
            f"-p base_frame_id:={shlex.quote(self.scout_base_frame_id)} "
            f"-p odom_frame_id:={shlex.quote(self.scout_odom_frame_id)} "
            f"-p odom_topic:={shlex.quote(self.scout_odom_topic)} "
            f"-p cmd_vel_topic:={shlex.quote(self.scout_cmd_vel_topic)} "
            f"-p publish_tf:={bool_str(self.scout_publish_tf)}"
        )

    def build_nav_cmd(self) -> str:
        return (
            "source /opt/ros/humble/setup.bash && "
            f"source {shlex.quote(self.ws_setup_bash)} && "
            f"{self.env_exports()} && "
            "ros2 launch pb2025_gnss_nav_adapter "
            f"{shlex.quote(self.nav_launch_file)} "
            f"imu_topic:={shlex.quote(self.imu_topic)} "
            f"ekf_local_params_file:={shlex.quote(self.ekf_local_params_file)} "
            f"ekf_global_params_file:={shlex.quote(self.ekf_global_params_file)} "
            f"publish_livox_imu_static_tf:={bool_str(self.publish_livox_imu_static_tf)} "
            f"require_localization_ready:={bool_str(self.require_localization_ready)} "
            f"enable_detour_manager:={bool_str(self.enable_detour_manager)} "
            f"enable_collision_monitor:={bool_str(self.enable_collision_monitor)} "
            f"use_fast_livox_obstacle_filter:={bool_str(self.use_fast_livox_obstacle_filter)} "
            "livox_obstacle_output_stamp_mode:="
            f"{shlex.quote(self.livox_obstacle_output_stamp_mode)} "
            f"resample_interval:={self.resample_interval:.3f}"
        )

    def start_process(self, label: str, command: str) -> subprocess.Popen:
        self.get_logger().info(f"Starting {label}: {command}")
        return subprocess.Popen(
            ["bash", "-lc", command],
            preexec_fn=os.setsid,
        )

    def stop_process(self, label: str, proc: Optional[subprocess.Popen]) -> None:
        if proc is None or proc.poll() is not None:
            return
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        except ProcessLookupError:
            return
        try:
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            self.get_logger().warning(f"{label} did not exit on SIGINT, sending SIGTERM.")
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            except ProcessLookupError:
                return

    def ensure_scout_process(self) -> None:
        if not self.start_scout_base:
            return
        if self.scout_proc is not None and self.scout_proc.poll() is None:
            return
        if self.now_ns() - self.last_scout_start_ns < int(self.restart_delay_sec * 1e9):
            return
        self.scout_proc = self.start_process("scout_base", self.build_scout_cmd())
        self.last_scout_start_ns = self.now_ns()

    def ensure_nav_process(self) -> None:
        if self.nav_proc is not None and self.nav_proc.poll() is None:
            return
        if self.now_ns() - self.last_nav_start_ns < int(self.restart_delay_sec * 1e9):
            return
        self.nav_proc = self.start_process("b_nav_chain", self.build_nav_cmd())
        self.last_nav_start_ns = self.now_ns()

    def pre_nav_ready(self) -> bool:
        missing = [topic for topic in self.wait_topics if self.count_publishers(topic) == 0]
        if missing:
            now_ns = self.now_ns()
            if now_ns - self.last_wait_log_ns >= int(2e9):
                self.get_logger().info(f"Waiting for pre-nav topics: {', '.join(missing)}")
                self.last_wait_log_ns = now_ns
            return False
        return True

    def on_timer(self) -> None:
        self.ensure_scout_process()
        if not self.pre_nav_ready():
            return
        self.ensure_nav_process()

    def destroy_node(self) -> bool:
        self.stop_process("b_nav_chain", self.nav_proc)
        self.stop_process("scout_base", self.scout_proc)
        return super().destroy_node()


def main() -> None:
    rclpy.init()
    node = BBringupSupervisor()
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
