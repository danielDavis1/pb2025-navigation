#!/usr/bin/env python3

import math
from copy import deepcopy
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseStamped, Quaternion
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Path
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, String
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_to_quat(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(0.5 * yaw)
    q.w = math.cos(0.5 * yaw)
    return q


def as_bool(value) -> bool:
    if isinstance(value, bool):
        return value
    if value is None:
        return False
    return str(value).strip().lower() in ("1", "true", "yes", "on")


def quat_to_yaw(q: Quaternion) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def angle_diff(a: float, b: float) -> float:
    diff = a - b
    while diff > math.pi:
        diff -= 2.0 * math.pi
    while diff < -math.pi:
        diff += 2.0 * math.pi
    return diff


def clamp(value: float, low: float, high: float) -> float:
    return min(max(value, low), high)


class VizantiFollowPathBridge(Node):
    def __init__(self) -> None:
        super().__init__("vizanti_followpath_bridge")

        self.declare_parameter("path_topic", "/vizanti_waypoints_path")
        self.declare_parameter("action_name", "/follow_path")
        self.declare_parameter("start_topic", "/traj_execute_selected")
        self.declare_parameter("controller_id", "FollowPath")
        self.declare_parameter("goal_checker_id", "general_goal_checker")
        self.declare_parameter("detour_active_topic", "/detour_manager/active")
        self.declare_parameter("traj_preview_topic", "/traj_preview")
        self.declare_parameter("backend_status_topic", "/task_manager/status")
        self.declare_parameter("localization_ready_topic", "/localization_ready")
        self.declare_parameter("require_localization_ready", False)
        self.declare_parameter("robot_base_frame", "base_footprint")
        self.declare_parameter("start_from_closest_waypoint", True)
        self.declare_parameter("trim_projection_enabled", True)
        self.declare_parameter("trim_backtrack_tolerance_m", 0.5)
        self.declare_parameter("trim_use_heading_gate", True)
        self.declare_parameter("trim_max_heading_error_deg", 100.0)
        self.declare_parameter("trim_duplicate_points", True)
        self.declare_parameter("min_segment_length", 0.05)
        self.declare_parameter("corner_smoothing_enabled", True)
        self.declare_parameter("corner_radius", 1.0)
        self.declare_parameter("corner_min_angle_deg", 20.0)
        self.declare_parameter("corner_max_radius_ratio", 0.35)
        self.declare_parameter("resample_interval", 0.2)
        self.declare_parameter("start_transition_enabled", True)
        self.declare_parameter("start_transition_min_distance_m", 0.4)
        self.declare_parameter("start_transition_max_distance_m", 2.5)
        self.declare_parameter("start_transition_handle_ratio", 0.5)
        self.declare_parameter("start_transition_min_handle_m", 0.3)
        self.declare_parameter("start_transition_max_handle_m", 1.2)

        self.path_topic = self.get_parameter("path_topic").value
        self.action_name = self.get_parameter("action_name").value
        self.start_topic = self.get_parameter("start_topic").value
        self.controller_id = self.get_parameter("controller_id").value
        self.goal_checker_id = self.get_parameter("goal_checker_id").value
        self.detour_active_topic = self.get_parameter("detour_active_topic").value
        self.traj_preview_topic = self.get_parameter("traj_preview_topic").value
        self.backend_status_topic = self.get_parameter("backend_status_topic").value
        self.localization_ready_topic = self.get_parameter("localization_ready_topic").value
        self.require_localization_ready = as_bool(
            self.get_parameter("require_localization_ready").value
        )
        self.robot_base_frame = self.get_parameter("robot_base_frame").value
        self.start_from_closest_waypoint = as_bool(
            self.get_parameter("start_from_closest_waypoint").value
        )
        self.trim_projection_enabled = as_bool(
            self.get_parameter("trim_projection_enabled").value
        )
        self.trim_backtrack_tolerance_m = float(
            self.get_parameter("trim_backtrack_tolerance_m").value
        )
        self.trim_use_heading_gate = as_bool(
            self.get_parameter("trim_use_heading_gate").value
        )
        self.trim_max_heading_error_deg = float(
            self.get_parameter("trim_max_heading_error_deg").value
        )
        self.trim_duplicate_points = as_bool(self.get_parameter("trim_duplicate_points").value)
        self.min_segment_length = float(self.get_parameter("min_segment_length").value)
        self.corner_smoothing_enabled = as_bool(
            self.get_parameter("corner_smoothing_enabled").value
        )
        self.corner_radius = float(self.get_parameter("corner_radius").value)
        self.corner_min_angle_deg = float(self.get_parameter("corner_min_angle_deg").value)
        self.corner_max_radius_ratio = float(
            self.get_parameter("corner_max_radius_ratio").value
        )
        self.resample_interval = float(self.get_parameter("resample_interval").value)
        self.start_transition_enabled = as_bool(
            self.get_parameter("start_transition_enabled").value
        )
        self.start_transition_min_distance_m = float(
            self.get_parameter("start_transition_min_distance_m").value
        )
        self.start_transition_max_distance_m = float(
            self.get_parameter("start_transition_max_distance_m").value
        )
        self.start_transition_handle_ratio = float(
            self.get_parameter("start_transition_handle_ratio").value
        )
        self.start_transition_min_handle_m = float(
            self.get_parameter("start_transition_min_handle_m").value
        )
        self.start_transition_max_handle_m = float(
            self.get_parameter("start_transition_max_handle_m").value
        )

        self.detour_active = False
        self.pending_path: Optional[Path] = None
        self.last_path: Optional[Path] = None
        self.last_raw_count = 0
        self.last_smoothed_count = 0
        self.last_resampled_count = 0
        self.last_total_length = 0.0
        self.last_first_yaw_deg = 0.0
        self.last_last_yaw_deg = 0.0
        self.last_trim_s: Optional[float] = None
        self.last_trim_info = "trim=none"
        self.last_prepare_rejection: Optional[str] = None
        self.goal_handle = None
        self.goal_active = False
        self.paused = False
        self.held_by_detour = False
        self.pending_start_requested = False
        self.localization_ready = not self.require_localization_ready

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.client = ActionClient(self, FollowPath, self.action_name)
        self.status_pub = self.create_publisher(String, self.backend_status_topic, 10)
        preview_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.traj_preview_pub = self.create_publisher(
            Path, self.traj_preview_topic, preview_qos
        )
        self.create_subscription(Path, self.path_topic, self.on_path, 10)
        self.create_subscription(Bool, self.detour_active_topic, self.on_detour_active, 10)
        self.create_subscription(
            Bool, self.localization_ready_topic, self.on_localization_ready, 10
        )
        self.create_subscription(Empty, self.start_topic, self.on_start, 10)
        self.create_subscription(Empty, "/pause_follow_path", self.on_pause, 10)
        self.create_subscription(Empty, "/stop_follow_path", self.on_stop, 10)
        self.create_subscription(Empty, "/resume_follow_path", self.on_resume, 10)

        self.add_on_set_parameters_callback(self.on_params)
        self.get_logger().info(
            f"vizanti_followpath_bridge started: path={self.path_topic} action={self.action_name}"
        )
        self.publish_status("idle")

    def on_params(self, params):
        for p in params:
            if p.name == "controller_id":
                self.controller_id = p.value
            elif p.name == "goal_checker_id":
                self.goal_checker_id = p.value
            elif p.name == "start_from_closest_waypoint":
                self.start_from_closest_waypoint = as_bool(p.value)
            elif p.name == "trim_projection_enabled":
                self.trim_projection_enabled = as_bool(p.value)
            elif p.name == "trim_backtrack_tolerance_m":
                self.trim_backtrack_tolerance_m = float(p.value)
            elif p.name == "trim_use_heading_gate":
                self.trim_use_heading_gate = as_bool(p.value)
            elif p.name == "trim_max_heading_error_deg":
                self.trim_max_heading_error_deg = float(p.value)
            elif p.name == "corner_smoothing_enabled":
                self.corner_smoothing_enabled = as_bool(p.value)
            elif p.name == "corner_radius":
                self.corner_radius = float(p.value)
            elif p.name == "corner_min_angle_deg":
                self.corner_min_angle_deg = float(p.value)
            elif p.name == "corner_max_radius_ratio":
                self.corner_max_radius_ratio = float(p.value)
            elif p.name == "resample_interval":
                if float(p.value) <= 0.0:
                    result = SetParametersResult()
                    result.successful = False
                    result.reason = "resample_interval must be > 0"
                    return result
                self.resample_interval = float(p.value)
            elif p.name == "start_transition_enabled":
                self.start_transition_enabled = as_bool(p.value)
            elif p.name == "start_transition_min_distance_m":
                self.start_transition_min_distance_m = float(p.value)
            elif p.name == "start_transition_max_distance_m":
                self.start_transition_max_distance_m = float(p.value)
            elif p.name == "start_transition_handle_ratio":
                self.start_transition_handle_ratio = float(p.value)
            elif p.name == "start_transition_min_handle_m":
                self.start_transition_min_handle_m = float(p.value)
            elif p.name == "start_transition_max_handle_m":
                self.start_transition_max_handle_m = float(p.value)
        result = SetParametersResult()
        result.successful = True
        return result

    def on_pause(self, _msg: Empty) -> None:
        self.paused = True
        self.cancel_goal()
        self.publish_status("paused")

    def on_start(self, _msg: Empty) -> None:
        self.pending_start_requested = True
        if self.last_path is None:
            self.get_logger().warning("Start requested but no cached Vizanti path is available.")
            return
        self.publish_traj_preview(self.last_path)
        path_to_send = self.prepare_start_path(self.last_path)
        if path_to_send is None:
            self.pending_path = None
            self.pending_start_requested = False
            if self.handle_prepare_rejection("Start requested"):
                return
            self.publish_status("finished")
            self.get_logger().info(
                "Start requested but path is already finished; nothing to send."
            )
            return
        self.pending_path = path_to_send
        self.paused = False
        if self.require_localization_ready and not self.localization_ready:
            self.get_logger().info("Start requested before localization is ready; buffering path.")
            self.publish_status("waiting_localization_ready")
            return
        if self.detour_active:
            self.get_logger().info(
                "Start requested during detour, keeping last Vizanti path buffered."
            )
            self.publish_status("buffered")
            return
        if self.goal_active:
            self.get_logger().info(
                "Start requested, canceling active goal and replaying last Vizanti path."
            )
            self.cancel_goal()
        else:
            self.get_logger().info("Start requested, replaying last Vizanti path.")
        self.send_path(path_to_send)

    def on_stop(self, _msg: Empty) -> None:
        self.pending_path = None
        self.pending_start_requested = False
        self.paused = False
        self.held_by_detour = False
        self.last_trim_s = None
        self.last_trim_info = "trim=none"
        self.last_prepare_rejection = None
        self.cancel_goal()
        self.publish_status("stopped")

    def on_resume(self, _msg: Empty) -> None:
        if not self.paused:
            self.get_logger().info("Resume requested but bridge is not paused; ignoring.")
            return
        if self.require_localization_ready and not self.localization_ready:
            self.pending_start_requested = True
            self.publish_status("waiting_localization_ready")
            return
        self.paused = False
        if self.detour_active or self.goal_active:
            if self.detour_active:
                self.publish_status("held_by_detour")
            return
        if self.last_path is not None:
            self.pending_path = self.prepare_start_path(self.last_path)
            if self.pending_path is None:
                self.pending_start_requested = False
                if self.handle_prepare_rejection("Resume requested"):
                    return
                self.publish_status("finished")
                self.get_logger().info(
                    "Resume requested but path is already finished; nothing to send."
                )
                return
            self.get_logger().info("Resume requested, replaying last buffered Vizanti path.")
            self.publish_traj_preview(self.last_path)
            self.send_path(self.pending_path)
            return
        if self.pending_path is not None:
            self.send_path(self.pending_path)
            return
        self.get_logger().warning("Resume requested but no cached Vizanti path is available.")

    def on_detour_active(self, msg: Bool) -> None:
        was_active = self.detour_active
        self.detour_active = bool(msg.data)
        if self.detour_active and not was_active:
            self.held_by_detour = True
            self.cancel_goal()
            self.publish_status("held_by_detour")
        elif was_active and not self.detour_active:
            self.held_by_detour = False
            if self.paused:
                self.publish_status("paused")
                return
            if self.goal_active:
                return
            if self.last_path is not None:
                self.pending_path = self.prepare_start_path(self.last_path)
                if self.pending_path is None:
                    if self.handle_prepare_rejection("Detour released"):
                        return
                    self.publish_status("finished")
                    self.get_logger().info(
                        "Detour released but cached path is already finished; nothing to send."
                    )
                    return
                self.publish_traj_preview(self.last_path)
                self.get_logger().info(
                    "Detour released, replaying buffered path from closest waypoint."
                )
            if self.pending_path is None:
                return
            self.send_path(self.pending_path)

    def on_localization_ready(self, msg: Bool) -> None:
        was_ready = self.localization_ready
        self.localization_ready = bool(msg.data)
        if self.localization_ready and not was_ready:
            self.get_logger().info("Localization ready gate opened.")
            if (
                self.require_localization_ready
                and self.pending_start_requested
                and self.pending_path is not None
                and not self.goal_active
                and not self.paused
                and not self.detour_active
                and not self.held_by_detour
            ):
                self.send_path(self.pending_path)
                return
        elif was_ready and not self.localization_ready:
            self.get_logger().warning("Localization ready gate closed.")

    def on_path(self, msg: Path) -> None:
        normalized = self.normalize_path(msg)
        if normalized is None:
            self.get_logger().warning("Received invalid path, ignoring.")
            return
        self.last_trim_s = None
        self.last_trim_info = "trim=none"
        self.last_prepare_rejection = None
        self.pending_path = normalized
        self.last_path = normalized
        self.publish_traj_preview(normalized)
        self.get_logger().info("Cached Vizanti path. Waiting for explicit start.")
        self.publish_status("buffered")
        if (
            self.require_localization_ready
            and self.pending_start_requested
            and self.localization_ready
            and not self.goal_active
            and not self.paused
            and not self.detour_active
            and not self.held_by_detour
        ):
            self.send_path(self.pending_path)

    def normalize_path(self, msg: Path) -> Optional[Path]:
        raw_count = len(msg.poses)
        if len(msg.poses) < 2:
            self.get_logger().warning(
                f"Rejecting path with {raw_count} poses; at least 2 are required."
            )
            return None

        out = Path()
        out.header = msg.header
        out.header.frame_id = "map"

        out.poses.append(msg.poses[0])
        for pose in msg.poses[1:]:
            last = out.poses[-1].pose.position
            curr = pose.pose.position
            dist = math.hypot(curr.x - last.x, curr.y - last.y)
            if self.trim_duplicate_points and dist < self.min_segment_length:
                continue
            out.poses.append(pose)

        if len(out.poses) < 2:
            self.get_logger().warning(
                f"Rejecting path with {raw_count} raw poses; only "
                f"{len(out.poses)} remain after duplicate trimming."
            )
            return None

        smoothed = self.smooth_path(out) if self.corner_smoothing_enabled else out
        if smoothed is None or len(smoothed.poses) < 2:
            self.get_logger().warning("Path smoothing produced an invalid path, ignoring.")
            return None

        return self.resample_path(smoothed, raw_count, len(smoothed.poses))

    def path_length(self, path: Path) -> float:
        total = 0.0
        for i in range(len(path.poses) - 1):
            a = path.poses[i].pose.position
            b = path.poses[i + 1].pose.position
            total += math.hypot(b.x - a.x, b.y - a.y)
        return total

    def build_arc_lengths(self, path: Path) -> list[float]:
        lengths = [0.0]
        for i in range(len(path.poses) - 1):
            a = path.poses[i].pose.position
            b = path.poses[i + 1].pose.position
            lengths.append(lengths[-1] + math.hypot(b.x - a.x, b.y - a.y))
        return lengths

    def pose_at_distance(self, path: Path, distance: float) -> PoseStamped:
        remaining = distance
        for i in range(len(path.poses) - 1):
            start = path.poses[i].pose.position
            end = path.poses[i + 1].pose.position
            dx = end.x - start.x
            dy = end.y - start.y
            segment_length = math.hypot(dx, dy)
            if segment_length <= 1e-9:
                continue
            if remaining <= segment_length or i == len(path.poses) - 2:
                ratio = min(max(remaining / segment_length, 0.0), 1.0)
                pose = deepcopy(path.poses[i])
                pose.pose.position.x = start.x + ratio * dx
                pose.pose.position.y = start.y + ratio * dy
                pose.pose.position.z = start.z + ratio * (end.z - start.z)
                return pose
            remaining -= segment_length

        pose = deepcopy(path.poses[-1])
        return pose

    def make_pose_like(self, template: PoseStamped, x: float, y: float, z: float = 0.0) -> PoseStamped:
        pose = deepcopy(template)
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z
        return pose

    def smooth_path(self, path: Path) -> Optional[Path]:
        if len(path.poses) < 3:
            return path

        interval = max(self.resample_interval, 1e-3)
        min_angle = math.radians(max(0.0, self.corner_min_angle_deg))
        radius_ratio = max(0.0, self.corner_max_radius_ratio)
        base_radius = max(0.0, self.corner_radius)

        out = Path()
        out.header = path.header
        out.header.frame_id = "map"
        out.poses.append(deepcopy(path.poses[0]))

        for i in range(1, len(path.poses) - 1):
            a = path.poses[i - 1].pose.position
            b = path.poses[i].pose.position
            c = path.poses[i + 1].pose.position

            v_in_x = b.x - a.x
            v_in_y = b.y - a.y
            v_out_x = c.x - b.x
            v_out_y = c.y - b.y
            len_in = math.hypot(v_in_x, v_in_y)
            len_out = math.hypot(v_out_x, v_out_y)

            if len_in <= self.min_segment_length or len_out <= self.min_segment_length:
                out.poses.append(deepcopy(path.poses[i]))
                continue

            dir_in_x = v_in_x / len_in
            dir_in_y = v_in_y / len_in
            dir_out_x = v_out_x / len_out
            dir_out_y = v_out_y / len_out
            turn = abs(angle_diff(math.atan2(dir_out_y, dir_out_x), math.atan2(dir_in_y, dir_in_x)))

            if turn < min_angle or base_radius <= 1e-6 or radius_ratio <= 1e-6:
                out.poses.append(deepcopy(path.poses[i]))
                continue

            r = min(base_radius, len_in * radius_ratio, len_out * radius_ratio)
            if r <= self.min_segment_length:
                out.poses.append(deepcopy(path.poses[i]))
                continue

            p1_x = b.x - dir_in_x * r
            p1_y = b.y - dir_in_y * r
            p2_x = b.x + dir_out_x * r
            p2_y = b.y + dir_out_y * r

            if not out.poses:
                out.poses.append(self.make_pose_like(path.poses[i], p1_x, p1_y, b.z))
            else:
                last = out.poses[-1].pose.position
                if math.hypot(p1_x - last.x, p1_y - last.y) >= self.min_segment_length:
                    out.poses.append(self.make_pose_like(path.poses[i], p1_x, p1_y, b.z))

            curve_len = math.hypot(p2_x - p1_x, p2_y - p1_y)
            steps = max(2, int(math.ceil(curve_len / interval)))
            for step in range(1, steps):
                t = step / float(steps)
                one_minus = 1.0 - t
                x = one_minus * one_minus * p1_x + 2.0 * one_minus * t * b.x + t * t * p2_x
                y = one_minus * one_minus * p1_y + 2.0 * one_minus * t * b.y + t * t * p2_y
                out.poses.append(self.make_pose_like(path.poses[i], x, y, b.z))

            out.poses.append(self.make_pose_like(path.poses[i], p2_x, p2_y, b.z))

        last = out.poses[-1].pose.position
        end = path.poses[-1].pose.position
        if math.hypot(end.x - last.x, end.y - last.y) >= self.min_segment_length:
            out.poses.append(deepcopy(path.poses[-1]))

        if len(out.poses) < 2:
            return None
        return out

    def resample_path(self, path: Path, raw_count: int, smoothed_count: int) -> Optional[Path]:
        total_length = self.path_length(path)
        if total_length <= 1e-6:
            self.get_logger().warning(
                f"Rejecting path with {raw_count} raw poses; total path length is zero."
            )
            return None

        min_pose_count = 10
        interval = max(self.resample_interval, 1e-3)
        target_count = int(math.floor(total_length / interval)) + 1
        if abs((target_count - 1) * interval - total_length) > 1e-6:
            target_count += 1
        if target_count < min_pose_count:
            self.get_logger().warning(
                "Path is too short for the configured resample interval: "
                f"length={total_length:.2f}m interval={self.resample_interval:.2f}m; "
                f"forcing {min_pose_count} poses."
            )
            target_count = min_pose_count

        if target_count <= 1:
            return None

        effective_interval = total_length / float(target_count - 1)
        stamp = self.get_clock().now().to_msg()
        out = Path()
        out.header = path.header
        out.header.frame_id = "map"
        out.header.stamp = stamp

        for i in range(target_count):
            sample_distance = min(effective_interval * i, total_length)
            pose = self.pose_at_distance(path, sample_distance)
            pose.header.frame_id = out.header.frame_id
            pose.header.stamp = stamp
            out.poses.append(pose)

        self.recompute_path_yaws(out)
        self.last_raw_count = raw_count
        self.last_smoothed_count = smoothed_count
        self.last_resampled_count = len(out.poses)
        self.last_total_length = total_length
        self.last_first_yaw_deg = self.pose_yaw_deg(out.poses[0])
        self.last_last_yaw_deg = self.pose_yaw_deg(out.poses[-1])
        self.get_logger().info(self.format_path_stats("FollowPath path resampled", out))
        return out

    def recompute_path_yaws(self, path: Path) -> None:
        if len(path.poses) < 2:
            return

        yaws = []
        for i in range(len(path.poses)):
            if i == 0:
                p0 = path.poses[0].pose.position
                p1 = path.poses[1].pose.position
            elif i == len(path.poses) - 1:
                path.poses[i].pose.orientation = path.poses[i - 1].pose.orientation
                continue
            else:
                p0 = path.poses[i - 1].pose.position
                p1 = path.poses[i + 1].pose.position
            yaw = math.atan2(p1.y - p0.y, p1.x - p0.x)
            if yaws:
                yaw = yaws[-1] + angle_diff(yaw, yaws[-1])
            yaws.append(yaw)
            path.poses[i].pose.orientation = yaw_to_quat(yaw)

    def pose_yaw_deg(self, pose: PoseStamped) -> float:
        return math.degrees(quat_to_yaw(pose.pose.orientation))

    def format_path_stats(self, prefix: str, path: Path) -> str:
        return (
            f"{prefix}: raw poses={self.last_raw_count} "
            f"smoothed poses={self.last_smoothed_count} "
            f"resampled poses={len(path.poses)} "
            f"total length={self.path_length(path):.2f}m "
            f"first yaw={self.pose_yaw_deg(path.poses[0]):.1f}deg "
            f"last yaw={self.pose_yaw_deg(path.poses[-1]):.1f}deg "
            f"smoothing enabled={int(self.corner_smoothing_enabled)} "
            f"{self.last_trim_info}"
        )

    def prepare_start_path(self, path: Path) -> Optional[Path]:
        self.last_prepare_rejection = None
        if not self.start_from_closest_waypoint:
            return path
        trimmed = self.trim_path_from_closest(path)
        return trimmed

    def handle_prepare_rejection(self, context: str) -> bool:
        if self.last_prepare_rejection is None:
            return False
        self.publish_status(self.last_prepare_rejection)
        self.get_logger().warning(
            f"{context} rejected: {self.last_prepare_rejection}; {self.last_trim_info}"
        )
        return True

    def trim_path_from_closest(self, path: Path) -> Optional[Path]:
        if len(path.poses) < 2:
            return None

        frame_id = path.header.frame_id or "map"
        try:
            tf = self.tf_buffer.lookup_transform(
                frame_id,
                self.robot_base_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.2),
            )
        except TransformException as exc:
            self.get_logger().warning(
                f"TF lookup failed ({frame_id} <- {self.robot_base_frame}): {exc}"
            )
            return path

        robot_pose = PoseStamped()
        robot_pose.header.frame_id = frame_id
        robot_pose.header.stamp = tf.header.stamp
        robot_pose.pose.position.x = tf.transform.translation.x
        robot_pose.pose.position.y = tf.transform.translation.y
        robot_pose.pose.position.z = tf.transform.translation.z
        robot_pose.pose.orientation = tf.transform.rotation

        if self.trim_projection_enabled:
            projected = self.project_pose_to_path_segments(path, robot_pose, self.last_trim_s)
            if projected is None:
                self.get_logger().warning(
                    "Projection trim failed; falling back to nearest-pose trimming."
                )
            else:
                segment_idx, ratio, projected_pose, trim_s, distance = projected
                if (
                    self.start_transition_enabled
                    and distance > self.start_transition_max_distance_m
                ):
                    previous_trim_s = self.last_trim_s
                    self.last_trim_s = trim_s
                    self.last_prepare_rejection = "rejected:start_too_far"
                    last_trim_text = (
                        "none"
                        if previous_trim_s is None else f"{previous_trim_s:.2f}"
                    )
                    self.last_trim_info = (
                        "trim method=projection start_transition=rejected "
                        f"transition_distance={distance:.2f} transition_points=0 "
                        f"trim_s={trim_s:.2f} last_trim_s={last_trim_text} "
                        f"remaining_length=0.00 projected_segment={segment_idx} "
                        f"projection_t={ratio:.2f} projection_distance={distance:.2f}m"
                    )
                    return None

                out = Path()
                out.header = path.header
                transition_points = 0
                transition_state = "0"
                if (
                    self.start_transition_enabled
                    and distance >= self.start_transition_min_distance_m
                ):
                    transition = self.build_start_transition(
                        path.header,
                        robot_pose,
                        projected_pose,
                        distance,
                    )
                    out.poses.extend(transition)
                    transition_points = len(transition)
                    transition_state = "1"
                else:
                    out.poses.append(projected_pose)
                self.append_remaining_path(out, path, segment_idx)
                if len(out.poses) < 2 or self.path_length(out) <= self.min_segment_length:
                    self.last_trim_s = trim_s
                    self.last_trim_info = (
                        "trim method=projection path_finished=1 "
                        f"start_transition={transition_state} "
                        f"transition_distance={distance:.2f} "
                        f"transition_points={transition_points} "
                        f"trim_s={trim_s:.2f} last_trim_s={self.last_trim_s:.2f} "
                        f"remaining_length=0.00 projected_segment={segment_idx} "
                        f"projection_t={ratio:.2f} projection_distance={distance:.2f}m"
                    )
                    return None
                self.recompute_path_yaws(out)
                previous_trim_s = self.last_trim_s
                self.last_trim_s = trim_s
                last_trim_text = "none" if previous_trim_s is None else f"{previous_trim_s:.2f}"
                self.last_trim_info = (
                    "trim method=projection "
                    f"start_transition={transition_state} "
                    f"transition_distance={distance:.2f} "
                    f"transition_points={transition_points} "
                    f"trim_s={trim_s:.2f} last_trim_s={last_trim_text} "
                    f"remaining_length={self.path_length(out):.2f} "
                    f"projected_segment={segment_idx} projection_t={ratio:.2f} "
                    f"projection_distance={distance:.2f}m"
                )
                return out

        rx = robot_pose.pose.position.x
        ry = robot_pose.pose.position.y
        best_idx = 0
        best_d2 = float("inf")
        for i, pose in enumerate(path.poses):
            px = pose.pose.position.x
            py = pose.pose.position.y
            d2 = (px - rx) ** 2 + (py - ry) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_idx = i

        if best_idx + 1 >= len(path.poses):
            return None

        out = Path()
        out.header = path.header
        out.poses = list(path.poses[best_idx:])
        self.recompute_path_yaws(out)
        self.last_trim_info = (
            "trim method=nearest_pose "
            f"trim_s=unknown last_trim_s={self.last_trim_s if self.last_trim_s is not None else 'none'} "
            f"remaining_length={self.path_length(out):.2f} projected_segment={best_idx} "
            f"projection_distance={math.sqrt(best_d2):.2f}m"
        )
        return out

    def remove_duplicate_leading_pose(self, path: Path) -> None:
        while len(path.poses) >= 2:
            a = path.poses[0].pose.position
            b = path.poses[1].pose.position
            if math.hypot(b.x - a.x, b.y - a.y) >= self.min_segment_length:
                break
            del path.poses[1]

    def append_remaining_path(self, out: Path, path: Path, segment_idx: int) -> None:
        for pose in path.poses[segment_idx + 1:]:
            if not out.poses:
                out.poses.append(deepcopy(pose))
                continue
            last = out.poses[-1].pose.position
            curr = pose.pose.position
            if math.hypot(curr.x - last.x, curr.y - last.y) >= self.min_segment_length:
                out.poses.append(deepcopy(pose))

    def build_start_transition(
        self,
        header,
        robot_pose: PoseStamped,
        projected_pose: PoseStamped,
        distance: float,
    ) -> list[PoseStamped]:
        interval = max(self.resample_interval, 1e-3)
        steps = max(2, int(math.ceil(distance / interval)))
        handle_min = max(0.0, self.start_transition_min_handle_m)
        handle_max = max(handle_min, self.start_transition_max_handle_m)
        handle = clamp(
            distance * max(0.0, self.start_transition_handle_ratio),
            handle_min,
            handle_max,
        )

        robot = robot_pose.pose.position
        projected = projected_pose.pose.position
        robot_yaw = quat_to_yaw(robot_pose.pose.orientation)
        path_yaw = quat_to_yaw(projected_pose.pose.orientation)

        p0_x, p0_y, p0_z = robot.x, robot.y, robot.z
        p3_x, p3_y, p3_z = projected.x, projected.y, projected.z
        p1_x = p0_x + handle * math.cos(robot_yaw)
        p1_y = p0_y + handle * math.sin(robot_yaw)
        p2_x = p3_x - handle * math.cos(path_yaw)
        p2_y = p3_y - handle * math.sin(path_yaw)

        poses: list[PoseStamped] = []
        for step in range(steps + 1):
            t = step / float(steps)
            one_minus = 1.0 - t
            x = (
                one_minus * one_minus * one_minus * p0_x
                + 3.0 * one_minus * one_minus * t * p1_x
                + 3.0 * one_minus * t * t * p2_x
                + t * t * t * p3_x
            )
            y = (
                one_minus * one_minus * one_minus * p0_y
                + 3.0 * one_minus * one_minus * t * p1_y
                + 3.0 * one_minus * t * t * p2_y
                + t * t * t * p3_y
            )
            z = p0_z + t * (p3_z - p0_z)
            pose = self.make_pose_like(projected_pose, x, y, z)
            pose.header = header
            poses.append(pose)
        return poses

    def project_pose_to_path_segments(
        self,
        path: Path,
        robot_pose: PoseStamped,
        last_trim_s: Optional[float] = None,
    ) -> Optional[tuple[int, float, PoseStamped, float, float]]:
        if len(path.poses) < 2:
            return None

        cum_s = self.build_arc_lengths(path)
        if len(cum_s) != len(path.poses):
            return None

        rx = robot_pose.pose.position.x
        ry = robot_pose.pose.position.y
        robot_yaw = quat_to_yaw(robot_pose.pose.orientation)
        max_heading_error = math.radians(max(0.0, self.trim_max_heading_error_deg))

        best = None
        best_score = float("inf")
        fallback = None
        fallback_score = float("inf")

        for i in range(len(path.poses) - 1):
            start = path.poses[i].pose.position
            end = path.poses[i + 1].pose.position
            vx = end.x - start.x
            vy = end.y - start.y
            segment_len2 = vx * vx + vy * vy
            if segment_len2 <= 1e-9:
                continue
            segment_len = math.sqrt(segment_len2)
            t = ((rx - start.x) * vx + (ry - start.y) * vy) / segment_len2
            t = min(max(t, 0.0), 1.0)
            qx = start.x + t * vx
            qy = start.y + t * vy
            distance = math.hypot(rx - qx, ry - qy)
            s = cum_s[i] + t * segment_len

            if last_trim_s is not None and s < last_trim_s - self.trim_backtrack_tolerance_m:
                continue

            segment_yaw = math.atan2(vy, vx)
            heading_error = abs(angle_diff(segment_yaw, robot_yaw))
            heading_penalty = 0.0
            heading_ok = True
            if self.trim_use_heading_gate and heading_error > max_heading_error:
                heading_ok = False
                heading_penalty = 1000.0 + heading_error

            score = distance + heading_penalty
            candidate = (i, t, qx, qy, s, distance)
            if score < fallback_score:
                fallback_score = score
                fallback = candidate
            if heading_ok and distance < best_score:
                best_score = distance
                best = candidate

        chosen = best if best is not None else fallback
        if chosen is None:
            return None

        segment_idx, ratio, qx, qy, trim_s, distance = chosen
        projected_pose = deepcopy(path.poses[segment_idx])
        projected_pose.pose.position.x = qx
        projected_pose.pose.position.y = qy
        projected_pose.pose.position.z = (
            path.poses[segment_idx].pose.position.z +
            ratio * (
                path.poses[segment_idx + 1].pose.position.z -
                path.poses[segment_idx].pose.position.z
            )
        )
        segment_start = path.poses[segment_idx].pose.position
        segment_end = path.poses[segment_idx + 1].pose.position
        projected_pose.pose.orientation = yaw_to_quat(
            math.atan2(segment_end.y - segment_start.y, segment_end.x - segment_start.x)
        )
        return segment_idx, ratio, projected_pose, trim_s, distance

    def send_path(self, path: Path) -> None:
        if len(path.poses) < 2:
            self.get_logger().warning("Refusing to send FollowPath goal with fewer than 2 poses.")
            return
        if not self.client.wait_for_server(timeout_sec=1.0):
            self.get_logger().error("FollowPath action server not available.")
            return

        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = self.controller_id
        goal.goal_checker_id = self.goal_checker_id

        self.get_logger().info(self.format_path_stats("Sending FollowPath goal", path))
        self.publish_status("sending")
        send_future = self.client.send_goal_async(
            goal,
            feedback_callback=self.on_feedback,
        )
        send_future.add_done_callback(self.on_goal_response)

    def publish_traj_preview(self, path: Path) -> None:
        preview = deepcopy(path)
        stamp = self.get_clock().now().to_msg()
        preview.header.frame_id = preview.header.frame_id or "map"
        preview.header.stamp = stamp
        for pose in preview.poses:
            pose.header.frame_id = preview.header.frame_id
            pose.header.stamp = stamp
        self.traj_preview_pub.publish(preview)

    def on_goal_response(self, future) -> None:
        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.goal_handle = None
            self.goal_active = False
            self.pending_start_requested = False
            self.get_logger().error("FollowPath goal rejected.")
            return
        self.goal_handle = goal_handle
        self.goal_active = True
        self.pending_start_requested = False
        self.get_logger().info("FollowPath goal accepted.")
        self.publish_status("active")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.on_result)

    def on_feedback(self, feedback) -> None:
        if feedback is None:
            return
        fb = feedback.feedback
        self.get_logger().debug(
            f"dist={fb.distance_to_goal:.3f} speed={fb.speed:.3f}"
        )

    def on_result(self, future) -> None:
        self.goal_active = False
        self.goal_handle = None
        self.pending_start_requested = False
        wrapped = future.result()
        if wrapped is None:
            self.get_logger().warning("FollowPath result missing.")
            self.publish_status("result_missing")
            return
        self.get_logger().info(f"FollowPath finished with status={wrapped.status}")
        self.publish_status(f"finished:{wrapped.status}")

    def cancel_goal(self) -> None:
        if self.goal_handle is None or not self.goal_active:
            return
        cancel_future = self.goal_handle.cancel_goal_async()
        cancel_future.add_done_callback(
            lambda _: self.get_logger().info("FollowPath goal canceled.")
        )
        self.goal_active = False
        self.goal_handle = None
        self.publish_status("canceled")

    def publish_status(self, status: str) -> None:
        self.status_pub.publish(String(data=f"backend=detour;executor={status}"))


def main() -> None:
    rclpy.init()
    node = VizantiFollowPathBridge()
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
