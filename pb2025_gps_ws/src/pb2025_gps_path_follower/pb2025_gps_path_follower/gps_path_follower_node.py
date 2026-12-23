#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from pb2025_mission_msgs.msg import FollowerEvent, MissionProgress, MissionState, ProcessedPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool

from .follower_core import (
    compute_cross_track_error,
    compute_pure_pursuit_cmd,
    heading_imu_to_enu_yaw,
    interpolate_path_by_s,
    normalize_angle,
    point_distance,
    project_pose_to_path_window,
    quaternion_to_yaw,
    update_current_s,
)


def latched_qos():
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def cmd_qos():
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)


class GpsPathFollower(Node):
    def __init__(self):
        super().__init__('gps_path_follower')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('active_path_topic', '/gps_mission/active_path')
        self.declare_parameter('mission_state_topic', '/gps_mission/state')
        self.declare_parameter('odom_topic', '/odometry/gps_map')
        self.declare_parameter('heading_topic', '/gps/heading_imu')
        self.declare_parameter('localization_ready_topic', '/pb2025_gps/localization_ready')
        self.declare_parameter('cmd_vel_topic', '/pb2025_gps/cmd_vel_raw')
        self.declare_parameter('progress_topic', '/gps_follower/progress')
        self.declare_parameter('debug_target_topic', '/gps_follower/debug_target')
        self.declare_parameter('debug_projection_topic', '/gps_follower/debug_projection')
        self.declare_parameter('event_topic', '/gps_follower/event')
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('control_mode', 'pure_pursuit')
        self.declare_parameter('speed.default_linear', 0.25)
        self.declare_parameter('speed.min_linear', 0.08)
        self.declare_parameter('speed.max_linear', 0.5)
        self.declare_parameter('speed.reverse_enabled', False)
        self.declare_parameter('lookahead.min_distance', 1.2)
        self.declare_parameter('lookahead.max_distance', 3.0)
        self.declare_parameter('lookahead.gain', 1.5)
        self.declare_parameter('lookahead.corner_scale', 0.75)
        self.declare_parameter('lookahead.end_scale', 0.6)
        self.declare_parameter('heading.source', 'auto')
        self.declare_parameter('heading.base_odom_topic', '/odom')
        self.declare_parameter('heading.odom_twist_threshold', 0.05)
        self.declare_parameter('heading.odom_timeout', 0.8)
        self.declare_parameter('start.mode', 'from_beginning')
        self.declare_parameter('start.max_start_distance', 1.0)
        self.declare_parameter('start.max_initial_heading_error_deg', 60.0)
        self.declare_parameter('start.reset_current_s_on_new_path', True)
        self.declare_parameter('progress.search_backward_distance', 0.5)
        self.declare_parameter('progress.search_forward_distance', 5.0)
        self.declare_parameter('progress.max_s_jump_per_cycle', 0.8)
        self.declare_parameter('progress.allow_reverse_progress', False)
        self.declare_parameter('limits.max_angular_z', 0.5)
        self.declare_parameter('limits.max_angular_accel', 0.3)
        self.declare_parameter('limits.cmd_lowpass_alpha', 0.3)
        self.declare_parameter('safety.cross_track_warn_error', 0.8)
        self.declare_parameter('safety.cross_track_slow_error', 1.2)
        self.declare_parameter('safety.cross_track_stop_error', 2.0)
        self.declare_parameter('safety.heading_error_stop_deg', 90.0)
        self.declare_parameter('safety.stop_on_localization_lost', True)
        self.declare_parameter('safety.localization_timeout', 0.8)
        self.declare_parameter('safety.odom_timeout', 0.8)
        self.declare_parameter('safety.heading_timeout', 0.8)
        self.declare_parameter('align.enabled', True)
        self.declare_parameter('align.enter_heading_error_deg', 100.0)
        self.declare_parameter('align.exit_heading_error_deg', 35.0)
        self.declare_parameter('align.timeout', 12.0)
        self.declare_parameter('align.angular_z', 0.45)
        self.declare_parameter('goal.xy_tolerance', 0.4)
        self.declare_parameter('goal.s_tolerance', 0.5)
        self.declare_parameter('goal.yaw_tolerance_deg', 30.0)
        self.declare_parameter('goal.stable_time', 1.0)
        self.declare_parameter('goal.end_slowdown_distance', 2.0)
        self.declare_parameter('goal.stop_cmd_duration', 1.0)
        self.declare_parameter('debug.publish_debug', True)
        self.declare_parameter('debug.log_throttle_sec', 1.0)
        self._state = MissionState()
        self._path = None
        self._path_points = []
        self._localization_ready = False
        self._current_s = 0.0
        self._odom_xy = None
        self._heading_yaw = None
        self._odom_integrated_yaw = None
        self._base_odom_angular_speed = 0.0
        self._last_odom_time = None
        self._last_heading_time = None
        self._last_base_odom_time = None
        self._last_localization_time = None
        self._last_cmd_angular = 0.0
        self._aligning = False
        self._align_started_at = None
        self._goal_reached_since = None
        self._finished = False
        self._published_events = set()
        self._cmd_pub = self.create_publisher(Twist, self.get_parameter('cmd_vel_topic').value, cmd_qos())
        self._progress_pub = self.create_publisher(MissionProgress, self.get_parameter('progress_topic').value, 10)
        self._target_pub = self.create_publisher(PoseStamped, self.get_parameter('debug_target_topic').value, 10)
        self._projection_pub = self.create_publisher(PoseStamped, self.get_parameter('debug_projection_topic').value, 10)
        self._event_pub = self.create_publisher(FollowerEvent, self.get_parameter('event_topic').value, 10)
        self.create_subscription(ProcessedPath, self.get_parameter('active_path_topic').value, self._path_callback, latched_qos())
        self.create_subscription(MissionState, self.get_parameter('mission_state_topic').value, self._state_callback, latched_qos())
        self.create_subscription(Bool, self.get_parameter('localization_ready_topic').value, self._ready_callback, latched_qos())
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value, self._odom_callback, 10)
        self.create_subscription(Odometry, self.get_parameter('heading.base_odom_topic').value, self._base_odom_callback, 10)
        self.create_subscription(Imu, self.get_parameter('heading_topic').value, self._heading_callback, 10)
        self.create_timer(1.0 / float(self.get_parameter('control_rate').value), self._tick)

    def _path_callback(self, msg):
        self._path = msg
        self._path_points = list(msg.points)
        if bool(self.get_parameter('start.reset_current_s_on_new_path').value):
            self._current_s = 0.0
        self._finished = False
        self._goal_reached_since = None
        self._aligning = False
        self._align_started_at = None
        self._published_events.clear()

    def _state_callback(self, msg):
        self._state = msg
        if msg.state != 'RUNNING':
            self._aligning = False
            self._align_started_at = None

    def _ready_callback(self, msg):
        self._localization_ready = bool(msg.data)
        self._last_localization_time = self._now_sec()

    def _odom_callback(self, msg):
        self._odom_xy = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))
        self._last_odom_time = self._now_sec()

    def _base_odom_callback(self, msg):
        now = self._now_sec()
        angular_z = float(msg.twist.twist.angular.z)
        if self._odom_integrated_yaw is None:
            pose_yaw = quaternion_to_yaw(msg.pose.pose.orientation)
            seed_yaw = self._heading_yaw if self._heading_yaw is not None else pose_yaw
            self._odom_integrated_yaw = seed_yaw if math.isfinite(seed_yaw) else None
        elif self._last_base_odom_time is not None:
            dt = max(0.0, min(now - self._last_base_odom_time, 0.2))
            self._odom_integrated_yaw = normalize_angle(self._odom_integrated_yaw + angular_z * dt)
        self._base_odom_angular_speed = abs(angular_z)
        self._last_base_odom_time = now

    def _heading_callback(self, msg):
        yaw = heading_imu_to_enu_yaw(msg)
        if math.isfinite(yaw):
            self._heading_yaw = yaw
            if self._odom_integrated_yaw is None or self._base_odom_angular_speed < float(self.get_parameter('heading.odom_twist_threshold').value):
                self._odom_integrated_yaw = yaw
            self._last_heading_time = self._now_sec()

    def _tick(self):
        if not self._is_running():
            self._publish_zero_progress('not running')
            return
        if not self._valid_path():
            self._publish_event_once('ERROR_PATH_INVALID', 'path invalid')
            self._publish_zero_progress('path invalid')
            return
        if not self._localization_ready:
            self._publish_event_once('ERROR_LOCALIZATION_LOST', 'localization not ready')
            self._publish_zero_progress('localization not ready')
            return
        if self._is_timed_out(self._last_localization_time, 'safety.localization_timeout'):
            self._publish_event_once('ERROR_LOCALIZATION_LOST', 'localization timeout')
            self._publish_zero_progress('localization timeout')
            return
        if self._odom_xy is None or self._is_timed_out(self._last_odom_time, 'safety.odom_timeout'):
            self._publish_event_once('ERROR_ODOM_TIMEOUT', 'odom timeout')
            self._publish_zero_progress('odom timeout')
            return
        selected_heading = self._select_heading_yaw()
        if selected_heading is None:
            self._publish_event_once('ERROR_HEADING_TIMEOUT', 'heading timeout')
            self._publish_zero_progress('heading timeout')
            return

        vehicle = {'x': self._odom_xy[0], 'y': self._odom_xy[1], 'yaw': selected_heading}
        projection = project_pose_to_path_window(self._odom_xy, self._path_points, self._current_s, self._projection_params())
        if projection is None:
            self._publish_event_once('ERROR_PATH_INVALID', 'projection failed')
            self._publish_zero_progress('projection failed')
            return
        old_s = self._current_s
        self._current_s = update_current_s(
            old_s,
            projection['s'],
            float(self.get_parameter('progress.max_s_jump_per_cycle').value),
            bool(self.get_parameter('progress.allow_reverse_progress').value),
        )
        signed_cte, cte_abs = compute_cross_track_error(self._odom_xy, (projection['x'], projection['y']), projection['yaw'])
        if cte_abs > float(self.get_parameter('safety.cross_track_stop_error').value):
            self._publish_event_once('ERROR_CROSS_TRACK', 'cross track error too large')
            self._publish_debug(projection, projection)
            self._publish_progress(projection, projection, 0.0, 0.0, signed_cte, cte_abs, 0.0, 0)
            self._publish_zero_cmd()
            return

        total_s = self._path.total_length
        remaining = max(0.0, total_s - self._current_s)
        goal = interpolate_path_by_s(self._path_points, total_s)
        goal_distance = point_distance(vehicle, goal)
        if self._check_finished(remaining, goal_distance):
            self._publish_zero_cmd()
            self._publish_event_once('FINISHED', 'goal reached')
            self._finished = True
            self._publish_debug(goal, projection)
            self._publish_progress(goal, projection, 0.0, 0.0, signed_cte, cte_abs, 0.0, goal['index'])
            return

        lookahead = self._compute_lookahead(remaining)
        target_s = min(total_s, self._current_s + lookahead)
        target = interpolate_path_by_s(self._path_points, target_s)
        if target is None:
            self._publish_event_once('ERROR_PATH_INVALID', 'target interpolation failed')
            self._publish_zero_progress('target interpolation failed')
            return
        heading_error = normalize_angle(target['yaw'] - vehicle['yaw'])
        if self._should_align(heading_error):
            angular_z = self._compute_align_angular(heading_error)
            self._publish_cmd(0.0, angular_z)
            self._publish_debug(target, projection)
            self._publish_progress(target, projection, 0.0, angular_z, signed_cte, cte_abs, heading_error, target['index'])
            return
        self._aligning = False
        self._align_started_at = None

        linear_speed = self._compute_linear_speed(target, remaining, cte_abs)
        dx = target['x'] - vehicle['x']
        dy = target['y'] - vehicle['y']
        x_body = math.cos(vehicle['yaw']) * dx + math.sin(vehicle['yaw']) * dy
        if x_body < 0.0 and not bool(self.get_parameter('speed.reverse_enabled').value):
            self._publish_event_once('ERROR_TARGET_BEHIND', 'target behind vehicle')
            self._publish_debug(target, projection)
            self._publish_progress(target, projection, 0.0, 0.0, signed_cte, cte_abs, 0.0, target['index'])
            self._publish_zero_cmd()
            return
        linear_x, angular_z = compute_pure_pursuit_cmd(vehicle, target, lookahead, linear_speed)
        angular_z = self._filter_and_limit_angular(angular_z)
        heading_stop = math.radians(float(self.get_parameter('safety.heading_error_stop_deg').value))
        if abs(heading_error) > heading_stop:
            self._publish_event_once('ERROR_TARGET_BEHIND', 'heading error too large')
            linear_x = 0.0
            angular_z = 0.0
        self._publish_cmd(linear_x, angular_z)
        self._publish_debug(target, projection)
        self._publish_progress(target, projection, linear_x, angular_z, signed_cte, cte_abs, heading_error, target['index'])

    def _is_running(self):
        return self._state.state == 'RUNNING' and self._state.cmd_vel_enabled and not self._finished

    def _valid_path(self):
        return self._path is not None and len(self._path_points) >= 2 and self._path.total_length > 0.0

    def _projection_params(self):
        return {
            'search_backward_distance': self.get_parameter('progress.search_backward_distance').value,
            'search_forward_distance': self.get_parameter('progress.search_forward_distance').value,
        }

    def _select_heading_yaw(self):
        source = str(self.get_parameter('heading.source').value)
        gnss_ok = self._heading_yaw is not None and not self._is_timed_out(self._last_heading_time, 'safety.heading_timeout')
        odom_ok = self._odom_integrated_yaw is not None and not self._is_timed_out(self._last_base_odom_time, 'heading.odom_timeout')
        if source == 'gnss':
            return self._heading_yaw if gnss_ok else None
        if source == 'odom_twist_integrated':
            return self._odom_integrated_yaw if odom_ok else None
        if odom_ok and self._base_odom_angular_speed > float(self.get_parameter('heading.odom_twist_threshold').value):
            return self._odom_integrated_yaw
        if gnss_ok:
            return self._heading_yaw
        if odom_ok:
            return self._odom_integrated_yaw
        return None

    def _compute_lookahead(self, remaining):
        min_distance = float(self.get_parameter('lookahead.min_distance').value)
        max_distance = float(self.get_parameter('lookahead.max_distance').value)
        default_speed = float(self.get_parameter('speed.default_linear').value)
        lookahead = min_distance + default_speed * float(self.get_parameter('lookahead.gain').value)
        if self._has_corner_ahead(lookahead):
            lookahead *= float(self.get_parameter('lookahead.corner_scale').value)
        if remaining < float(self.get_parameter('goal.end_slowdown_distance').value):
            lookahead *= float(self.get_parameter('lookahead.end_scale').value)
        return max(min_distance, min(max_distance, lookahead))

    def _has_corner_ahead(self, lookahead):
        if not self._path_points:
            return False
        start_s = self._current_s
        end_s = self._current_s + max(float(lookahead), 0.0)
        return any(point.is_corner and start_s <= point.s <= end_s for point in self._path_points)

    def _compute_linear_speed(self, target, remaining, cte_abs):
        speed = float(self.get_parameter('speed.default_linear').value)
        if target.get('speed_limit', 0.0) > 0.0:
            speed = min(speed, target['speed_limit'])
        slow_error = float(self.get_parameter('safety.cross_track_slow_error').value)
        stop_error = float(self.get_parameter('safety.cross_track_stop_error').value)
        if cte_abs > slow_error:
            scale = max(0.0, (stop_error - cte_abs) / max(stop_error - slow_error, 1e-6))
            speed *= scale
        slowdown = float(self.get_parameter('goal.end_slowdown_distance').value)
        if remaining < slowdown:
            speed *= max(0.0, remaining / max(slowdown, 1e-6))
        min_speed = float(self.get_parameter('speed.min_linear').value)
        max_speed = float(self.get_parameter('speed.max_linear').value)
        if speed <= 0.0:
            return 0.0
        return max(min_speed, min(max_speed, speed))

    def _check_finished(self, remaining, goal_distance):
        if remaining > float(self.get_parameter('goal.s_tolerance').value):
            self._goal_reached_since = None
            return False
        if goal_distance > float(self.get_parameter('goal.xy_tolerance').value):
            self._goal_reached_since = None
            return False
        now = self._now_sec()
        if self._goal_reached_since is None:
            self._goal_reached_since = now
        return now - self._goal_reached_since >= float(self.get_parameter('goal.stable_time').value)

    def _filter_and_limit_angular(self, angular_z):
        alpha = float(self.get_parameter('limits.cmd_lowpass_alpha').value)
        angular_z = alpha * angular_z + (1.0 - alpha) * self._last_cmd_angular
        max_delta = float(self.get_parameter('limits.max_angular_accel').value) / max(float(self.get_parameter('control_rate').value), 1e-6)
        delta = max(-max_delta, min(max_delta, angular_z - self._last_cmd_angular))
        angular_z = self._last_cmd_angular + delta
        limit = float(self.get_parameter('limits.max_angular_z').value)
        angular_z = max(-limit, min(limit, angular_z))
        self._last_cmd_angular = angular_z
        return angular_z

    def _should_align(self, heading_error):
        if not bool(self.get_parameter('align.enabled').value):
            return False
        now = self._now_sec()
        enter = math.radians(float(self.get_parameter('align.enter_heading_error_deg').value))
        exit_angle = math.radians(float(self.get_parameter('align.exit_heading_error_deg').value))
        if self._aligning:
            if abs(heading_error) <= exit_angle:
                return False
            timeout = float(self.get_parameter('align.timeout').value)
            if timeout > 0.0 and self._align_started_at is not None and now - self._align_started_at > timeout:
                self._publish_event_once('ERROR_TARGET_BEHIND', 'align timeout')
                return False
            return True
        if abs(heading_error) <= enter:
            return False
        self._aligning = True
        self._align_started_at = now
        self.get_logger().info(f'enter ALIGNING heading_error={math.degrees(heading_error):.1f}deg')
        return True

    def _compute_align_angular(self, heading_error):
        limit = min(
            abs(float(self.get_parameter('align.angular_z').value)),
            abs(float(self.get_parameter('limits.max_angular_z').value)),
        )
        angular_z = math.copysign(limit, heading_error)
        self._last_cmd_angular = angular_z
        return angular_z

    def _publish_cmd(self, linear_x, angular_z):
        cmd = Twist()
        cmd.linear.x = linear_x
        cmd.angular.z = angular_z
        self._cmd_pub.publish(cmd)

    def _publish_zero_cmd(self):
        self._last_cmd_angular = 0.0
        self._cmd_pub.publish(Twist())

    def _publish_zero_progress(self, reason):
        self._publish_zero_cmd()
        progress = self._base_progress()
        progress.remaining_distance = self._remaining_distance()
        self._progress_pub.publish(progress)

    def _publish_progress(self, target, projection, linear_x, angular_z, signed_cte, cte_abs, heading_error, target_index):
        progress = self._base_progress()
        progress.current_s = self._current_s
        progress.total_s = self._path.total_length if self._path else 0.0
        progress.progress_percent = 0.0 if progress.total_s <= 0.0 else min(100.0, 100.0 * self._current_s / progress.total_s)
        progress.current_index = int(projection.get('index', 0))
        progress.target_index = int(target_index)
        progress.cross_track_error = cte_abs
        progress.signed_cross_track_error = signed_cte
        progress.cross_track_error_abs = cte_abs
        progress.heading_error_deg = math.degrees(heading_error)
        progress.target_distance = math.hypot(target['x'] - self._odom_xy[0], target['y'] - self._odom_xy[1])
        progress.remaining_distance = max(0.0, progress.total_s - self._current_s)
        progress.linear_speed_cmd = linear_x
        progress.angular_speed_cmd = angular_z
        self._progress_pub.publish(progress)

    def _base_progress(self):
        progress = MissionProgress()
        progress.header.stamp = self.get_clock().now().to_msg()
        progress.header.frame_id = self.get_parameter('map_frame').value
        progress.mission_id = self._state.mission_id
        progress.path_version = self._path.path_version if self._path else self._state.path_version
        progress.current_s = self._current_s
        progress.total_s = self._path.total_length if self._path else 0.0
        return progress

    def _publish_debug(self, target, projection):
        if not bool(self.get_parameter('debug.publish_debug').value):
            return
        self._target_pub.publish(self._pose_stamped(target))
        self._projection_pub.publish(self._pose_stamped(projection))

    def _pose_stamped(self, pose_dict):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.get_parameter('map_frame').value
        msg.pose.position.x = pose_dict['x']
        msg.pose.position.y = pose_dict['y']
        yaw = pose_dict.get('yaw', 0.0)
        msg.pose.orientation.z = math.sin(yaw * 0.5)
        msg.pose.orientation.w = math.cos(yaw * 0.5)
        return msg

    def _publish_event_once(self, event, reason):
        key = (self._path.path_version if self._path else self._state.path_version, event)
        if key in self._published_events:
            return
        self._published_events.add(key)
        msg = FollowerEvent()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.get_parameter('map_frame').value
        msg.mission_id = self._state.mission_id
        msg.path_version = self._path.path_version if self._path else self._state.path_version
        msg.event = event
        msg.reason = reason
        msg.current_s = self._current_s
        msg.total_s = self._path.total_length if self._path else 0.0
        self._event_pub.publish(msg)

    def _remaining_distance(self):
        if self._path is None:
            return 0.0
        return max(0.0, self._path.total_length - self._current_s)

    def _is_timed_out(self, stamp_sec, parameter_name):
        if stamp_sec is None:
            return True
        return self._now_sec() - stamp_sec > float(self.get_parameter(parameter_name).value)

    def _now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9


def main(args=None):
    rclpy.init(args=args)
    node = GpsPathFollower()
    try:
        rclpy.spin(node)
    finally:
        node._cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
