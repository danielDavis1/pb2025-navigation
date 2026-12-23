#!/usr/bin/env python3
import json
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster


def quaternion_is_valid(q):
    values = (q.x, q.y, q.z, q.w)
    if not all(math.isfinite(value) for value in values):
        return False
    norm = math.sqrt(sum(value * value for value in values))
    return norm > 1e-9


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quaternion_from_yaw(yaw):
    q = Imu().orientation
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


def wrap_to_pi(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class MvpTfBridge(Node):
    def __init__(self):
        super().__init__('mvp_map_base_tf_bridge')
        self.declare_parameter('odom_topic', '/odometry/gps_map')
        self.declare_parameter('base_odom_topic', '/odom')
        self.declare_parameter('heading_topic', '/gps/heading_imu')
        self.declare_parameter('heading_output_topic', '/pb2025_gps/heading_map_imu')
        self.declare_parameter('heading_yaw_sign', 1.0)
        self.declare_parameter('heading_yaw_correction_deg', 0.0)
        self.declare_parameter('tf_mode', 'direct')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('max_odom_age', 0.8)
        self.declare_parameter('max_base_odom_age', 0.8)
        self.declare_parameter('base_odom_fallback_identity', True)
        self.declare_parameter('max_heading_age', 0.8)
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('position_filter_alpha', 1.0)
        self.declare_parameter('heading_filter_alpha', 1.0)
        self.declare_parameter('map_odom_filter_alpha', 1.0)
        self.declare_parameter('map_odom_filter_alpha_moving', 0.0)
        self.declare_parameter('map_odom_moving_linear_threshold', 0.05)
        self.declare_parameter('map_odom_moving_angular_threshold', 0.05)
        self.declare_parameter('adaptive_map_odom_alpha', False)
        self.declare_parameter('alpha_error_small', 0.03)
        self.declare_parameter('alpha_error_medium', 0.08)
        self.declare_parameter('alpha_error_large', 0.18)
        self.declare_parameter('alpha_error_huge', 0.35)
        self.declare_parameter('error_small_threshold', 0.15)
        self.declare_parameter('error_medium_threshold', 0.5)
        self.declare_parameter('error_large_threshold', 1.0)
        self.declare_parameter('publish_odom_base_tf', False)
        self.declare_parameter('map_odom_debug_topic', '/pb2025_gps/map_odom_debug')
        self.declare_parameter('max_heading_step_deg', 0.0)
        self.declare_parameter('max_heading_rate_deg_s', 0.0)
        self.declare_parameter('hold_last_on_outlier', False)

        self._last_odom = None
        self._last_base_odom = None
        self._last_heading = None
        self._last_odom_time = None
        self._last_base_odom_time = None
        self._last_heading_time = None
        self._raw_x = None
        self._raw_y = None
        self._filtered_x = None
        self._filtered_y = None
        self._filtered_yaw = None
        self._base_odom_x = None
        self._base_odom_y = None
        self._base_odom_yaw = None
        self._base_odom_linear_speed = 0.0
        self._base_odom_angular_speed = 0.0
        self._map_odom_x = None
        self._map_odom_y = None
        self._map_odom_yaw = None
        self._target_map_odom_x = None
        self._target_map_odom_y = None
        self._target_map_odom_yaw = None
        self._correction_error = 0.0
        self._last_alpha_used = 0.0
        self._last_is_moving = False
        self._last_adjusted_yaw = None
        self._last_adjusted_yaw_time = None
        self._last_raw_adjusted_yaw = None
        self._last_raw_adjusted_yaw_time = None
        self._warned_waiting = False
        self._broadcaster = TransformBroadcaster(self)
        self._heading_correction_rad = math.radians(
            float(self.get_parameter('heading_yaw_correction_deg').value)
        )
        self._heading_yaw_sign = float(self.get_parameter('heading_yaw_sign').value)

        self.create_subscription(Odometry, self.get_parameter('odom_topic').value, self._odom_callback, 10)
        self.create_subscription(Odometry, self.get_parameter('base_odom_topic').value, self._base_odom_callback, 10)
        self.create_subscription(Imu, self.get_parameter('heading_topic').value, self._heading_callback, 10)
        self._heading_pub = self.create_publisher(Imu, self.get_parameter('heading_output_topic').value, 10)
        self._debug_pub = self.create_publisher(String, self.get_parameter('map_odom_debug_topic').value, 10)
        self.create_timer(1.0 / float(self.get_parameter('publish_rate').value), self._tick)

    def _odom_callback(self, msg):
        position = msg.pose.pose.position
        if not math.isfinite(position.x) or not math.isfinite(position.y):
            return
        self._raw_x = float(position.x)
        self._raw_y = float(position.y)
        alpha = self._clamp_alpha(float(self.get_parameter('position_filter_alpha').value))
        if self._filtered_x is None or self._filtered_y is None:
            self._filtered_x = self._raw_x
            self._filtered_y = self._raw_y
        else:
            self._filtered_x += alpha * (self._raw_x - self._filtered_x)
            self._filtered_y += alpha * (self._raw_y - self._filtered_y)
        self._last_odom = msg
        self._last_odom_time = self._now_sec()
        self._update_map_odom()

    def _base_odom_callback(self, msg):
        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
        if not math.isfinite(position.x) or not math.isfinite(position.y) or not quaternion_is_valid(orientation):
            return
        now = self._now_sec()
        yaw = yaw_from_quaternion(orientation)
        if self._last_base_odom_time is not None and self._base_odom_x is not None and self._base_odom_y is not None:
            dt = max(now - self._last_base_odom_time, 1e-6)
            self._base_odom_linear_speed = math.hypot(
                float(position.x) - self._base_odom_x,
                float(position.y) - self._base_odom_y,
            ) / dt
            self._base_odom_angular_speed = abs(wrap_to_pi(yaw - self._base_odom_yaw)) / dt
        self._base_odom_x = float(position.x)
        self._base_odom_y = float(position.y)
        self._base_odom_yaw = yaw
        self._last_base_odom = msg
        self._last_base_odom_time = now

    def _heading_callback(self, msg):
        if not quaternion_is_valid(msg.orientation):
            return
        adjusted = Imu()
        adjusted.header = msg.header
        adjusted.header.frame_id = str(self.get_parameter('base_frame').value)
        raw_yaw = yaw_from_quaternion(msg.orientation)
        adjusted_yaw = wrap_to_pi(self._heading_yaw_sign * raw_yaw + self._heading_correction_rad)
        now = self._now_sec()
        is_outlier = self._is_heading_outlier(adjusted_yaw, now)
        self._last_raw_adjusted_yaw = adjusted_yaw
        self._last_raw_adjusted_yaw_time = now
        if is_outlier:
            if bool(self.get_parameter('hold_last_on_outlier').value) and self._filtered_yaw is not None:
                self.get_logger().warn('heading outlier rejected; holding last heading', throttle_duration_sec=1.0)
                adjusted_yaw = self._filtered_yaw
            else:
                self.get_logger().warn('heading outlier rejected; no previous heading to hold', throttle_duration_sec=1.0)
                return
        alpha = self._clamp_alpha(float(self.get_parameter('heading_filter_alpha').value))
        if self._filtered_yaw is None:
            self._filtered_yaw = adjusted_yaw
        else:
            self._filtered_yaw = wrap_to_pi(
                self._filtered_yaw + alpha * wrap_to_pi(adjusted_yaw - self._filtered_yaw)
            )
        self._last_adjusted_yaw = adjusted_yaw
        self._last_adjusted_yaw_time = now
        adjusted.orientation = quaternion_from_yaw(
            self._filtered_yaw
        )
        adjusted.orientation_covariance = msg.orientation_covariance
        adjusted.angular_velocity = msg.angular_velocity
        adjusted.angular_velocity_covariance = msg.angular_velocity_covariance
        adjusted.linear_acceleration = msg.linear_acceleration
        adjusted.linear_acceleration_covariance = msg.linear_acceleration_covariance
        self._last_heading = adjusted
        self._last_heading_time = self._now_sec()
        self._heading_pub.publish(adjusted)
        self._update_map_odom()

    def _tick(self):
        if self._last_odom is None or self._last_heading is None:
            self._warn_once('waiting for odom and heading before publishing TF')
            return
        if self._is_timed_out(self._last_odom_time, 'max_odom_age'):
            self._warn_once('odom timed out; not publishing TF')
            return
        if self._is_timed_out(self._last_heading_time, 'max_heading_age'):
            self._warn_once('heading timed out; not publishing TF')
            return

        tf_mode = str(self.get_parameter('tf_mode').value)
        if tf_mode == 'map_odom':
            self._step_map_odom_filter()
            self._publish_map_odom_tf()
            self._publish_debug()
        else:
            self._publish_direct_tf()

    def _publish_direct_tf(self):
        orientation = self._last_heading.orientation
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = str(self.get_parameter('map_frame').value)
        transform.child_frame_id = str(self.get_parameter('base_frame').value)
        transform.transform.translation.x = float(self._filtered_x)
        transform.transform.translation.y = float(self._filtered_y)
        transform.transform.translation.z = 0.0
        transform.transform.rotation = orientation
        self._broadcaster.sendTransform(transform)
        self._warned_waiting = False

    def _publish_map_odom_tf(self):
        if self._map_odom_x is None or self._map_odom_yaw is None:
            self._warn_once('waiting for base odom before publishing map->odom TF')
            return
        using_fallback = self._last_base_odom is None and bool(self.get_parameter('base_odom_fallback_identity').value)
        if self._last_base_odom is None and not using_fallback:
            self._warn_once('waiting for base odom before publishing map->odom TF')
            return
        if not using_fallback and self._is_timed_out(self._last_base_odom_time, 'max_base_odom_age'):
            self._warn_once('base odom timed out; not publishing TF')
            return

        stamp = self.get_clock().now().to_msg()
        map_to_odom = TransformStamped()
        map_to_odom.header.stamp = stamp
        map_to_odom.header.frame_id = str(self.get_parameter('map_frame').value)
        map_to_odom.child_frame_id = str(self.get_parameter('odom_frame').value)
        map_to_odom.transform.translation.x = float(self._map_odom_x)
        map_to_odom.transform.translation.y = float(self._map_odom_y)
        map_to_odom.transform.translation.z = 0.0
        map_to_odom.transform.rotation = quaternion_from_yaw(self._map_odom_yaw)

        self._broadcaster.sendTransform(map_to_odom)
        if bool(self.get_parameter('publish_odom_base_tf').value):
            odom_to_base = TransformStamped()
            odom_to_base.header.stamp = stamp
            odom_to_base.header.frame_id = str(self.get_parameter('odom_frame').value)
            odom_to_base.child_frame_id = str(self.get_parameter('base_frame').value)
            odom_to_base.transform.translation.x = 0.0 if using_fallback else float(self._base_odom_x)
            odom_to_base.transform.translation.y = 0.0 if using_fallback else float(self._base_odom_y)
            odom_to_base.transform.translation.z = 0.0
            odom_to_base.transform.rotation = quaternion_from_yaw(0.0 if using_fallback else self._base_odom_yaw)
            self._broadcaster.sendTransform(odom_to_base)
        self._warned_waiting = False

    def _update_map_odom(self):
        if (
            self._filtered_x is None
            or self._filtered_y is None
            or self._filtered_yaw is None
        ):
            return
        if self._base_odom_x is None or self._base_odom_y is None or self._base_odom_yaw is None:
            if not bool(self.get_parameter('base_odom_fallback_identity').value):
                return
            base_odom_x = 0.0
            base_odom_y = 0.0
            base_odom_yaw = 0.0
        else:
            base_odom_x = self._base_odom_x
            base_odom_y = self._base_odom_y
            base_odom_yaw = self._base_odom_yaw
        desired_yaw = wrap_to_pi(self._filtered_yaw - base_odom_yaw)
        cos_yaw = math.cos(desired_yaw)
        sin_yaw = math.sin(desired_yaw)
        rotated_odom_x = cos_yaw * base_odom_x - sin_yaw * base_odom_y
        rotated_odom_y = sin_yaw * base_odom_x + cos_yaw * base_odom_y
        desired_x = self._filtered_x - rotated_odom_x
        desired_y = self._filtered_y - rotated_odom_y

        self._target_map_odom_x = desired_x
        self._target_map_odom_y = desired_y
        self._target_map_odom_yaw = desired_yaw
        if self._map_odom_x is None or self._map_odom_y is None or self._map_odom_yaw is None:
            self._map_odom_x = desired_x
            self._map_odom_y = desired_y
            self._map_odom_yaw = desired_yaw

    def _step_map_odom_filter(self):
        if (
            self._target_map_odom_x is None
            or self._target_map_odom_y is None
            or self._target_map_odom_yaw is None
            or self._map_odom_x is None
            or self._map_odom_y is None
            or self._map_odom_yaw is None
        ):
            return
        self._correction_error = self._map_base_error()
        alpha = self._map_odom_alpha(self._correction_error)
        self._last_alpha_used = alpha
        self._map_odom_x += alpha * (self._target_map_odom_x - self._map_odom_x)
        self._map_odom_y += alpha * (self._target_map_odom_y - self._map_odom_y)
        self._map_odom_yaw = wrap_to_pi(
            self._map_odom_yaw + alpha * wrap_to_pi(self._target_map_odom_yaw - self._map_odom_yaw)
        )

    def _map_odom_alpha(self, correction_error):
        alpha = self._clamp_alpha(float(self.get_parameter('map_odom_filter_alpha').value))
        moving_alpha = self._clamp_alpha(float(self.get_parameter('map_odom_filter_alpha_moving').value))
        linear_threshold = float(self.get_parameter('map_odom_moving_linear_threshold').value)
        angular_threshold = float(self.get_parameter('map_odom_moving_angular_threshold').value)
        self._last_is_moving = (
            self._base_odom_linear_speed > linear_threshold
            or self._base_odom_angular_speed > angular_threshold
        )
        base_alpha = moving_alpha if self._last_is_moving else alpha
        if not bool(self.get_parameter('adaptive_map_odom_alpha').value):
            return base_alpha
        if correction_error > float(self.get_parameter('error_large_threshold').value):
            adaptive = float(self.get_parameter('alpha_error_huge').value)
        elif correction_error > float(self.get_parameter('error_medium_threshold').value):
            adaptive = float(self.get_parameter('alpha_error_large').value)
        elif correction_error > float(self.get_parameter('error_small_threshold').value):
            adaptive = float(self.get_parameter('alpha_error_medium').value)
        else:
            adaptive = float(self.get_parameter('alpha_error_small').value)
        return self._clamp_alpha(max(base_alpha, adaptive))

    def _map_base_error(self):
        if self._raw_x is None or self._raw_y is None:
            return 0.0
        map_base = self._current_map_base_xy()
        if map_base is None:
            return 0.0
        return math.hypot(self._raw_x - map_base[0], self._raw_y - map_base[1])

    def _current_map_base_xy(self):
        if self._map_odom_x is None or self._map_odom_y is None or self._map_odom_yaw is None:
            return None
        if self._base_odom_x is None or self._base_odom_y is None:
            if not bool(self.get_parameter('base_odom_fallback_identity').value):
                return None
            base_odom_x = 0.0
            base_odom_y = 0.0
        else:
            base_odom_x = self._base_odom_x
            base_odom_y = self._base_odom_y
        cos_yaw = math.cos(self._map_odom_yaw)
        sin_yaw = math.sin(self._map_odom_yaw)
        map_base_x = self._map_odom_x + cos_yaw * base_odom_x - sin_yaw * base_odom_y
        map_base_y = self._map_odom_y + sin_yaw * base_odom_x + cos_yaw * base_odom_y
        return map_base_x, map_base_y

    def _publish_debug(self):
        if self._raw_x is None or self._raw_y is None:
            return
        map_base = self._current_map_base_xy()
        msg = String()
        msg.data = json.dumps({
            'moving': bool(self._last_is_moving),
            'alpha_used': float(self._last_alpha_used),
            'correction_error': float(self._correction_error),
            'raw_x': float(self._raw_x),
            'raw_y': float(self._raw_y),
            'filtered_x': float(map_base[0]) if map_base is not None else None,
            'filtered_y': float(map_base[1]) if map_base is not None else None,
        }, separators=(',', ':'))
        self._debug_pub.publish(msg)

    def _is_timed_out(self, stamp_sec, parameter_name):
        if stamp_sec is None:
            return True
        return self._now_sec() - stamp_sec > float(self.get_parameter(parameter_name).value)

    def _now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _clamp_alpha(self, value):
        return min(1.0, max(0.0, value))

    def _is_heading_outlier(self, yaw, now):
        if self._last_raw_adjusted_yaw is None or self._last_raw_adjusted_yaw_time is None:
            return False
        step_deg = abs(math.degrees(wrap_to_pi(yaw - self._last_raw_adjusted_yaw)))
        max_step = float(self.get_parameter('max_heading_step_deg').value)
        if max_step > 0.0 and step_deg > max_step:
            return True
        dt = max(now - self._last_raw_adjusted_yaw_time, 1e-6)
        rate_deg_s = step_deg / dt
        max_rate = float(self.get_parameter('max_heading_rate_deg_s').value)
        return max_rate > 0.0 and rate_deg_s > max_rate

    def _warn_once(self, message):
        if not self._warned_waiting:
            self.get_logger().warning(message)
            self._warned_waiting = True


def main(args=None):
    rclpy.init(args=args)
    node = MvpTfBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
