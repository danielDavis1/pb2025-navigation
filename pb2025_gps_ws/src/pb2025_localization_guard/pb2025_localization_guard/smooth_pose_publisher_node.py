#!/usr/bin/env python3
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap_to_pi(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def set_yaw(q, yaw):
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)


class SmoothPosePublisher(Node):
    def __init__(self):
        super().__init__('smooth_pose_publisher')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('output_topic', '/pb2025_gps/odom_map_smooth')
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('tf_timeout', 0.2)
        self.declare_parameter('max_pose_jump', 0.5)
        self.declare_parameter('position_filter_alpha', 0.35)
        self.declare_parameter('yaw_filter_alpha', 0.35)
        self.declare_parameter('max_yaw_step_deg', 12.0)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._pub = self.create_publisher(Odometry, self.get_parameter('output_topic').value, 10)

        self._last_msg = None
        self._filtered_x = None
        self._filtered_y = None
        self._filtered_yaw = None
        self.create_timer(1.0 / float(self.get_parameter('publish_rate').value), self._tick)

    def _tick(self):
        map_frame = str(self.get_parameter('map_frame').value)
        base_frame = str(self.get_parameter('base_frame').value)
        try:
            transform = self._tf_buffer.lookup_transform(
                map_frame,
                base_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=float(self.get_parameter('tf_timeout').value)),
            )
        except TransformException as exc:
            self.get_logger().warn(f'TF lookup {map_frame}->{base_frame} failed; holding last pose: {exc}', throttle_duration_sec=1.0)
            self._publish_last()
            return

        translation = transform.transform.translation
        rotation = transform.transform.rotation
        x = float(translation.x)
        y = float(translation.y)
        yaw = yaw_from_quaternion(rotation)
        if not math.isfinite(x) or not math.isfinite(y) or not math.isfinite(yaw):
            self.get_logger().warn('TF pose contains non-finite value; holding last pose', throttle_duration_sec=1.0)
            self._publish_last()
            return

        if self._filtered_x is None:
            self._filtered_x = x
            self._filtered_y = y
            self._filtered_yaw = yaw
            self._publish_current(map_frame, base_frame)
            return

        jump = math.hypot(x - self._filtered_x, y - self._filtered_y)
        max_jump = float(self.get_parameter('max_pose_jump').value)
        if jump > max_jump:
            self.get_logger().warn(
                f'pose jump {jump:.3f}m exceeds max_pose_jump={max_jump:.3f}; holding last pose',
                throttle_duration_sec=1.0,
            )
            self._publish_last()
            return

        yaw_step = abs(math.degrees(wrap_to_pi(yaw - self._filtered_yaw)))
        max_yaw_step = float(self.get_parameter('max_yaw_step_deg').value)
        if yaw_step > max_yaw_step:
            self.get_logger().warn(
                f'yaw jump {yaw_step:.1f}deg exceeds max_yaw_step_deg={max_yaw_step:.1f}; holding last pose',
                throttle_duration_sec=1.0,
            )
            self._publish_last()
            return

        position_alpha = self._clamp_alpha(float(self.get_parameter('position_filter_alpha').value))
        yaw_alpha = self._clamp_alpha(float(self.get_parameter('yaw_filter_alpha').value))
        self._filtered_x += position_alpha * (x - self._filtered_x)
        self._filtered_y += position_alpha * (y - self._filtered_y)
        self._filtered_yaw = wrap_to_pi(self._filtered_yaw + yaw_alpha * wrap_to_pi(yaw - self._filtered_yaw))
        self._publish_current(map_frame, base_frame)

    def _publish_current(self, map_frame, base_frame):
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = map_frame
        msg.child_frame_id = base_frame
        msg.pose.pose.position.x = float(self._filtered_x)
        msg.pose.pose.position.y = float(self._filtered_y)
        msg.pose.pose.position.z = 0.0
        set_yaw(msg.pose.pose.orientation, self._filtered_yaw)
        self._last_msg = msg
        self._pub.publish(msg)

    def _publish_last(self):
        if self._last_msg is None:
            return
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._last_msg.header.frame_id
        msg.child_frame_id = self._last_msg.child_frame_id
        msg.pose = self._last_msg.pose
        msg.twist = self._last_msg.twist
        self._last_msg = msg
        self._pub.publish(msg)

    def _clamp_alpha(self, value):
        return min(1.0, max(0.0, value))


def main(args=None):
    rclpy.init(args=args)
    node = SmoothPosePublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
