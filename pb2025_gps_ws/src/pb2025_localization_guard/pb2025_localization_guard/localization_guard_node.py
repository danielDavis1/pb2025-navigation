#!/usr/bin/env python3
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String


def latched_qos():
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def quaternion_to_yaw(q):
    norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if not math.isfinite(norm) or norm <= 1e-9:
        return float('nan')
    x = q.x / norm
    y = q.y / norm
    z = q.z / norm
    w = q.w / norm
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class LocalizationGuard(Node):
    def __init__(self):
        super().__init__('localization_guard_gps_only')
        self.declare_parameter('odom_topic', '/odometry/gps_map')
        self.declare_parameter('heading_topic', '/gps/heading_imu')
        self.declare_parameter('ready_topic', '/pb2025_gps/localization_ready')
        self.declare_parameter('status_topic', '/pb2025_gps/localization_status')
        self.declare_parameter('max_odom_age', 0.8)
        self.declare_parameter('max_heading_age', 0.8)
        self.declare_parameter('publish_rate', 5.0)
        self._odom_seen = False
        self._heading_seen = False
        self._odom_valid = False
        self._heading_valid = False
        self._last_odom_time = None
        self._last_heading_time = None
        self._ready_pub = self.create_publisher(Bool, self.get_parameter('ready_topic').value, latched_qos())
        self._status_pub = self.create_publisher(String, self.get_parameter('status_topic').value, 10)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value, self._odom_callback, 10)
        self.create_subscription(Imu, self.get_parameter('heading_topic').value, self._heading_callback, 10)
        self.create_timer(1.0 / float(self.get_parameter('publish_rate').value), self._tick)

    def _odom_callback(self, msg):
        self._odom_seen = True
        self._last_odom_time = self._now_sec()
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        self._odom_valid = math.isfinite(x) and math.isfinite(y)

    def _heading_callback(self, msg):
        self._heading_seen = True
        self._last_heading_time = self._now_sec()
        q = msg.orientation
        finite_quaternion = all(math.isfinite(value) for value in (q.x, q.y, q.z, q.w))
        self._heading_valid = finite_quaternion and math.isfinite(quaternion_to_yaw(q))

    def _tick(self):
        ready, status_text = self._evaluate()
        msg = Bool()
        msg.data = ready
        status = String()
        status.data = status_text
        self._ready_pub.publish(msg)
        self._status_pub.publish(status)

    def _evaluate(self):
        if not self._odom_seen:
            return False, 'WAIT_ODOM'
        if not self._heading_seen:
            return False, 'WAIT_HEADING'
        if self._is_timed_out(self._last_odom_time, 'max_odom_age'):
            return False, 'ODOM_TIMEOUT'
        if self._is_timed_out(self._last_heading_time, 'max_heading_age'):
            return False, 'HEADING_TIMEOUT'
        if not self._odom_valid:
            return False, 'INVALID_ODOM'
        if not self._heading_valid:
            return False, 'INVALID_HEADING'
        return True, 'READY'

    def _is_timed_out(self, stamp_sec, parameter_name):
        if stamp_sec is None:
            return True
        return self._now_sec() - stamp_sec > float(self.get_parameter(parameter_name).value)

    def _now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationGuard()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
