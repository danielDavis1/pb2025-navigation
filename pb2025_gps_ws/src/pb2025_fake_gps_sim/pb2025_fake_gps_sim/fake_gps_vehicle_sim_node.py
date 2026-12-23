#!/usr/bin/env python3
import math
import random

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64


def latched_qos():
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def quaternion_from_yaw(yaw):
    q = Imu().orientation
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class FakeGpsVehicleSim(Node):
    def __init__(self):
        super().__init__('fake_gps_vehicle_sim')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('odom_topic', '/odometry/gps_map')
        self.declare_parameter('heading_topic', '/gps/heading_imu')
        self.declare_parameter('heading_deg_topic', '/gps/heading_deg')
        self.declare_parameter('ready_topic', '/pb2025_gps/localization_ready')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('child_frame_id', 'base_footprint')
        self.declare_parameter('start_x', 0.0)
        self.declare_parameter('start_y', 0.0)
        self.declare_parameter('start_yaw_deg', 0.0)
        self.declare_parameter('update_rate', 50.0)
        self.declare_parameter('publish_heading_deg', True)
        self.declare_parameter('publish_noise', False)
        self.declare_parameter('position_noise_std', 0.0)
        self.declare_parameter('heading_noise_std_deg', 0.0)
        self._x = float(self.get_parameter('start_x').value)
        self._y = float(self.get_parameter('start_y').value)
        self._yaw = math.radians(float(self.get_parameter('start_yaw_deg').value))
        self._cmd = Twist()
        self._last = self.get_clock().now()
        self._odom_pub = self.create_publisher(Odometry, self.get_parameter('odom_topic').value, 10)
        self._heading_pub = self.create_publisher(Imu, self.get_parameter('heading_topic').value, 10)
        self._heading_deg_pub = self.create_publisher(Float64, self.get_parameter('heading_deg_topic').value, 10)
        self._ready_pub = self.create_publisher(Bool, self.get_parameter('ready_topic').value, latched_qos())
        self.create_subscription(Twist, self.get_parameter('cmd_vel_topic').value, self._cmd_callback, 10)
        self.create_timer(1.0 / float(self.get_parameter('update_rate').value), self._tick)

    def _cmd_callback(self, msg):
        self._cmd = msg

    def _tick(self):
        now = self.get_clock().now()
        dt = max(0.0, (now - self._last).nanoseconds * 1e-9)
        self._last = now
        self._x += self._cmd.linear.x * math.cos(self._yaw) * dt
        self._y += self._cmd.linear.x * math.sin(self._yaw) * dt
        self._yaw = normalize_angle(self._yaw + self._cmd.angular.z * dt)

        publish_x = self._x
        publish_y = self._y
        publish_yaw = self._yaw
        if bool(self.get_parameter('publish_noise').value):
            position_noise = float(self.get_parameter('position_noise_std').value)
            heading_noise = math.radians(float(self.get_parameter('heading_noise_std_deg').value))
            publish_x += random.gauss(0.0, position_noise)
            publish_y += random.gauss(0.0, position_noise)
            publish_yaw = normalize_angle(publish_yaw + random.gauss(0.0, heading_noise))

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = self.get_parameter('frame_id').value
        odom.child_frame_id = self.get_parameter('child_frame_id').value
        odom.pose.pose.position.x = publish_x
        odom.pose.pose.position.y = publish_y
        odom.pose.pose.orientation = quaternion_from_yaw(publish_yaw)
        odom.twist.twist.linear.x = self._cmd.linear.x
        odom.twist.twist.angular.z = self._cmd.angular.z
        self._odom_pub.publish(odom)

        imu = Imu()
        imu.header = odom.header
        imu.orientation = odom.pose.pose.orientation
        self._heading_pub.publish(imu)
        if bool(self.get_parameter('publish_heading_deg').value):
            deg = Float64()
            deg.data = math.degrees(publish_yaw)
            self._heading_deg_pub.publish(deg)
        ready = Bool()
        ready.data = True
        self._ready_pub.publish(ready)


def main(args=None):
    rclpy.init(args=args)
    node = FakeGpsVehicleSim()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
