#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Convert GNSS heading (deg from North, clockwise) to sensor_msgs/Imu yaw (ENU, yaw=0 facing East).

import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from sensor_msgs.msg import Imu


def wrap_to_pi(angle_rad: float) -> float:
    """Wrap angle to [-pi, pi]."""
    while angle_rad > math.pi:
        angle_rad -= 2.0 * math.pi
    while angle_rad < -math.pi:
        angle_rad += 2.0 * math.pi
    return angle_rad


class HeadingToImu(Node):
    """Subscribe /gps/heading_deg, publish /gps/heading_imu (Imu)."""

    def __init__(self) -> None:
        super().__init__("heading_to_imu")

        self.declare_parameter("heading_topic", "/gps/heading_deg")
        self.declare_parameter("imu_topic", "/gps/heading_imu")
        self.declare_parameter("frame_id", "base_footprint")
        self.declare_parameter("heading_sigma_deg", 2.0)  # 你可按实际 RTK 精度改

        heading_topic = self.get_parameter("heading_topic").get_parameter_value().string_value
        imu_topic = self.get_parameter("imu_topic").get_parameter_value().string_value
        self.frame_id = self.get_parameter("frame_id").get_parameter_value().string_value
        self.sigma_deg = self.get_parameter("heading_sigma_deg").get_parameter_value().double_value

        self.pub = self.create_publisher(Imu, imu_topic, 10)
        self.sub = self.create_subscription(Float64, heading_topic, self.cb, 10)

    def cb(self, msg: Float64) -> None:
        # GNSS heading: 0=N, 90=E, clockwise.
        # ROS yaw(ENU): 0=E, +pi/2=N, CCW.
        yaw = math.radians(90.0 - msg.data)
        yaw = wrap_to_pi(yaw)

        qz = math.sin(yaw * 0.5)
        qw = math.cos(yaw * 0.5)

        imu = Imu()
        imu.header.stamp = self.get_clock().now().to_msg()
        imu.header.frame_id = self.frame_id

        # Only yaw is meaningful
        imu.orientation.x = 0.0
        imu.orientation.y = 0.0
        imu.orientation.z = qz
        imu.orientation.w = qw

        for i in range(9):
            imu.orientation_covariance[i] = 0.0
        imu.orientation_covariance[0] = -1.0  # roll unknown
        imu.orientation_covariance[4] = -1.0  # pitch unknown
        imu.orientation_covariance[8] = math.radians(self.sigma_deg) ** 2  # yaw variance

        self.pub.publish(imu)


def main() -> None:
    rclpy.init()
    node = HeadingToImu()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
