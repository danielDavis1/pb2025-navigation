#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64


def wrap_to_pi(angle_rad: float) -> float:
    while angle_rad > math.pi:
        angle_rad -= 2.0 * math.pi
    while angle_rad < -math.pi:
        angle_rad += 2.0 * math.pi
    return angle_rad


class GnssHeadingToImu(Node):
    def __init__(self) -> None:
        super().__init__("gnss_heading_to_imu")
        self.declare_parameter("heading_topic", "/gps/heading_deg")
        self.declare_parameter("imu_topic", "/gps/heading_imu")
        self.declare_parameter("frame_id", "base_footprint")
        self.declare_parameter("heading_sigma_deg", 2.0)
        self.declare_parameter("yaw_offset_deg", 0.0)

        heading_topic = self.get_parameter("heading_topic").value
        imu_topic = self.get_parameter("imu_topic").value
        self.frame_id = self.get_parameter("frame_id").value
        self.heading_variance = math.radians(float(self.get_parameter("heading_sigma_deg").value)) ** 2
        self.yaw_offset_rad = math.radians(float(self.get_parameter("yaw_offset_deg").value))

        self.pub = self.create_publisher(Imu, imu_topic, 10)
        self.sub = self.create_subscription(Float64, heading_topic, self._heading_cb, 10)

    def _heading_cb(self, msg: Float64) -> None:
        # On this UM982 setup, heading behaves as East=90, North=180, West=270, South=0.
        yaw = wrap_to_pi(math.radians(msg.data - 90.0) + self.yaw_offset_rad)
        out = Imu()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.frame_id
        out.orientation.z = math.sin(yaw * 0.5)
        out.orientation.w = math.cos(yaw * 0.5)

        out.orientation_covariance[0] = 999999.0
        out.orientation_covariance[4] = 999999.0
        out.orientation_covariance[8] = self.heading_variance
        out.angular_velocity_covariance[0] = -1.0
        out.linear_acceleration_covariance[0] = -1.0
        self.pub.publish(out)


def main() -> None:
    rclpy.init()
    node = GnssHeadingToImu()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
