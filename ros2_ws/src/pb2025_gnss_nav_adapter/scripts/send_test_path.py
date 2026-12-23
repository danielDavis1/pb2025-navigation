#!/usr/bin/env python3

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


def yaw_to_quat(yaw: float):
    from geometry_msgs.msg import Quaternion

    q = Quaternion()
    q.z = math.sin(0.5 * yaw)
    q.w = math.cos(0.5 * yaw)
    return q


class TestPathSender(Node):
    def __init__(self) -> None:
        super().__init__("send_test_path")
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.pub = self.create_publisher(Path, "/vizanti_waypoints_path", qos)

    def build_path(self) -> Path:
        path = Path()
        path.header.frame_id = "odom"
        pts = [
            (0.0, 0.0),
            (1.0, 0.0),
            (2.0, 0.4),
            (3.0, 0.8),
        ]
        stamp = self.get_clock().now().to_msg()
        path.header.stamp = stamp
        for i, (x, y) in enumerate(pts):
            ps = PoseStamped()
            ps.header.frame_id = "odom"
            ps.header.stamp = stamp
            ps.pose.position.x = x
            ps.pose.position.y = y
            if i + 1 < len(pts):
                nx, ny = pts[i + 1]
                yaw = math.atan2(ny - y, nx - x)
            else:
                yaw = 0.0
            ps.pose.orientation = yaw_to_quat(yaw)
            path.poses.append(ps)
        return path

    def run(self) -> None:
        path = self.build_path()
        for _ in range(5):
            path.header.stamp = self.get_clock().now().to_msg()
            for pose in path.poses:
                pose.header.stamp = path.header.stamp
            self.pub.publish(path)
            self.get_logger().info("Published test path to /vizanti_waypoints_path")
            rclpy.spin_once(self, timeout_sec=0.1)


def main() -> None:
    rclpy.init()
    node = TestPathSender()
    try:
        node.run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
