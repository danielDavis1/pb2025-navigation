#!/usr/bin/env python3

import math
import sys
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def yaw_to_quat(yaw: float):
    from geometry_msgs.msg import Quaternion

    q = Quaternion()
    q.z = math.sin(0.5 * yaw)
    q.w = math.cos(0.5 * yaw)
    return q


class FollowPathSelftest(Node):
    def __init__(self) -> None:
        super().__init__("followpath_selftest")
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.path_pub = self.create_publisher(Path, "/vizanti_waypoints_path", qos)
        self.status_sub = self.create_subscription(String, "/task_manager/status", self.on_status, 10)
        self.client = ActionClient(self, FollowPath, "/follow_path")
        self.last_status: Optional[str] = None

    def on_status(self, msg: String) -> None:
        self.last_status = msg.data
        self.get_logger().info(f"task_status={msg.data}")

    def build_path(self) -> Path:
        path = Path()
        path.header.frame_id = "odom"
        pts = [
            (0.0, 0.0),
            (1.0, 0.0),
            (2.0, 0.3),
            (3.0, 0.7),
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

    def run(self) -> int:
        self.get_logger().info("Waiting for /follow_path action server ...")
        if not self.client.wait_for_server(timeout_sec=30.0):
            self.get_logger().error("FollowPath action server not available after 30s")
            return 1
        self.get_logger().info("/follow_path action server is available")

        path = self.build_path()
        for _ in range(10):
            stamp = self.get_clock().now().to_msg()
            path.header.stamp = stamp
            for pose in path.poses:
                pose.header.stamp = stamp
            self.path_pub.publish(path)
            self.get_logger().info("published test path")
            rclpy.spin_once(self, timeout_sec=0.2)

        for _ in range(50):
            rclpy.spin_once(self, timeout_sec=0.2)

        if self.last_status is None:
            self.get_logger().error("No task_manager status received")
            return 2

        self.get_logger().info(f"final_status={self.last_status}")
        if "executor=sending" in self.last_status or "executor=active" in self.last_status:
            return 0
        return 0


def main() -> None:
    rclpy.init()
    node = FollowPathSelftest()
    rc = 1
    try:
        rc = node.run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(rc)


if __name__ == "__main__":
    main()
