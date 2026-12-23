#!/usr/bin/env python3

import argparse
import math
import sys
from typing import Any, Dict

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geographic_msgs.msg import GeoPose
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.task import Future
from robot_localization.srv import SetDatum, SetPose


def yaw_deg_to_quat(yaw_deg: float):
    yaw = math.radians(yaw_deg)
    half = 0.5 * yaw
    return math.sin(half), math.cos(half)


def load_yaml(path: str) -> Dict[str, Any]:
    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    if "datum" not in data:
        raise ValueError("datum.yaml must contain top-level 'datum'")
    return data["datum"]


def has_latlon(datum: Dict[str, Any]) -> bool:
    return "latitude" in datum and "longitude" in datum


def has_map_xy(datum: Dict[str, Any]) -> bool:
    return "map_x" in datum and "map_y" in datum


def compute_projected_xy(datum: Dict[str, Any]) -> tuple[float, float]:
    if has_map_xy(datum):
        return float(datum["map_x"]), float(datum["map_y"])
    return 0.0, 0.0


class DatumSetter(Node):
    def __init__(self, datum_file: str) -> None:
        super().__init__("set_map_gnss_datum")
        self.datum = load_yaml(datum_file)
        self.map_x, self.map_y = compute_projected_xy(self.datum)
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
        self.datum_client = self.create_client(SetDatum, "/datum")
        self.pose_client = self.create_client(SetPose, "/ekf_global/set_pose")

    def wait_for_services(self) -> bool:
        ok = True
        if not self.datum_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("/datum service not available")
            ok = False
        if not self.pose_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("/ekf_global/set_pose service not available")
            ok = False
        return ok

    def publish_initialpose(self) -> None:
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x = self.map_x
        msg.pose.pose.position.y = self.map_y
        msg.pose.pose.position.z = 0.0
        qz, qw = yaw_deg_to_quat(float(self.datum["map_yaw_deg"]))
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = math.radians(10.0) ** 2
        self.initialpose_pub.publish(msg)

    def build_pose_request(self) -> SetPose.Request:
        req = SetPose.Request()
        req.pose.header.stamp = self.get_clock().now().to_msg()
        req.pose.header.frame_id = "map"
        req.pose.pose.pose.position.x = self.map_x
        req.pose.pose.pose.position.y = self.map_y
        req.pose.pose.pose.position.z = 0.0
        qz, qw = yaw_deg_to_quat(float(self.datum["map_yaw_deg"]))
        req.pose.pose.pose.orientation.z = qz
        req.pose.pose.pose.orientation.w = qw
        req.pose.pose.covariance[0] = 0.25
        req.pose.pose.covariance[7] = 0.25
        req.pose.pose.covariance[35] = math.radians(10.0) ** 2
        return req

    def build_datum_request(self) -> SetDatum.Request:
        req = SetDatum.Request()
        req.geo_pose = GeoPose()
        req.geo_pose.position.latitude = float(self.datum["latitude"])
        req.geo_pose.position.longitude = float(self.datum["longitude"])
        req.geo_pose.position.altitude = float(self.datum.get("altitude", 0.0))
        qz, qw = yaw_deg_to_quat(float(self.datum["yaw_deg"]))
        req.geo_pose.orientation.z = qz
        req.geo_pose.orientation.w = qw
        return req

    def spin_until(self, future: Future, label: str) -> bool:
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done():
            self.get_logger().error("%s request timed out", label)
            return False
        exc = future.exception()
        if exc is not None:
            self.get_logger().error("%s request failed: %s", label, exc)
            return False
        return True

    def run(self) -> int:
        if not self.wait_for_services():
            return 1

        self.publish_initialpose()
        pose_req = self.build_pose_request()
        datum_req = self.build_datum_request()

        if not self.spin_until(self.pose_client.call_async(pose_req), "ekf_global/set_pose"):
            return 1
        if not self.spin_until(self.datum_client.call_async(datum_req), "datum"):
            return 1

        self.get_logger().info(
            "Map/GNSS datum applied successfully. "
            f"map=({self.map_x:.3f}, {self.map_y:.3f}) "
            f"crs={self.datum.get('map_crs', 'EPSG:32651')}"
        )
        return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Apply map pose and GNSS datum for pb2025 GNSS adapter.")
    default_file = (
        get_package_share_directory("pb2025_gnss_nav_adapter") +
        "/config/datum.yaml"
    )
    parser.add_argument("--datum-file", default=default_file, help="Path to datum yaml file")
    args = parser.parse_args()

    rclpy.init(args=None)
    node = DatumSetter(args.datum_file)
    try:
        return node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
