#!/usr/bin/env python3

import csv
import json
import math
import os
from typing import List, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from pyproj import CRS, Transformer
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


def yaw_to_quaternion(yaw: float):
    half = yaw * 0.5
    return {
        "x": 0.0,
        "y": 0.0,
        "z": math.sin(half),
        "w": math.cos(half),
    }


class GpsPathPublisher(Node):
    def __init__(self):
        super().__init__("gps_path_publisher")

        self.declare_parameter("map_frame", "map")
        self.declare_parameter("preview_topic", "/gps_path_preview")
        self.declare_parameter("execution_topic", "/vizanti_waypoints_path")
        self.declare_parameter("publish_to_execution_topic", False)
        self.declare_parameter("alignment_json", "/home/tom/Downloads/colcon_ws/gps_to_map.json")
        self.declare_parameter("default_input_csv", "/home/tom/Downloads/colcon_ws/gps_path_points.csv")
        self.declare_parameter("interpolate_step_m", 0.5)

        self.map_frame = self.get_parameter("map_frame").value
        self.publish_to_execution_topic = bool(self.get_parameter("publish_to_execution_topic").value)
        self.alignment_json = self.get_parameter("alignment_json").value
        self.default_input_csv = self.get_parameter("default_input_csv").value
        self.interpolate_step_m = float(self.get_parameter("interpolate_step_m").value)

        preview_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        execution_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.preview_pub = self.create_publisher(Path, self.get_parameter("preview_topic").value, preview_qos)
        self.execution_pub = self.create_publisher(Path, self.get_parameter("execution_topic").value, execution_qos)

        self.create_timer(2.0, self.publish_if_ready)
        self._published_once = False
        self._warned_missing_inputs = False

    def load_alignment(self):
        with open(self.alignment_json, "r", encoding="utf-8") as handle:
            data = json.load(handle)
        a = data["A"]
        t = data["t"]
        epsg = int(data["utm_epsg"])
        return a, t, epsg

    def load_points(self) -> List[Tuple[float, float]]:
        points: List[Tuple[float, float]] = []
        with open(self.default_input_csv, "r", encoding="utf-8") as handle:
            reader = csv.DictReader(handle)
            for row in reader:
                points.append((float(row["lat"]), float(row["lon"])))
        return points

    def latlon_to_map_points(self, points: List[Tuple[float, float]]):
        a, t, epsg = self.load_alignment()
        transformer = Transformer.from_crs(CRS.from_epsg(4326), CRS.from_epsg(epsg), always_xy=True)

        first_e = None
        first_n = None
        map_points = []
        for lat, lon in points:
            e, n = transformer.transform(lon, lat)
            if first_e is None:
                first_e, first_n = e, n
            en_local = [e - first_e, n - first_n]
            x = a[0][0] * en_local[0] + a[0][1] * en_local[1] + t[0]
            y = a[1][0] * en_local[0] + a[1][1] * en_local[1] + t[1]
            map_points.append((x, y))
        return map_points

    def densify(self, points: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
        if len(points) < 2:
            return points
        dense = [points[0]]
        for p0, p1 in zip(points[:-1], points[1:]):
            dx = p1[0] - p0[0]
            dy = p1[1] - p0[1]
            dist = math.hypot(dx, dy)
            steps = max(1, int(dist / max(0.05, self.interpolate_step_m)))
            for i in range(1, steps + 1):
                ratio = i / steps
                dense.append((p0[0] + dx * ratio, p0[1] + dy * ratio))
        return dense

    def build_path(self, points: List[Tuple[float, float]]) -> Path:
        msg = Path()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()

        for idx, (x, y) in enumerate(points):
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            if idx < len(points) - 1:
                nx, ny = points[idx + 1]
                yaw = math.atan2(ny - y, nx - x)
            elif idx > 0:
                px, py = points[idx - 1]
                yaw = math.atan2(y - py, x - px)
            else:
                yaw = 0.0
            quat = yaw_to_quaternion(yaw)
            pose.pose.orientation.x = quat["x"]
            pose.pose.orientation.y = quat["y"]
            pose.pose.orientation.z = quat["z"]
            pose.pose.orientation.w = quat["w"]
            msg.poses.append(pose)
        return msg

    def publish_if_ready(self):
        if self._published_once:
            return
        if not os.path.exists(self.alignment_json) or not os.path.exists(self.default_input_csv):
            if not self._warned_missing_inputs:
                self.get_logger().warn(
                    f"Waiting for inputs: alignment_json={self.alignment_json} csv={self.default_input_csv}"
                )
                self._warned_missing_inputs = True
            return

        points = self.load_points()
        if len(points) < 2:
            self.get_logger().warn("gps path csv has fewer than 2 points, skip publish")
            return

        map_points = self.latlon_to_map_points(points)
        dense_points = self.densify(map_points)
        path = self.build_path(dense_points)
        self.preview_pub.publish(path)
        if self.publish_to_execution_topic:
            self.execution_pub.publish(path)
        self._published_once = True
        self.get_logger().info(
            f"Published GPS path preview with {len(path.poses)} poses; execution={int(self.publish_to_execution_topic)}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = GpsPathPublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
