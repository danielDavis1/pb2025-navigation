#!/usr/bin/env python3

import math

import rclpy
from std_msgs.msg import Header
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


class LivoxObstacleFilter(Node):
    def __init__(self) -> None:
        super().__init__("livox_obstacle_filter")

        self.declare_parameter("input_topic", "/livox/lidar")
        self.declare_parameter("output_topic", "/livox/obstacle_cloud")
        self.declare_parameter("target_frame", "base_footprint")
        self.declare_parameter("min_range", 0.25)
        self.declare_parameter("max_range", 8.0)
        self.declare_parameter("min_height", 0.20)
        self.declare_parameter("max_height", 1.20)
        self.declare_parameter("body_x_min", -1.0)
        self.declare_parameter("body_x_max", 0.85)
        self.declare_parameter("body_y_min", -0.75)
        self.declare_parameter("body_y_max", 0.75)
        self.declare_parameter("body_z_min", -0.25)
        self.declare_parameter("body_z_max", 1.65)
        self.declare_parameter("verbose", False)

        self.input_topic = str(self.get_parameter("input_topic").value)
        self.output_topic = str(self.get_parameter("output_topic").value)
        self.target_frame = str(self.get_parameter("target_frame").value)
        self.min_range = float(self.get_parameter("min_range").value)
        self.max_range = float(self.get_parameter("max_range").value)
        self.min_height = float(self.get_parameter("min_height").value)
        self.max_height = float(self.get_parameter("max_height").value)
        self.body_x_min = float(self.get_parameter("body_x_min").value)
        self.body_x_max = float(self.get_parameter("body_x_max").value)
        self.body_y_min = float(self.get_parameter("body_y_min").value)
        self.body_y_max = float(self.get_parameter("body_y_max").value)
        self.body_z_min = float(self.get_parameter("body_z_min").value)
        self.body_z_max = float(self.get_parameter("body_z_max").value)
        self.verbose = bool(self.get_parameter("verbose").value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.pub = self.create_publisher(PointCloud2, self.output_topic, qos_profile_sensor_data)
        self.sub = self.create_subscription(PointCloud2, self.input_topic, self.on_cloud, qos_profile_sensor_data)
        self.stats_pub = self.create_publisher(String, f"{self.output_topic}/stats", 10)
        self.cloud_count = 0
        self.get_logger().info(
            f"Filtering {self.input_topic} -> {self.output_topic} in frame {self.target_frame}"
        )

    def _lookup_transform(self, source_frame: str):
        try:
            return self.tf_buffer.lookup_transform(
                self.target_frame,
                source_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.2),
            )
        except TransformException as exc:
            self.get_logger().warn(f"TF lookup failed ({self.target_frame} <- {source_frame}): {exc}")
            return None

    def _transform_point(self, x: float, y: float, z: float, tf_msg):
        t = tf_msg.transform.translation
        q = tf_msg.transform.rotation
        qw, qx, qy, qz = q.w, q.x, q.y, q.z
        # Standard quaternion-to-matrix rotation.
        r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
        r01 = 2.0 * (qx * qy - qz * qw)
        r02 = 2.0 * (qx * qz + qy * qw)
        r10 = 2.0 * (qx * qy + qz * qw)
        r11 = 1.0 - 2.0 * (qx * qx + qz * qz)
        r12 = 2.0 * (qy * qz - qx * qw)
        r20 = 2.0 * (qx * qz - qy * qw)
        r21 = 2.0 * (qy * qz + qx * qw)
        r22 = 1.0 - 2.0 * (qx * qx + qy * qy)
        rx = r00 * x + r01 * y + r02 * z + t.x
        ry = r10 * x + r11 * y + r12 * z + t.y
        rz = r20 * x + r21 * y + r22 * z + t.z
        return rx, ry, rz

    def on_cloud(self, msg: PointCloud2) -> None:
        tf_msg = self._lookup_transform(msg.header.frame_id)
        if tf_msg is None:
            return

        total = 0
        kept = 0
        filtered_points = []
        has_intensity = any(field.name == "intensity" for field in msg.fields)
        field_names = ("x", "y", "z", "intensity") if has_intensity else ("x", "y", "z")
        for pt in point_cloud2.read_points(msg, field_names=field_names, skip_nans=True):
            total += 1
            x, y, z = self._transform_point(pt[0], pt[1], pt[2], tf_msg)
            intensity = float(pt[3]) if has_intensity else 0.0
            dist = math.hypot(x, y)
            if dist < self.min_range or dist > self.max_range:
                continue
            if z < self.min_height or z > self.max_height:
                continue
            if self.body_x_min <= x <= self.body_x_max and self.body_y_min <= y <= self.body_y_max and self.body_z_min <= z <= self.body_z_max:
                continue
            filtered_points.append((x, y, z, intensity))
            kept += 1

        fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        out = point_cloud2.create_cloud(
            Header(frame_id=self.target_frame, stamp=self.get_clock().now().to_msg()),
            fields,
            filtered_points,
        )
        self.pub.publish(out)
        self.cloud_count += 1
        if self.verbose or self.cloud_count % 20 == 0:
            summary = String()
            summary.data = f"in={total};out={kept};drop={total-kept}"
            self.stats_pub.publish(summary)
            self.get_logger().info(summary.data)


def main() -> None:
    rclpy.init()
    node = LivoxObstacleFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
