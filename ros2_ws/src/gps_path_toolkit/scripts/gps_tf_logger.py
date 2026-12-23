#!/usr/bin/env python3

from __future__ import annotations

import argparse
import csv
import math
import os
from dataclasses import dataclass
from typing import Optional, Tuple

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import NavSatFix
import tf2_ros
from pyproj import CRS, Transformer


def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


@dataclass
class LocalProjector:
    transformer: Transformer
    origin_e: float
    origin_n: float
    epsg: int

    @staticmethod
    def from_first_fix(lat: float, lon: float) -> "LocalProjector":
        zone = int((lon + 180.0) / 6.0) + 1
        epsg = 32600 + zone if lat >= 0.0 else 32700 + zone
        transformer = Transformer.from_crs(CRS.from_epsg(4326), CRS.from_epsg(epsg), always_xy=True)
        e0, n0 = transformer.transform(lon, lat)
        return LocalProjector(transformer=transformer, origin_e=e0, origin_n=n0, epsg=epsg)

    def to_local_en(self, lat: float, lon: float):
        e, n = self.transformer.transform(lon, lat)
        return e, n, e - self.origin_e, n - self.origin_n


class RtkTfLogger(Node):
    def __init__(self, gps_topic: str, map_frame: str, base_frame: str, out_csv: str):
        super().__init__("rtk_tf_logger")
        self.gps_topic = gps_topic
        self.map_frame = map_frame
        self.base_frame = base_frame
        self.out_csv = out_csv
        self.projector: Optional[LocalProjector] = None

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=60.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.sub = self.create_subscription(NavSatFix, gps_topic, self.on_gps, 50)

        os.makedirs(os.path.dirname(out_csv) or ".", exist_ok=True)
        self.fp = open(out_csv, "w", newline="")
        self.writer = csv.writer(self.fp)
        self.writer.writerow([
            "t_sec", "t_nsec", "lat", "lon", "alt",
            "cov_x", "cov_y", "sigma_xy",
            "utm_epsg", "utm_e", "utm_n", "E_local", "N_local",
            "map_x", "map_y", "map_yaw_deg"
        ])

    def on_gps(self, msg: NavSatFix):
        if msg.status.status < 0:
            return
        cov_x = float(msg.position_covariance[0])
        cov_y = float(msg.position_covariance[4])
        if cov_x <= 0.0 or cov_y <= 0.0:
            return
        sigma = math.sqrt(max(cov_x, cov_y))

        if self.projector is None:
            self.projector = LocalProjector.from_first_fix(msg.latitude, msg.longitude)

        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time.from_msg(msg.header.stamp))
        except Exception:
            try:
                tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
            except Exception:
                return

        e, n, e_local, n_local = self.projector.to_local_en(msg.latitude, msg.longitude)
        yaw = math.degrees(quat_to_yaw(
            tf.transform.rotation.x,
            tf.transform.rotation.y,
            tf.transform.rotation.z,
            tf.transform.rotation.w,
        ))
        self.writer.writerow([
            msg.header.stamp.sec, msg.header.stamp.nanosec,
            msg.latitude, msg.longitude, msg.altitude,
            cov_x, cov_y, sigma,
            self.projector.epsg, e, n, e_local, n_local,
            tf.transform.translation.x, tf.transform.translation.y, yaw
        ])
        self.fp.flush()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--gps-topic", default="/gps/fix")
    parser.add_argument("--map-frame", default="map")
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--out", default="/home/tom/Downloads/colcon_ws/gps_tf_pairs.csv")
    args = parser.parse_args()

    rclpy.init()
    node = RtkTfLogger(args.gps_topic, args.map_frame, args.base_frame, args.out)
    try:
        rclpy.spin(node)
    finally:
        node.fp.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
