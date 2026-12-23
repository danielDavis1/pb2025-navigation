#!/usr/bin/env python3

import argparse
import csv
import math
import os
import time
from typing import Optional

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


DROP_PATTERNS = (
    "Message Filter dropping message",
    "timestamp on the message is earlier than all the data in the transform cache",
)


def yaw_from_quat(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_pi(value: float) -> float:
    while value > math.pi:
        value -= 2.0 * math.pi
    while value < -math.pi:
        value += 2.0 * math.pi
    return value


def stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class LogDropCounter:
    def __init__(self, path: str):
        self.path = path
        self.offset = 0
        self.total = 0

    def poll(self) -> int:
        if not self.path or not os.path.exists(self.path):
            return self.total
        with open(self.path, "r", encoding="utf-8", errors="replace") as f:
            f.seek(self.offset)
            for line in f:
                if any(pattern in line for pattern in DROP_PATTERNS):
                    self.total += 1
            self.offset = f.tell()
        return self.total


class ObstacleScanTfProbe(Node):
    def __init__(self, args):
        super().__init__("obstacle_scan_tf_probe")
        self.args = args
        self.tf_buffer = Buffer(cache_time=Duration(seconds=args.tf_cache_sec))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.log_counter = LogDropCounter(args.log_file)

        self.count = 0
        self.tf_at_stamp_ok = 0
        self.tf_latest_ok = 0
        self.tf_at_stamp_fail = 0
        self.tf_latest_fail = 0
        self.age_sum_ms = 0.0
        self.age_max_ms = 0.0
        self.dyaw_max_deg = 0.0
        self.dxy_max_m = 0.0
        self.started = time.monotonic()
        self.last_report = time.monotonic()
        self.last_drop_total = 0
        self.csv_file = None
        self.csv_writer = None

        if args.csv:
            self.csv_file = open(args.csv, "w", newline="", encoding="utf-8")
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow([
                "recv_sec",
                "scan_stamp_sec",
                "scan_age_ms",
                "tf_at_stamp_ok",
                "tf_latest_ok",
                "stamp_to_latest_dyaw_deg",
                "stamp_to_latest_dxy_m",
                "tf_at_stamp_error",
                "tf_latest_error",
            ])

        self.sub = self.create_subscription(
            LaserScan,
            args.scan_topic,
            self.on_scan,
            qos_profile_sensor_data,
        )
        self.timer = self.create_timer(args.report_period_sec, self.report)
        self.get_logger().info(
            f"Probing scan={args.scan_topic} target_frame={args.target_frame} "
            f"timeout={args.tf_timeout_sec:.3f}s log_file={args.log_file or 'none'}"
        )

    def destroy_node(self):
        if self.csv_file:
            self.csv_file.close()
        super().destroy_node()

    def lookup(self, target_frame: str, source_frame: str, stamp: Time):
        return self.tf_buffer.lookup_transform(
            target_frame,
            source_frame,
            stamp,
            timeout=Duration(seconds=self.args.tf_timeout_sec),
        )

    def on_scan(self, msg: LaserScan):
        now = self.get_clock().now()
        scan_time = Time.from_msg(msg.header.stamp)
        age_ms = max(0.0, (now - scan_time).nanoseconds / 1_000_000.0)
        self.count += 1
        self.age_sum_ms += age_ms
        self.age_max_ms = max(self.age_max_ms, age_ms)

        tf_at_stamp = None
        tf_latest = None
        stamp_error = ""
        latest_error = ""

        try:
            tf_at_stamp = self.lookup(self.args.target_frame, msg.header.frame_id, scan_time)
            self.tf_at_stamp_ok += 1
        except TransformException as ex:
            self.tf_at_stamp_fail += 1
            stamp_error = str(ex)

        try:
            tf_latest = self.lookup(self.args.target_frame, msg.header.frame_id, Time())
            self.tf_latest_ok += 1
        except TransformException as ex:
            self.tf_latest_fail += 1
            latest_error = str(ex)

        dyaw_deg = ""
        dxy_m = ""
        if tf_at_stamp is not None and tf_latest is not None:
            yaw_stamp = yaw_from_quat(tf_at_stamp.transform.rotation)
            yaw_latest = yaw_from_quat(tf_latest.transform.rotation)
            dyaw = abs(math.degrees(wrap_pi(yaw_latest - yaw_stamp)))
            dx = tf_latest.transform.translation.x - tf_at_stamp.transform.translation.x
            dy = tf_latest.transform.translation.y - tf_at_stamp.transform.translation.y
            dxy = math.hypot(dx, dy)
            self.dyaw_max_deg = max(self.dyaw_max_deg, dyaw)
            self.dxy_max_m = max(self.dxy_max_m, dxy)
            dyaw_deg = f"{dyaw:.6f}"
            dxy_m = f"{dxy:.6f}"

        if self.csv_writer:
            self.csv_writer.writerow([
                f"{now.nanoseconds / 1e9:.9f}",
                f"{stamp_to_sec(msg.header.stamp):.9f}",
                f"{age_ms:.3f}",
                int(tf_at_stamp is not None),
                int(tf_latest is not None),
                dyaw_deg,
                dxy_m,
                stamp_error,
                latest_error,
            ])
            self.csv_file.flush()

    def report(self):
        elapsed = max(time.monotonic() - self.started, 1e-6)
        avg_age = self.age_sum_ms / self.count if self.count else 0.0
        drop_total = self.log_counter.poll()
        drop_delta = drop_total - self.last_drop_total
        self.last_drop_total = drop_total
        self.get_logger().info(
            f"samples={self.count} hz={self.count / elapsed:.2f} "
            f"age_avg_ms={avg_age:.1f} age_max_ms={self.age_max_ms:.1f} "
            f"tf_at_stamp_ok={self.tf_at_stamp_ok} fail={self.tf_at_stamp_fail} "
            f"tf_latest_ok={self.tf_latest_ok} fail={self.tf_latest_fail} "
            f"dyaw_max_deg={self.dyaw_max_deg:.3f} dxy_max_m={self.dxy_max_m:.3f} "
            f"message_filter_drops_total={drop_total} delta={drop_delta}"
        )


def parse_args():
    parser = argparse.ArgumentParser(description="Probe /obstacle_scan timestamp and TF health.")
    parser.add_argument("--scan-topic", default="/obstacle_scan")
    parser.add_argument("--target-frame", default="odom")
    parser.add_argument("--tf-timeout-sec", type=float, default=0.05)
    parser.add_argument("--tf-cache-sec", type=float, default=20.0)
    parser.add_argument("--report-period-sec", type=float, default=2.0)
    parser.add_argument("--duration-sec", type=float, default=0.0)
    parser.add_argument("--log-file", default="")
    parser.add_argument("--csv", default="")
    args, ros_args = parser.parse_known_args()
    return args, ros_args


def main():
    args, ros_args = parse_args()
    rclpy.init(args=ros_args)
    node = ObstacleScanTfProbe(args)
    deadline = time.monotonic() + args.duration_sec if args.duration_sec > 0.0 else None
    try:
      while rclpy.ok():
          rclpy.spin_once(node, timeout_sec=0.1)
          if deadline is not None and time.monotonic() >= deadline:
              break
    finally:
        node.report()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
