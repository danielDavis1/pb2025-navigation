#!/usr/bin/env python3

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Optional

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_deg(angle_deg: float) -> float:
    while angle_deg > 180.0:
        angle_deg -= 360.0
    while angle_deg < -180.0:
        angle_deg += 360.0
    return angle_deg


def mean_angle_deg(values: list[float]) -> Optional[float]:
    if not values:
        return None
    sin_sum = sum(math.sin(math.radians(v)) for v in values)
    cos_sum = sum(math.cos(math.radians(v)) for v in values)
    return wrap_deg(math.degrees(math.atan2(sin_sum, cos_sum)))


def convention_hint(error_deg: float, measured_yaw_deg: float, expected_heading_deg: float) -> str:
    abs_error = abs(error_deg)
    reversed_error = abs(wrap_deg(measured_yaw_deg + expected_heading_deg))
    if min(abs(abs_error - 90.0), abs(abs_error - 180.0), reversed_error) <= 15.0:
        return "heading source is not in ROS ENU yaw convention"
    return "heading source is close to ROS ENU yaw convention"


class HeadingEnuChecker(Node):
    def __init__(self, topic: str, expected_heading_deg: float, samples: int, timeout_sec: float) -> None:
        super().__init__("verify_heading_enu_convention")
        self.topic = topic
        self.expected_heading_deg = expected_heading_deg
        self.target_samples = samples
        self.timeout_sec = timeout_sec
        self.yaws_deg: list[float] = []
        self.start_time = self.get_clock().now()
        self.create_subscription(Imu, topic, self.imu_cb, 10)

    def imu_cb(self, msg: Imu) -> None:
        yaw = yaw_from_quat(
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w,
        )
        self.yaws_deg.append(wrap_deg(math.degrees(yaw)))

    def timed_out(self) -> bool:
        elapsed = (self.get_clock().now() - self.start_time).nanoseconds * 1e-9
        return elapsed >= self.timeout_sec

    def done(self) -> bool:
        return len(self.yaws_deg) >= self.target_samples or self.timed_out()

    def build_report(self) -> dict:
        measured = mean_angle_deg(self.yaws_deg)
        if measured is None:
            return {
                "topic": self.topic,
                "expected_heading_deg": self.expected_heading_deg,
                "sample_count": 0,
                "measured_yaw_deg": None,
                "error_deg": None,
                "status": "FAIL",
                "message": "no IMU samples received",
            }

        error = wrap_deg(measured - self.expected_heading_deg)
        status = "PASS" if abs(error) <= 10.0 else "FAIL"
        return {
            "topic": self.topic,
            "expected_heading_deg": self.expected_heading_deg,
            "sample_count": len(self.yaws_deg),
            "measured_yaw_deg": measured,
            "error_deg": error,
            "status": status,
            "message": convention_hint(error, measured, self.expected_heading_deg),
            "ros_enu_expectation": {
                "East": 0.0,
                "North": 90.0,
                "West": 180.0,
                "South": -90.0,
            },
        }


def main() -> int:
    parser = argparse.ArgumentParser(description="Verify that an IMU heading topic follows ROS ENU yaw convention.")
    parser.add_argument("--topic", default="/gps/heading_imu")
    parser.add_argument("--expected-heading-deg", type=float, required=True)
    parser.add_argument("--samples", type=int, default=100)
    parser.add_argument("--timeout-sec", type=float, default=15.0)
    parser.add_argument("--output-json", required=True)
    args = parser.parse_args()

    rclpy.init(args=None)
    node = HeadingEnuChecker(
        topic=args.topic,
        expected_heading_deg=args.expected_heading_deg,
        samples=args.samples,
        timeout_sec=args.timeout_sec,
    )
    try:
        while rclpy.ok() and not node.done():
            rclpy.spin_once(node, timeout_sec=0.2)
        report = node.build_report()
    finally:
        node.destroy_node()
        rclpy.shutdown()

    output_path = Path(args.output_json).expanduser()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report["status"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
