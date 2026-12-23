#!/usr/bin/env python3

import math
from datetime import datetime, timezone
from typing import List, Optional

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool, Float32, String
from tf2_msgs.msg import TFMessage


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")


def clamp_quality(value: float) -> float:
    return max(0.0, min(100.0, value))


class GpsQualityMonitor(Node):
    def __init__(self):
        super().__init__("gps_quality_monitor")

        self.declare_parameter("gps_topic", "/gps/fix")
        self.declare_parameter("gps_diag_topic", "/gps/diag")
        self.declare_parameter("quality_topic", "/gps/quality")
        self.declare_parameter("rtk_available_topic", "/gps/rtk_available")
        self.declare_parameter("diagnostic_topic", "/gps/diagnostic")
        self.declare_parameter("status_text_topic", "/gps/status_text")
        self.declare_parameter("output_frame", "map")
        self.declare_parameter("base_frame_candidates", ["base_link", "base_footprint", "gimbal_yaw_fake"])
        self.declare_parameter("fixed_min_streak", 5)
        self.declare_parameter("max_fix_age_sec", 2.0)
        self.declare_parameter("max_horizontal_stddev_m", 2.5)
        self.declare_parameter("max_vertical_stddev_m", 5.0)
        self.declare_parameter("max_covariance_trace_m2", 25.0)

        self.gps_topic = self.get_parameter("gps_topic").value
        self.gps_diag_topic = self.get_parameter("gps_diag_topic").value
        self.base_frame_candidates: List[str] = list(self.get_parameter("base_frame_candidates").value)
        self.fixed_min_streak = int(self.get_parameter("fixed_min_streak").value)
        self.max_fix_age_sec = float(self.get_parameter("max_fix_age_sec").value)
        self.max_horizontal_stddev_m = float(self.get_parameter("max_horizontal_stddev_m").value)
        self.max_vertical_stddev_m = float(self.get_parameter("max_vertical_stddev_m").value)
        self.max_covariance_trace_m2 = float(self.get_parameter("max_covariance_trace_m2").value)

        quality_topic = self.get_parameter("quality_topic").value
        rtk_available_topic = self.get_parameter("rtk_available_topic").value
        diagnostic_topic = self.get_parameter("diagnostic_topic").value
        status_text_topic = self.get_parameter("status_text_topic").value

        self.quality_pub = self.create_publisher(Float32, quality_topic, 10)
        self.rtk_pub = self.create_publisher(Bool, rtk_available_topic, 10)
        self.diag_pub = self.create_publisher(String, diagnostic_topic, 10)
        self.status_pub = self.create_publisher(String, status_text_topic, 10)

        self.create_subscription(NavSatFix, self.gps_topic, self.on_fix, 20)
        self.create_subscription(DiagnosticArray, self.gps_diag_topic, self.on_diag, 20)

        self.last_fix: Optional[NavSatFix] = None
        self.last_fix_received_time: Optional[float] = None
        self.last_diag_summary: str = "no diagnostic received"
        self.good_streak = 0
        self.last_quality = None
        self.last_rtk_available = None
        self.last_status_text = ""
        self.create_timer(1.0, self.publish_state)
        self.get_logger().info(f"gps_quality_monitor started, observing {self.gps_topic}")

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def on_fix(self, msg: NavSatFix):
        self.last_fix = msg
        self.last_fix_received_time = self.now_sec()

        if self.is_good_fix(msg):
            self.good_streak += 1
        else:
            self.good_streak = 0

    def on_diag(self, msg: DiagnosticArray):
        if not msg.status:
            self.last_diag_summary = "diagnostic array empty"
            return
        parts = []
        for item in msg.status[:4]:
            parts.append(f"{item.name}:{item.level}:{item.message}")
        self.last_diag_summary = " | ".join(parts)

    # aux topics disabled by default to keep the node lightweight

    def is_good_fix(self, msg: NavSatFix) -> bool:
        if math.isnan(msg.latitude) or math.isnan(msg.longitude):
            return False
        if msg.status.status < 0:
            return False

        trace = (
            float(msg.position_covariance[0]) +
            float(msg.position_covariance[4]) +
            float(msg.position_covariance[8])
        )
        h_stddev = math.sqrt(max(0.0, msg.position_covariance[0] + msg.position_covariance[4]) / 2.0)
        v_stddev = math.sqrt(max(0.0, msg.position_covariance[8]))

        if trace > self.max_covariance_trace_m2:
            return False
        if h_stddev > self.max_horizontal_stddev_m:
            return False
        if v_stddev > self.max_vertical_stddev_m:
            return False
        return True

    def estimate_quality(self) -> float:
        if self.last_fix is None or self.last_fix_received_time is None:
            return 0.0

        age = self.now_sec() - self.last_fix_received_time
        if age > self.max_fix_age_sec:
            return 0.0

        msg = self.last_fix
        trace = (
            float(msg.position_covariance[0]) +
            float(msg.position_covariance[4]) +
            float(msg.position_covariance[8])
        )
        h_stddev = math.sqrt(max(0.0, msg.position_covariance[0] + msg.position_covariance[4]) / 2.0)
        v_stddev = math.sqrt(max(0.0, msg.position_covariance[8]))

        quality = 100.0
        quality -= min(50.0, age * 20.0)
        quality -= min(25.0, h_stddev * 10.0)
        quality -= min(15.0, v_stddev * 4.0)
        quality -= min(20.0, trace)

        if msg.status.status < 0:
            quality = 0.0
        elif msg.status.status == 0:
            quality -= 15.0
        elif msg.status.status == 1:
            quality -= 5.0

        if self.good_streak >= self.fixed_min_streak:
            quality += 10.0

        return clamp_quality(quality)

    def publish_state(self):
        quality = self.estimate_quality()
        rtk_available = self.good_streak >= self.fixed_min_streak and quality >= 70.0

        quality_msg = Float32()
        quality_msg.data = float(quality)
        self.quality_pub.publish(quality_msg)

        rtk_msg = Bool()
        rtk_msg.data = bool(rtk_available)
        self.rtk_pub.publish(rtk_msg)

        age_text = "unknown"
        if self.last_fix_received_time is not None:
          age_text = f"{self.now_sec() - self.last_fix_received_time:.2f}s"

        diag_msg = String()
        diag_msg.data = (
            f"time={utc_now()} gps_topic={self.gps_topic} quality={quality:.1f} "
            f"rtk_available={int(rtk_available)} good_streak={self.good_streak} "
            f"fix_age={age_text} diag={self.last_diag_summary}"
        )
        self.diag_pub.publish(diag_msg)

        status_msg = String()
        status_msg.data = self.render_status_text(quality, rtk_available)
        self.status_pub.publish(status_msg)

    def render_status_text(self, quality: float, rtk_available: bool) -> str:
        if self.last_fix is None:
            return "GPS unavailable: no fix received yet"

        flags = []
        flags.append(f"quality={quality:.1f}")
        flags.append(f"rtk_available={int(rtk_available)}")
        flags.append(f"navsat_status={int(self.last_fix.status.status)}")
        flags.append(f"base_frame={self.base_frame_seen or 'unknown'}")
        flags.append(f"odom_seen={int(self.last_chassis_odom_time is not None)}")
        flags.append(f"loc_odom_seen={int(self.last_localization_odom_time is not None)}")
        flags.append(f"tf_seen={int(self.last_tf_time is not None)}")
        return " | ".join(flags)


def main(args=None):
    rclpy.init(args=args)
    node = GpsQualityMonitor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
