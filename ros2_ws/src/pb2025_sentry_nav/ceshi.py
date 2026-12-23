#!/usr/bin/env python3
"""
Monitor ROS 2 message header.stamp vs system time (CLOCK_REALTIME/SYSTEM_TIME).

Key fix:
- Use sensor QoS (BEST_EFFORT) by default to match LaserScan / PointCloud2
  publishers such as pointcloud_to_laserscan.
- Optional --qos reliable to force RELIABLE subscription.

Usage:
  python3 time_diff_monitor.py --topic /cloud_registered --type pc2
  python3 time_diff_monitor.py --topic /obstacle_scan --type scan
  python3 time_diff_monitor.py --topic /terrain_map_ext --type pc2
  python3 time_diff_monitor.py --topic /cloud_registered --type pc2 --qos reliable
"""

from __future__ import annotations

import argparse
import statistics
import time
from collections import deque
from typing import Deque, Optional, Tuple

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)

from sensor_msgs.msg import LaserScan, PointCloud2


def time_msg_to_ns(stamp) -> int:
    """Convert builtin_interfaces/Time to nanoseconds."""
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def build_qos(qos_mode: str, depth: int) -> QoSProfile:
    """
    Build QoS profile for subscription.

    Args:
        qos_mode: 'sensor' (default), 'best_effort', or 'reliable'
        depth: Queue depth

    Returns:
        QoSProfile instance
    """
    if qos_mode == "sensor":
        # SensorDataQoS: BEST_EFFORT + VOLATILE, good for LaserScan/PointCloud2.
        # Compatible with RELIABLE publishers as well.
        qos = QoSProfile(
            depth=depth,
            reliability=qos_profile_sensor_data.reliability,
            durability=qos_profile_sensor_data.durability,
            history=qos_profile_sensor_data.history,
        )
        return qos

    qos = QoSProfile(depth=depth)
    qos.durability = DurabilityPolicy.VOLATILE

    if qos_mode == "best_effort":
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
    elif qos_mode == "reliable":
        qos.reliability = ReliabilityPolicy.RELIABLE
    else:
        raise ValueError("qos_mode must be 'sensor', 'best_effort', or 'reliable'")

    return qos


class TimeDiffMonitor(Node):
    """Print and aggregate (system_now - msg.header.stamp)."""

    def __init__(
        self,
        topic: str,
        msg_type: str,
        window: int,
        qos_mode: str,
        depth: int,
        verbose: bool,
    ) -> None:
        super().__init__("time_diff_monitor")

        self._topic = topic
        self._msg_type = msg_type
        self._window = window
        self._verbose = verbose

        # Use SYSTEM_TIME to match `date +%s.%N` (ignore /use_sim_time).
        self._sys_clock = Clock(clock_type=ClockType.SYSTEM_TIME)

        self._diff_ms_buf: Deque[float] = deque(maxlen=window)
        self._last_report_ns: int = 0

        qos = build_qos(qos_mode=qos_mode, depth=depth)

        if msg_type == "pc2":
            self._sub = self.create_subscription(
                PointCloud2,
                topic,
                self._on_msg,
                qos,
            )
        elif msg_type == "scan":
            self._sub = self.create_subscription(
                LaserScan,
                topic,
                self._on_msg,
                qos,
            )
        else:
            raise ValueError("msg_type must be 'pc2' or 'scan'")

        self.get_logger().info(
            f"Subscribed: {self._topic} (type={self._msg_type}) "
            f"qos={qos_mode} depth={depth} window={self._window}"
        )

    def _compute_stats(self) -> Optional[Tuple[float, float, float]]:
        """Return (mean, p95, max_abs) for diff_ms buffer."""
        if len(self._diff_ms_buf) < 10:
            return None

        data = list(self._diff_ms_buf)
        mean_ms = statistics.mean(data)

        # p95: guard for short buffer
        if len(data) >= 100:
            p95_ms = statistics.quantiles(data, n=100)[94]
        else:
            # Fallback: approximate p95 by sorting
            data_sorted = sorted(data)
            idx = int(0.95 * (len(data_sorted) - 1))
            p95_ms = data_sorted[idx]

        max_abs_ms = max(abs(x) for x in data)
        return mean_ms, p95_ms, max_abs_ms

    def _on_msg(self, msg) -> None:
        """Callback: compute time diff and print periodic stats."""
        now_ns = self._sys_clock.now().nanoseconds
        msg_ns = time_msg_to_ns(msg.header.stamp)

        # Positive => message stamp is older than system "now".
        diff_ms = (now_ns - msg_ns) / 1e6
        self._diff_ms_buf.append(diff_ms)

        if self._verbose:
            print(
                f"topic={self._topic} frame={msg.header.frame_id} "
                f"diff={diff_ms:+.3f}ms "
                f"msg_stamp={msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d} "
                f"wall_now={time.time():.6f}"
            )

        # Report stats every ~1s.
        if self._last_report_ns == 0:
            self._last_report_ns = now_ns

        if now_ns - self._last_report_ns > 1_000_000_000:
            self._last_report_ns = now_ns
            stats = self._compute_stats()
            if stats is None:
                return

            mean_ms, p95_ms, max_abs_ms = stats
            future_ratio = sum(1 for x in self._diff_ms_buf if x < 0) / len(
                self._diff_ms_buf
            )

            self.get_logger().info(
                f"[{self._topic}] mean={mean_ms:+.1f}ms p95={p95_ms:+.1f}ms "
                f"max_abs={max_abs_ms:.1f}ms future_ratio={future_ratio:.2f}"
            )


def parse_args() -> argparse.Namespace:
    """Parse command-line arguments."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", required=True, help="Topic name")
    parser.add_argument(
        "--type",
        choices=["pc2", "scan"],
        required=True,
        help="Message type: pc2=PointCloud2, scan=LaserScan",
    )
    parser.add_argument("--window", type=int, default=200, help="Stats window size")
    parser.add_argument(
        "--qos",
        choices=["sensor", "best_effort", "reliable"],
        default="sensor",
        help="Subscription QoS mode (default: sensor = BEST_EFFORT/VOLATILE)",
    )
    parser.add_argument(
        "--depth",
        type=int,
        default=50,
        help="Subscription queue depth (default: 50)",
    )
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="Print each message line (default: only 1Hz stats)",
    )
    return parser.parse_args()


def main() -> None:
    """Entrypoint."""
    args = parse_args()
    rclpy.init()
    node = TimeDiffMonitor(
        topic=args.topic,
        msg_type=args.type,
        window=args.window,
        qos_mode=args.qos,
        depth=args.depth,
        verbose=args.verbose,
    )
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
