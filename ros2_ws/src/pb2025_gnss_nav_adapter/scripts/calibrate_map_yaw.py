#!/usr/bin/env python3

import argparse
import json
import math
import signal
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node


def wrap_deg(angle: float) -> float:
    while angle > 180.0:
        angle -= 360.0
    while angle < -180.0:
        angle += 360.0
    return angle


def heading_deg(dx: float, dy: float) -> Optional[float]:
    if math.hypot(dx, dy) < 1e-6:
        return None
    return math.degrees(math.atan2(dy, dx))


def load_datum(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    if "datum" not in data:
        raise ValueError("datum.yaml must contain top-level 'datum'")
    return data["datum"]


def default_datum_file() -> str:
    return str(Path(get_package_share_directory("pb2025_gnss_nav_adapter")) / "config" / "datum.yaml")


@dataclass
class OdomSample:
    stamp_sec: float
    x: float
    y: float
    vx: float
    vy: float
    wz: float


@dataclass
class PairSample:
    stamp_sec: float
    local: OdomSample
    gps_map: OdomSample


def stamp_sec(msg: Odometry, fallback_sec: Optional[float] = None) -> float:
    value = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
    if value == 0.0 and fallback_sec is not None:
        return fallback_sec
    return value


def sample_from_odom(msg: Odometry, fallback_sec: Optional[float] = None) -> OdomSample:
    return OdomSample(
        stamp_sec=stamp_sec(msg, fallback_sec),
        x=float(msg.pose.pose.position.x),
        y=float(msg.pose.pose.position.y),
        vx=float(msg.twist.twist.linear.x),
        vy=float(msg.twist.twist.linear.y),
        wz=float(msg.twist.twist.angular.z),
    )


def maybe_append_pair(
    samples: list[PairSample],
    local: Optional[OdomSample],
    gps_map: Optional[OdomSample],
    max_time_diff: float,
    min_speed: float,
    max_abs_wz: float,
    min_interval: float,
) -> None:
    if local is None or gps_map is None:
        return
    if abs(local.stamp_sec - gps_map.stamp_sec) > max_time_diff:
        return
    if math.hypot(local.vx, local.vy) < min_speed:
        return
    if abs(local.wz) > max_abs_wz:
        return
    stamp = max(local.stamp_sec, gps_map.stamp_sec)
    if samples and stamp - samples[-1].stamp_sec < min_interval:
        return
    samples.append(PairSample(stamp_sec=stamp, local=local, gps_map=gps_map))


def analyze_samples(
    samples: list[PairSample],
    datum: dict[str, Any],
    target_map_heading_deg: Optional[float],
    use_local_heading_as_target: bool,
    min_distance: float,
) -> dict[str, Any]:
    if len(samples) < 2:
        raise ValueError("Not enough paired moving samples. Drive straight for a few meters and try again.")

    first = samples[0]
    last = samples[-1]
    local_dx = last.local.x - first.local.x
    local_dy = last.local.y - first.local.y
    gps_dx = last.gps_map.x - first.gps_map.x
    gps_dy = last.gps_map.y - first.gps_map.y
    local_distance = math.hypot(local_dx, local_dy)
    gps_distance = math.hypot(gps_dx, gps_dy)
    if local_distance < min_distance or gps_distance < min_distance:
        raise ValueError(
            f"Motion is too short: local={local_distance:.3f}m gps_map={gps_distance:.3f}m. "
            f"Need at least {min_distance:.3f}m."
        )

    local_heading = heading_deg(local_dx, local_dy)
    gps_heading = heading_deg(gps_dx, gps_dy)
    if local_heading is None or gps_heading is None:
        raise ValueError("Unable to compute motion headings.")

    if target_map_heading_deg is None and not use_local_heading_as_target:
        raise ValueError(
            "No fixed map heading was provided. For datum calibration, pass --target-map-heading-deg. "
            "Using /odometry/local as the target is only a rough diagnostic because odom yaw can change at every startup. "
            "If you still want the old rough behavior, add --use-local-heading-as-target."
        )
    desired_heading = target_map_heading_deg if target_map_heading_deg is not None else local_heading
    current_map_yaw = float(datum.get("map_yaw_deg", 0.0))
    yaw_deg = float(datum.get("yaw_deg", 0.0))
    correction = wrap_deg(desired_heading - gps_heading)
    suggested_map_yaw = wrap_deg(current_map_yaw + correction)

    return {
        "sample_count": len(samples),
        "duration_sec": last.stamp_sec - first.stamp_sec,
        "current_yaw_deg": yaw_deg,
        "current_map_yaw_deg": current_map_yaw,
        "current_effective_map_yaw_deg": wrap_deg(current_map_yaw - yaw_deg),
        "local_distance_m": local_distance,
        "gps_map_distance_m": gps_distance,
        "local_motion_heading_deg": local_heading,
        "gps_map_motion_heading_deg": gps_heading,
        "target_map_heading_deg": target_map_heading_deg,
        "used_local_heading_as_target": target_map_heading_deg is None,
        "desired_map_heading_deg": desired_heading,
        "suggested_map_yaw_correction_deg": correction,
        "suggested_map_yaw_deg": suggested_map_yaw,
        "suggested_effective_map_yaw_deg": wrap_deg(suggested_map_yaw - yaw_deg),
    }


class OnlineCollector(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("calibrate_map_yaw")
        self.args = args
        self.local: Optional[OdomSample] = None
        self.gps_map: Optional[OdomSample] = None
        self.samples: list[PairSample] = []
        self.create_subscription(Odometry, args.local_topic, self.local_cb, 10)
        self.create_subscription(Odometry, args.gps_map_topic, self.gps_map_cb, 10)
        self.create_timer(0.1, self.capture)

    def local_cb(self, msg: Odometry) -> None:
        self.local = sample_from_odom(msg)

    def gps_map_cb(self, msg: Odometry) -> None:
        self.gps_map = sample_from_odom(msg)

    def capture(self) -> None:
        before = len(self.samples)
        maybe_append_pair(
            self.samples,
            self.local,
            self.gps_map,
            self.args.max_time_diff,
            self.args.min_speed,
            self.args.max_abs_wz,
            self.args.sample_interval,
        )
        if len(self.samples) != before and len(self.samples) % 5 == 0:
            first = self.samples[0]
            last = self.samples[-1]
            local_distance = math.hypot(last.local.x - first.local.x, last.local.y - first.local.y)
            gps_distance = math.hypot(last.gps_map.x - first.gps_map.x, last.gps_map.y - first.gps_map.y)
            self.get_logger().info(
                f"samples={len(self.samples)} local_distance={local_distance:.2f}m gps_map_distance={gps_distance:.2f}m"
            )


def analyze_bag(args: argparse.Namespace) -> list[PairSample]:
    from rclpy.serialization import deserialize_message
    import rosbag2_py
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(
        uri=str(Path(args.bag).expanduser()),
        storage_id=rosbag2_py.get_default_storage_id(),
    )
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr",
    )
    reader.open(storage_options, converter_options)
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    message_types = {topic: get_message(type_name) for topic, type_name in topic_types.items()}

    local: Optional[OdomSample] = None
    gps_map: Optional[OdomSample] = None
    samples: list[PairSample] = []
    while reader.has_next():
        topic, data, timestamp_ns = reader.read_next()
        if topic not in (args.local_topic, args.gps_map_topic):
            continue
        msg = deserialize_message(data, message_types[topic])
        fallback_sec = float(timestamp_ns) * 1e-9
        if topic == args.local_topic:
            local = sample_from_odom(msg, fallback_sec)
        elif topic == args.gps_map_topic:
            gps_map = sample_from_odom(msg, fallback_sec)
        maybe_append_pair(
            samples,
            local,
            gps_map,
            args.max_time_diff,
            args.min_speed,
            args.max_abs_wz,
            args.sample_interval,
        )
    return samples


def print_report(report: dict[str, Any]) -> None:
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print(
        "next_step=Write suggested_map_yaw_deg to datum.yaml, restart gps_fix_to_map_odometry/ekf_global, "
        "then repeat the same straight-line test."
    )


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Quickly suggest datum.map_yaw_deg from a straight driving segment."
    )
    parser.add_argument("--bag", default="", help="Optional rosbag path. If omitted, collect online until Ctrl+C.")
    parser.add_argument("--datum-file", default=default_datum_file(), help="Path to datum.yaml")
    parser.add_argument("--local-topic", default="/odometry/local")
    parser.add_argument("--gps-map-topic", default="/odometry/gps_map")
    parser.add_argument(
        "--target-map-heading-deg",
        type=float,
        default=None,
        help="Known desired map heading of the driven line in the map frame. East/right=0, north/up=90.",
    )
    parser.add_argument(
        "--use-local-heading-as-target",
        action="store_true",
        help="Use /odometry/local motion heading as a rough target. Not recommended for final datum calibration.",
    )
    parser.add_argument("--min-speed", type=float, default=0.10)
    parser.add_argument("--max-abs-wz", type=float, default=0.12)
    parser.add_argument("--max-time-diff", type=float, default=0.25)
    parser.add_argument("--sample-interval", type=float, default=0.5)
    parser.add_argument("--min-distance", type=float, default=1.0)
    parser.add_argument("--report-json", default="")
    args = parser.parse_args()

    datum = load_datum(Path(args.datum_file).expanduser())
    if args.bag:
        samples = analyze_bag(args)
        report = analyze_samples(
            samples,
            datum,
            args.target_map_heading_deg,
            args.use_local_heading_as_target,
            args.min_distance,
        )
        report["bag"] = str(Path(args.bag).expanduser())
        print_report(report)
    else:
        rclpy.init(args=None)
        node = OnlineCollector(args)

        def handle_signal(signum, frame):  # type: ignore[no-untyped-def]
            del signum, frame
            raise KeyboardInterrupt

        signal.signal(signal.SIGINT, handle_signal)
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            report = analyze_samples(
                node.samples,
                datum,
                args.target_map_heading_deg,
                args.use_local_heading_as_target,
                args.min_distance,
            )
            print_report(report)
        finally:
            if "report" in locals() and args.report_json:
                report_path = Path(args.report_json).expanduser()
                report_path.parent.mkdir(parents=True, exist_ok=True)
                report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            if rclpy.ok():
                node.destroy_node()
                rclpy.shutdown()


if __name__ == "__main__":
    main()
