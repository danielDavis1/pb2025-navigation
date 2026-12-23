#!/usr/bin/env python3

import argparse
import json
import math
import re
import signal
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix
from tf2_msgs.msg import TFMessage


EARTH_RADIUS_M = 6378137.0


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_to_pi(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def deg(angle_rad: float) -> float:
    return math.degrees(angle_rad)


def fmt(value: Optional[float], precision: int = 3) -> str:
    if value is None:
        return "na"
    return f"{value:.{precision}f}"


def msg_stamp_sec(msg: Any, fallback_sec: Optional[float] = None) -> float:
    header = getattr(msg, "header", None)
    stamp = getattr(header, "stamp", None)
    if stamp is None:
        return float(fallback_sec or 0.0)
    value = float(stamp.sec) + float(stamp.nanosec) * 1e-9
    if value == 0.0 and fallback_sec is not None:
        return float(fallback_sec)
    return value


@dataclass
class OdomSample:
    x: float
    y: float
    yaw: float
    stamp_sec: float
    vx: float
    vy: float
    wz: float
    frame_id: str
    child_frame_id: str
    covariance_xx: float
    covariance_yy: float
    covariance_yaw: float


@dataclass
class FixSample:
    x: float
    y: float
    stamp_sec: float
    frame_id: str
    latitude: float
    longitude: float
    status: int


class GpsProjector:
    def __init__(self) -> None:
        self.reference_lat_rad: Optional[float] = None
        self.reference_lon_rad: Optional[float] = None

    def project(self, msg: NavSatFix, fallback_sec: Optional[float] = None) -> Optional[FixSample]:
        if math.isnan(msg.latitude) or math.isnan(msg.longitude):
            return None
        lat_rad = math.radians(float(msg.latitude))
        lon_rad = math.radians(float(msg.longitude))
        if self.reference_lat_rad is None or self.reference_lon_rad is None:
            self.reference_lat_rad = lat_rad
            self.reference_lon_rad = lon_rad
        x = (lon_rad - self.reference_lon_rad) * math.cos(self.reference_lat_rad) * EARTH_RADIUS_M
        y = (lat_rad - self.reference_lat_rad) * EARTH_RADIUS_M
        return FixSample(
            x=x,
            y=y,
            stamp_sec=msg_stamp_sec(msg, fallback_sec),
            frame_id=str(msg.header.frame_id),
            latitude=float(msg.latitude),
            longitude=float(msg.longitude),
            status=int(msg.status.status),
        )


class DriftAccumulator:
    def __init__(
        self,
        run_name: str,
        diag_mode: str,
        heading_yaw_offset_deg: Optional[float],
        navsat_odom_source: str,
        gps_pose_source: str,
        map_odom_mode: str,
        min_stage_duration: float,
    ) -> None:
        self.run_name = run_name
        self.diag_mode = diag_mode
        self.heading_yaw_offset_deg = heading_yaw_offset_deg
        self.navsat_odom_source = navsat_odom_source
        self.gps_pose_source = gps_pose_source
        self.map_odom_mode = map_odom_mode
        self.min_stage_duration = min_stage_duration
        self.projector = GpsProjector()

        self.local: Optional[OdomSample] = None
        self.global_odom: Optional[OdomSample] = None
        self.odometry_gps: Optional[OdomSample] = None
        self.odometry_gps_map: Optional[OdomSample] = None
        self.gps_fix: Optional[FixSample] = None
        self.heading_yaw: Optional[float] = None
        self.map_to_odom: Optional[tuple[float, float, float]] = None
        self.latest_stamp_sec: Optional[float] = None

        self.previous_snapshot: Optional[dict[str, Any]] = None
        self.current_stage = "unknown"
        self.stage_started_sec: Optional[float] = None
        self.stage_samples: list[dict[str, Any]] = []
        self.completed_stages: list[dict[str, Any]] = []
        self.last_snapshot: Optional[dict[str, Any]] = None

    @staticmethod
    def sample_from_odom(msg: Odometry, fallback_sec: Optional[float] = None) -> OdomSample:
        pose_cov = msg.pose.covariance
        return OdomSample(
            x=float(msg.pose.pose.position.x),
            y=float(msg.pose.pose.position.y),
            yaw=yaw_from_quat(
                msg.pose.pose.orientation.x,
                msg.pose.pose.orientation.y,
                msg.pose.pose.orientation.z,
                msg.pose.pose.orientation.w,
            ),
            stamp_sec=msg_stamp_sec(msg, fallback_sec),
            vx=float(msg.twist.twist.linear.x),
            vy=float(msg.twist.twist.linear.y),
            wz=float(msg.twist.twist.angular.z),
            frame_id=str(msg.header.frame_id),
            child_frame_id=str(msg.child_frame_id),
            covariance_xx=float(pose_cov[0]),
            covariance_yy=float(pose_cov[7]),
            covariance_yaw=float(pose_cov[35]),
        )

    @staticmethod
    def sample_from_tf(msg: TransformStamped) -> tuple[float, float, float]:
        return (
            float(msg.transform.translation.x),
            float(msg.transform.translation.y),
            yaw_from_quat(
                msg.transform.rotation.x,
                msg.transform.rotation.y,
                msg.transform.rotation.z,
                msg.transform.rotation.w,
            ),
        )

    def update_stamp(self, stamp_sec: float) -> None:
        self.latest_stamp_sec = stamp_sec if self.latest_stamp_sec is None else max(self.latest_stamp_sec, stamp_sec)

    def update_local(self, msg: Odometry, fallback_sec: Optional[float] = None) -> None:
        self.local = self.sample_from_odom(msg, fallback_sec)
        self.update_stamp(self.local.stamp_sec)

    def update_global(self, msg: Odometry, fallback_sec: Optional[float] = None) -> None:
        self.global_odom = self.sample_from_odom(msg, fallback_sec)
        self.update_stamp(self.global_odom.stamp_sec)

    def update_odometry_gps(self, msg: Odometry, fallback_sec: Optional[float] = None) -> None:
        self.odometry_gps = self.sample_from_odom(msg, fallback_sec)
        self.update_stamp(self.odometry_gps.stamp_sec)

    def update_odometry_gps_map(self, msg: Odometry, fallback_sec: Optional[float] = None) -> None:
        self.odometry_gps_map = self.sample_from_odom(msg, fallback_sec)
        self.update_stamp(self.odometry_gps_map.stamp_sec)

    def update_gps_fix(self, msg: NavSatFix, fallback_sec: Optional[float] = None) -> None:
        sample = self.projector.project(msg, fallback_sec)
        if sample is not None:
            self.gps_fix = sample
            self.update_stamp(sample.stamp_sec)

    def update_heading(self, msg: Imu, fallback_sec: Optional[float] = None) -> None:
        self.heading_yaw = yaw_from_quat(
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w,
        )
        self.update_stamp(msg_stamp_sec(msg, fallback_sec))

    def update_tf(self, msg: TFMessage, fallback_sec: Optional[float] = None) -> None:
        for transform in msg.transforms:
            if transform.header.frame_id == "map" and transform.child_frame_id == "odom":
                self.map_to_odom = self.sample_from_tf(transform)
                self.update_stamp(msg_stamp_sec(transform, fallback_sec))

    def classify_stage(self) -> str:
        if self.local is None:
            return "unknown"
        local_speed = math.hypot(self.local.vx, self.local.vy)
        if local_speed < 0.05 and abs(self.local.wz) < 0.05:
            return "stationary"
        if local_speed > 0.15 and abs(self.local.wz) < 0.15:
            return "forward"
        return "transition"

    @staticmethod
    def avg(values: list[float]) -> Optional[float]:
        if not values:
            return None
        return sum(values) / float(len(values))

    @staticmethod
    def avg_abs(values: list[float]) -> Optional[float]:
        if not values:
            return None
        return sum(abs(v) for v in values) / float(len(values))

    def _step_from_previous(self, key_x: str, key_y: str) -> tuple[float, Optional[float]]:
        if self.previous_snapshot is None or self.previous_snapshot.get(key_x) is None:
            return 0.0, None
        current = self.last_snapshot
        if current is None or current.get(key_x) is None:
            return 0.0, None
        dx = float(current[key_x]) - float(self.previous_snapshot[key_x])
        dy = float(current[key_y]) - float(self.previous_snapshot[key_y])
        distance = math.hypot(dx, dy)
        heading = math.atan2(dy, dx) if distance > 1e-6 else None
        return distance, heading

    def build_snapshot(self, stamp_sec: Optional[float] = None) -> Optional[dict[str, Any]]:
        if not self.local or not self.global_odom or not self.odometry_gps or not self.gps_fix:
            return None

        snapshot: dict[str, Any] = {
            "stamp_sec": float(stamp_sec if stamp_sec is not None else self.latest_stamp_sec or self.local.stamp_sec),
            "stage": self.classify_stage(),
            "local_x": self.local.x,
            "local_y": self.local.y,
            "global_x": self.global_odom.x,
            "global_y": self.global_odom.y,
            "odometry_gps_x": self.odometry_gps.x,
            "odometry_gps_y": self.odometry_gps.y,
            "odometry_gps_map_x": self.odometry_gps_map.x if self.odometry_gps_map else None,
            "odometry_gps_map_y": self.odometry_gps_map.y if self.odometry_gps_map else None,
            "gps_x": self.gps_fix.x,
            "gps_y": self.gps_fix.y,
            "map_odom_x": self.map_to_odom[0] if self.map_to_odom else None,
            "map_odom_y": self.map_to_odom[1] if self.map_to_odom else None,
            "map_odom_yaw_deg": deg(self.map_to_odom[2]) if self.map_to_odom else None,
            "local_global_dx": self.global_odom.x - self.local.x,
            "local_global_dy": self.global_odom.y - self.local.y,
            "local_odometry_gps_dx": self.odometry_gps.x - self.local.x,
            "local_odometry_gps_dy": self.odometry_gps.y - self.local.y,
            "odometry_gps_frame_id": self.odometry_gps.frame_id,
            "odometry_gps_child_frame_id": self.odometry_gps.child_frame_id,
            "odometry_gps_covariance_xx": self.odometry_gps.covariance_xx,
            "odometry_gps_covariance_yy": self.odometry_gps.covariance_yy,
            "odometry_gps_covariance_yaw": self.odometry_gps.covariance_yaw,
            "odometry_gps_map_frame_id": self.odometry_gps_map.frame_id if self.odometry_gps_map else None,
            "odometry_gps_map_child_frame_id": self.odometry_gps_map.child_frame_id if self.odometry_gps_map else None,
            "local_twist_vx": self.local.vx,
            "local_twist_vy": self.local.vy,
            "local_twist_wz": self.local.wz,
            "gps_fix_frame_id": self.gps_fix.frame_id,
            "gps_fix_status": self.gps_fix.status,
        }

        if self.heading_yaw is not None:
            snapshot["heading_local_dyaw_deg"] = deg(wrap_to_pi(self.heading_yaw - self.local.yaw))
            snapshot["heading_global_dyaw_deg"] = deg(wrap_to_pi(self.heading_yaw - self.global_odom.yaw))
        else:
            snapshot["heading_local_dyaw_deg"] = None
            snapshot["heading_global_dyaw_deg"] = None

        previous = self.previous_snapshot
        if previous is None:
            snapshot.update({
                "local_step_m": 0.0,
                "global_step_m": 0.0,
                "odometry_gps_step_m": 0.0,
                "odometry_gps_map_step_m": 0.0,
                "gps_step_m": 0.0,
                "map_odom_step_x": None,
                "map_odom_step_y": None,
                "map_odom_step_yaw_deg": None,
                "local_motion_heading_deg": None,
                "global_motion_heading_deg": None,
                "odometry_gps_motion_heading_deg": None,
                "odometry_gps_map_motion_heading_deg": None,
                "gps_motion_heading_deg": None,
            })
            return snapshot

        def step(prefix: str, x_key: str, y_key: str) -> None:
            dx = float(snapshot[x_key]) - float(previous[x_key])
            dy = float(snapshot[y_key]) - float(previous[y_key])
            distance = math.hypot(dx, dy)
            snapshot[f"{prefix}_step_m"] = distance
            snapshot[f"{prefix}_motion_heading_deg"] = deg(math.atan2(dy, dx)) if distance > 1e-6 else None

        step("local", "local_x", "local_y")
        step("global", "global_x", "global_y")
        step("odometry_gps", "odometry_gps_x", "odometry_gps_y")
        if snapshot.get("odometry_gps_map_x") is not None and snapshot.get("odometry_gps_map_y") is not None:
            step("odometry_gps_map", "odometry_gps_map_x", "odometry_gps_map_y")
        else:
            snapshot["odometry_gps_map_step_m"] = 0.0
            snapshot["odometry_gps_map_motion_heading_deg"] = None
        step("gps", "gps_x", "gps_y")

        if (
            snapshot.get("map_odom_x") is not None and
            previous.get("map_odom_x") is not None and
            snapshot.get("map_odom_yaw_deg") is not None and
            previous.get("map_odom_yaw_deg") is not None
        ):
            snapshot["map_odom_step_x"] = float(snapshot["map_odom_x"]) - float(previous["map_odom_x"])
            snapshot["map_odom_step_y"] = float(snapshot["map_odom_y"]) - float(previous["map_odom_y"])
            snapshot["map_odom_step_yaw_deg"] = deg(
                wrap_to_pi(math.radians(float(snapshot["map_odom_yaw_deg"]) - float(previous["map_odom_yaw_deg"])))
            )
        else:
            snapshot["map_odom_step_x"] = None
            snapshot["map_odom_step_y"] = None
            snapshot["map_odom_step_yaw_deg"] = None

        return snapshot

    def summarize_stage(self, stage_name: str, samples: list[dict[str, Any]]) -> dict[str, Any]:
        summary: dict[str, Any] = {
            "stage": stage_name,
            "sample_count": len(samples),
        }

        def collect(key: str) -> list[float]:
            return [float(s[key]) for s in samples if s.get(key) is not None]

        summary["avg_heading_global_dyaw_deg"] = self.avg(collect("heading_global_dyaw_deg"))
        summary["avg_heading_local_dyaw_deg"] = self.avg(collect("heading_local_dyaw_deg"))
        summary["heading_global_dyaw_deg"] = summary["avg_heading_global_dyaw_deg"]
        summary["avg_local_step_m"] = self.avg(collect("local_step_m"))
        summary["avg_global_step_m"] = self.avg(collect("global_step_m"))
        summary["avg_odometry_gps_step_abs_xy"] = self.avg(collect("odometry_gps_step_m"))
        summary["avg_odometry_gps_map_step_abs_xy"] = self.avg(collect("odometry_gps_map_step_m"))
        summary["avg_gps_step_m"] = self.avg(collect("gps_step_m"))
        summary["avg_map_odom_step_abs_xy"] = self.avg_abs(
            [
                math.hypot(float(s["map_odom_step_x"]), float(s["map_odom_step_y"]))
                for s in samples
                if s.get("map_odom_step_x") is not None and s.get("map_odom_step_y") is not None
            ]
        )
        summary["local_twist_mean_vx"] = self.avg(collect("local_twist_vx"))
        summary["local_twist_mean_vy"] = self.avg(collect("local_twist_vy"))
        summary["local_twist_mean_wz"] = self.avg(collect("local_twist_wz"))
        summary["local_twist_abs_mean_vx"] = self.avg_abs(collect("local_twist_vx"))
        summary["local_twist_abs_mean_vy"] = self.avg_abs(collect("local_twist_vy"))
        summary["local_twist_abs_mean_wz"] = self.avg_abs(collect("local_twist_wz"))

        first = samples[0]
        last = samples[-1]

        def total(x_key: str, y_key: str) -> float:
            return math.hypot(
                float(last[x_key]) - float(first[x_key]),
                float(last[y_key]) - float(first[y_key]),
            )

        if first.get("map_odom_x") is not None and last.get("map_odom_x") is not None:
            summary["total_map_odom_drift_m"] = total("map_odom_x", "map_odom_y")
        else:
            summary["total_map_odom_drift_m"] = None

        summary["total_global_drift_m"] = total("global_x", "global_y")
        summary["total_gps_drift_m"] = total("gps_x", "gps_y")
        summary["total_odometry_gps_drift_m"] = total("odometry_gps_x", "odometry_gps_y")
        if first.get("odometry_gps_map_x") is not None and last.get("odometry_gps_map_x") is not None:
            summary["total_odometry_gps_map_drift_m"] = total("odometry_gps_map_x", "odometry_gps_map_y")
        else:
            summary["total_odometry_gps_map_drift_m"] = None
        summary["total_local_drift_m"] = total("local_x", "local_y")

        for key in (
            "odometry_gps_frame_id",
            "odometry_gps_child_frame_id",
            "odometry_gps_covariance_xx",
            "odometry_gps_covariance_yy",
            "odometry_gps_covariance_yaw",
            "odometry_gps_map_frame_id",
            "odometry_gps_map_child_frame_id",
        ):
            summary[key] = last.get(key)

        return summary

    def finalize_stage(self, next_stage: str) -> None:
        if self.current_stage in ("unknown", "transition"):
            self.stage_samples.clear()
            self.current_stage = next_stage
            self.stage_started_sec = self.last_snapshot["stamp_sec"] if self.last_snapshot else None
            return

        if self.stage_started_sec is None or self.last_snapshot is None:
            self.stage_samples.clear()
            self.current_stage = next_stage
            self.stage_started_sec = self.last_snapshot["stamp_sec"] if self.last_snapshot else None
            return

        duration = float(self.last_snapshot["stamp_sec"]) - self.stage_started_sec
        if duration >= self.min_stage_duration and self.stage_samples:
            summary = self.summarize_stage(self.current_stage, self.stage_samples)
            summary["duration_sec"] = duration
            self.completed_stages.append(summary)

        self.stage_samples.clear()
        self.current_stage = next_stage
        self.stage_started_sec = self.last_snapshot["stamp_sec"]

    def capture_snapshot(self, stamp_sec: Optional[float] = None) -> Optional[dict[str, Any]]:
        snapshot = self.build_snapshot(stamp_sec)
        if snapshot is None:
            return None

        self.last_snapshot = snapshot
        next_stage = str(snapshot["stage"])
        if self.current_stage == "unknown":
            self.current_stage = next_stage
            self.stage_started_sec = float(snapshot["stamp_sec"])
        elif next_stage != self.current_stage:
            self.finalize_stage(next_stage)

        if next_stage in ("stationary", "forward"):
            self.stage_samples.append(snapshot)
        self.previous_snapshot = snapshot
        return snapshot

    def selected_stage_summary(self, stage_name: str) -> Optional[dict[str, Any]]:
        stages = [s for s in self.completed_stages if s.get("stage") == stage_name]
        if not stages:
            return None
        if len(stages) == 1:
            return stages[0]

        def avg(key: str) -> Optional[float]:
            values = [float(s[key]) for s in stages if s.get(key) is not None]
            return sum(values) / len(values) if values else None

        merged = dict(stages[-1])
        numeric_keys = sorted({key for stage in stages for key, value in stage.items() if isinstance(value, (int, float))})
        for key in numeric_keys:
            merged[key] = avg(key)
        merged["stage"] = stage_name
        merged["sample_count"] = sum(int(s.get("sample_count", 0)) for s in stages)
        merged["duration_sec"] = sum(float(s.get("duration_sec", 0.0)) for s in stages)
        return merged

    @staticmethod
    def derive_conclusion(summary: Optional[dict[str, Any]]) -> str:
        if not summary:
            return "insufficient_data"
        total_gps = summary.get("total_gps_drift_m")
        total_odom_gps = summary.get("total_odometry_gps_drift_m")
        total_global = summary.get("total_global_drift_m")
        total_map = summary.get("total_map_odom_drift_m")
        if total_gps is not None and total_odom_gps is not None:
            if float(total_gps) < 0.05 and float(total_odom_gps) > 0.5:
                return "navsat_transform_generated_odometry_drifting"
        if total_odom_gps is not None and total_global is not None:
            if float(total_odom_gps) < 0.05 and float(total_global) > 0.5:
                return "ekf_global_fusion_drifting"
        max_global = max(float(total_global or 0.0), float(total_map or 0.0), float(total_odom_gps or 0.0))
        if max_global <= 0.05:
            return "no_significant_stationary_drift_detected"
        return "comparison_required"

    def finalize(self, selected_segment: str) -> dict[str, Any]:
        if self.last_snapshot is not None:
            self.finalize_stage("unknown")
        selected_summary = self.selected_stage_summary(selected_segment)
        conclusion = self.derive_conclusion(selected_summary)
        report: dict[str, Any] = {
            "run_name": self.run_name,
            "run_label": self.run_name,
            "diag_mode": self.diag_mode,
            "heading_yaw_offset_deg": self.heading_yaw_offset_deg,
            "navsat_odom_source": self.navsat_odom_source,
            "gps_pose_source": self.gps_pose_source,
            "map_odom_mode": self.map_odom_mode,
            "segment": selected_segment,
            "completed_stages": self.completed_stages,
            "selected_summary": selected_summary,
            "conclusion": conclusion,
            "conclusions": [conclusion],
            "latest_snapshot": self.last_snapshot,
        }
        if selected_summary:
            report.update(selected_summary)
        return report


def infer_metadata(run_name: str) -> tuple[str, Optional[float], str, str, str]:
    lowered = run_name.lower()
    if "local_vel" in lowered or "plus_local_vel" in lowered:
        diag_mode = "gps_xy_plus_local_vel"
    elif "heading" in lowered and "heading_enu" not in lowered:
        diag_mode = "gps_xy_plus_heading"
    else:
        diag_mode = "gps_xy_only"

    navsat_odom_source = "global" if "navsat_global" in lowered or "global_odom" in lowered else "local"
    gps_pose_source = "gps_map" if "gps_map" in lowered else "navsat_local"
    map_odom_mode = "static_identity" if "static_identity" in lowered else "dynamic_ekf"

    offset = None
    match = re.search(r"offset(-?\d+(?:\.\d+)?)", lowered)
    if match:
        offset = float(match.group(1))
    return diag_mode, offset, navsat_odom_source, gps_pose_source, map_odom_mode


def write_report(path: Optional[str], report: dict[str, Any]) -> None:
    if not path:
        return
    report_path = Path(path).expanduser()
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def analyze_bag(
    bag_path: str,
    run_name: str,
    diag_mode: str,
    heading_yaw_offset_deg: Optional[float],
    navsat_odom_source: str,
    gps_pose_source: str,
    map_odom_mode: str,
    min_stage_duration: float,
    selected_segment: str,
) -> dict[str, Any]:
    from rclpy.serialization import deserialize_message
    import rosbag2_py
    from rosidl_runtime_py.utilities import get_message

    accumulator = DriftAccumulator(
        run_name=run_name,
        diag_mode=diag_mode,
        heading_yaw_offset_deg=heading_yaw_offset_deg,
        navsat_odom_source=navsat_odom_source,
        gps_pose_source=gps_pose_source,
        map_odom_mode=map_odom_mode,
        min_stage_duration=min_stage_duration,
    )

    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(
        uri=str(Path(bag_path).expanduser()),
        storage_id=rosbag2_py.get_default_storage_id(),
    )
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr",
    )
    reader.open(storage_options, converter_options)
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    message_types = {topic: get_message(type_name) for topic, type_name in topic_types.items()}

    next_capture_sec: Optional[float] = None
    while reader.has_next():
        topic, data, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        fallback_sec = float(timestamp_ns) * 1e-9
        msg = deserialize_message(data, message_types[topic])
        if topic == "/odometry/local":
            accumulator.update_local(msg, fallback_sec)
        elif topic == "/odometry/global":
            accumulator.update_global(msg, fallback_sec)
        elif topic == "/odometry/gps":
            accumulator.update_odometry_gps(msg, fallback_sec)
        elif topic == "/odometry/gps_map":
            accumulator.update_odometry_gps_map(msg, fallback_sec)
        elif topic == "/gps/fix":
            accumulator.update_gps_fix(msg, fallback_sec)
        elif topic == "/gps/heading_imu":
            accumulator.update_heading(msg, fallback_sec)
        elif topic == "/tf":
            accumulator.update_tf(msg, fallback_sec)
        else:
            continue

        current_sec = accumulator.latest_stamp_sec or fallback_sec
        if next_capture_sec is None:
            next_capture_sec = math.floor(current_sec) + 1.0
        while next_capture_sec is not None and current_sec >= next_capture_sec:
            accumulator.capture_snapshot(next_capture_sec)
            next_capture_sec += 1.0

    report = accumulator.finalize(selected_segment)
    report["bag"] = str(Path(bag_path).expanduser())
    report["available_topics"] = sorted(topic_types)
    return report


class OnlineAnalyzer(Node):
    def __init__(self, accumulator: DriftAccumulator, selected_segment: str, report_path: Optional[str]) -> None:
        super().__init__("analyze_global_drift")
        self.accumulator = accumulator
        self.selected_segment = selected_segment
        self.report_path = report_path
        self.create_subscription(Odometry, "/odometry/local", self.local_cb, 10)
        self.create_subscription(Odometry, "/odometry/global", self.global_cb, 10)
        self.create_subscription(Odometry, "/odometry/gps", self.odometry_gps_cb, 10)
        self.create_subscription(Odometry, "/odometry/gps_map", self.odometry_gps_map_cb, 10)
        self.create_subscription(NavSatFix, "/gps/fix", self.gps_fix_cb, 10)
        self.create_subscription(Imu, "/gps/heading_imu", self.heading_cb, 10)
        self.create_subscription(TFMessage, "/tf", self.tf_cb, 50)
        self.create_timer(1.0, self.report_timer)

    def local_cb(self, msg: Odometry) -> None:
        self.accumulator.update_local(msg)

    def global_cb(self, msg: Odometry) -> None:
        self.accumulator.update_global(msg)

    def odometry_gps_cb(self, msg: Odometry) -> None:
        self.accumulator.update_odometry_gps(msg)

    def odometry_gps_map_cb(self, msg: Odometry) -> None:
        self.accumulator.update_odometry_gps_map(msg)

    def gps_fix_cb(self, msg: NavSatFix) -> None:
        self.accumulator.update_gps_fix(msg)

    def heading_cb(self, msg: Imu) -> None:
        self.accumulator.update_heading(msg)

    def tf_cb(self, msg: TFMessage) -> None:
        self.accumulator.update_tf(msg)

    def report_timer(self) -> None:
        snapshot = self.accumulator.capture_snapshot()
        if snapshot is None:
            self.get_logger().warn("Waiting for /gps/fix /odometry/local /odometry/global /odometry/gps")
            return
        self.get_logger().info(
            "drift_diag "
            f"stage={snapshot['stage']} "
            f"gps_step={snapshot['gps_step_m']:.3f} "
            f"odometry_gps_step={snapshot['odometry_gps_step_m']:.3f} "
            f"global_step={snapshot['global_step_m']:.3f} "
            f"map_odom_step=({fmt(snapshot.get('map_odom_step_x'))},{fmt(snapshot.get('map_odom_step_y'))})"
        )

    def finalize(self) -> dict[str, Any]:
        report = self.accumulator.finalize(self.selected_segment)
        write_report(self.report_path, report)
        self.get_logger().info(f"conclusion {report['conclusion']}")
        return report


def main() -> None:
    parser = argparse.ArgumentParser(description="Analyze slow drift in the GNSS global chain.")
    parser.add_argument("--bag", default="", help="Optional rosbag path for offline analysis.")
    parser.add_argument("--segment", default="stationary", choices=["stationary", "forward"])
    parser.add_argument("--report-json", default="", help="Optional path to write a JSON summary report.")
    parser.add_argument("--min-stage-duration", type=float, default=5.0)
    parser.add_argument("--run-label", default="")
    parser.add_argument("--diag-mode", default="")
    parser.add_argument("--heading-yaw-offset-deg", type=float, default=None)
    parser.add_argument("--navsat-odom-source", default="")
    parser.add_argument("--gps-pose-source", default="")
    parser.add_argument("--map-odom-mode", default="")
    args = parser.parse_args()

    inferred_name = args.run_label or (Path(args.bag).expanduser().name if args.bag else "online")
    inferred_diag_mode, inferred_offset, inferred_navsat_source, inferred_gps_pose_source, inferred_map_odom_mode = infer_metadata(inferred_name)
    diag_mode = args.diag_mode or inferred_diag_mode
    heading_yaw_offset_deg = args.heading_yaw_offset_deg if args.heading_yaw_offset_deg is not None else inferred_offset
    navsat_odom_source = args.navsat_odom_source or inferred_navsat_source
    gps_pose_source = args.gps_pose_source or inferred_gps_pose_source
    map_odom_mode = args.map_odom_mode or inferred_map_odom_mode

    if args.bag:
        report = analyze_bag(
            bag_path=args.bag,
            run_name=inferred_name,
            diag_mode=diag_mode,
            heading_yaw_offset_deg=heading_yaw_offset_deg,
            navsat_odom_source=navsat_odom_source,
            gps_pose_source=gps_pose_source,
            map_odom_mode=map_odom_mode,
            min_stage_duration=args.min_stage_duration,
            selected_segment=args.segment,
        )
        write_report(args.report_json or None, report)
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return

    accumulator = DriftAccumulator(
        run_name=inferred_name,
        diag_mode=diag_mode,
        heading_yaw_offset_deg=heading_yaw_offset_deg,
        navsat_odom_source=navsat_odom_source,
        gps_pose_source=gps_pose_source,
        map_odom_mode=map_odom_mode,
        min_stage_duration=args.min_stage_duration,
    )
    rclpy.init(args=None)
    node = OnlineAnalyzer(accumulator, args.segment, args.report_json or None)

    def handle_signal(signum, frame):  # type: ignore[no-untyped-def]
        del signum, frame
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, handle_signal)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.finalize()
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
