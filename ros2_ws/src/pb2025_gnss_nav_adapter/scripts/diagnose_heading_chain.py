#!/usr/bin/env python3

import argparse
import json
import math
import signal
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64
from tf2_msgs.msg import TFMessage


def wrap_to_pi(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def yaw_from_quat(z: float, w: float) -> float:
    return math.atan2(2.0 * w * z, 1.0 - 2.0 * z * z)


def deg(value_rad: float) -> float:
    return math.degrees(value_rad)


def now_sec_from_msg(sec: int, nanosec: int) -> float:
    return float(sec) + float(nanosec) * 1e-9


def fmt(value: Optional[float], precision: int = 1) -> str:
    if value is None:
        return "na"
    return f"{value:.{precision}f}"


def wrap_deg(angle_deg: float) -> float:
    while angle_deg > 180.0:
        angle_deg -= 360.0
    while angle_deg < -180.0:
        angle_deg += 360.0
    return angle_deg


@dataclass
class OdomSample:
    x: float
    y: float
    yaw: float
    stamp_sec: float
    vx: float
    vy: float
    wz: float


@dataclass
class MotionDelta:
    distance: float
    heading: Optional[float]


class HeadingChainDiagnoser(Node):
    def __init__(
        self,
        report_path: Optional[str],
        min_stage_duration: float,
        reference_heading_deg: Optional[float],
    ) -> None:
        super().__init__("diagnose_heading_chain")

        self.report_path = Path(report_path).expanduser() if report_path else None
        self.min_stage_duration = min_stage_duration
        self.reference_heading_deg = reference_heading_deg
        self.reference_yaw_deg = (
            wrap_deg(90.0 - reference_heading_deg)
            if reference_heading_deg is not None
            else None
        )

        self.local: Optional[OdomSample] = None
        self.global_odom: Optional[OdomSample] = None
        self.gps_odom: Optional[OdomSample] = None
        self.prev_local: Optional[OdomSample] = None
        self.prev_gps: Optional[OdomSample] = None
        self.prev_global: Optional[OdomSample] = None

        self.heading_imu_yaw: Optional[float] = None
        self.heading_deg_raw: Optional[float] = None
        self.course_deg_raw: Optional[float] = None
        self.gps_vel_mps: Optional[float] = None
        self.map_to_odom: Optional[tuple[float, float, float]] = None
        self.prev_map_to_odom: Optional[tuple[float, float, float]] = None

        self.fix_quality: Optional[int] = None
        self.ths_status: Optional[str] = None
        self.ths_heading_deg: Optional[float] = None

        self.current_stage = "unknown"
        self.stage_started_sec: Optional[float] = None
        self.stage_samples: list[dict[str, Any]] = []
        self.completed_stages: list[dict[str, Any]] = []
        self.last_report_snapshot: Optional[dict[str, Any]] = None

        self.create_subscription(Odometry, "/odometry/local", self.local_cb, 10)
        self.create_subscription(Odometry, "/odometry/global", self.global_cb, 10)
        self.create_subscription(Odometry, "/odometry/gps", self.gps_cb, 10)
        self.create_subscription(Imu, "/gps/heading_imu", self.heading_imu_cb, 10)
        self.create_subscription(Float64, "/gps/heading_deg", self.heading_deg_cb, 10)
        self.create_subscription(Float64, "/gps/course_deg", self.course_cb, 10)
        self.create_subscription(TwistStamped, "/gps/vel", self.gps_vel_cb, 10)
        self.create_subscription(DiagnosticArray, "/gps/diag", self.diag_cb, 10)
        self.create_subscription(TFMessage, "/tf", self.tf_cb, 50)

        self.create_timer(1.0, self.report)

    @staticmethod
    def sample_from_odom(msg: Odometry) -> OdomSample:
        return OdomSample(
            x=msg.pose.pose.position.x,
            y=msg.pose.pose.position.y,
            yaw=yaw_from_quat(msg.pose.pose.orientation.z, msg.pose.pose.orientation.w),
            stamp_sec=now_sec_from_msg(msg.header.stamp.sec, msg.header.stamp.nanosec),
            vx=msg.twist.twist.linear.x,
            vy=msg.twist.twist.linear.y,
            wz=msg.twist.twist.angular.z,
        )

    @staticmethod
    def sample_from_tf(msg: TransformStamped) -> tuple[float, float, float]:
        return (
            msg.transform.translation.x,
            msg.transform.translation.y,
            yaw_from_quat(msg.transform.rotation.z, msg.transform.rotation.w),
        )

    @staticmethod
    def delta_from_samples(current: Optional[OdomSample], previous: Optional[OdomSample]) -> MotionDelta:
        if current is None or previous is None:
            return MotionDelta(0.0, None)
        dx = current.x - previous.x
        dy = current.y - previous.y
        distance = math.hypot(dx, dy)
        heading = math.atan2(dy, dx) if distance > 1e-6 else None
        return MotionDelta(distance, heading)

    def local_cb(self, msg: Odometry) -> None:
        self.prev_local = self.local
        self.local = self.sample_from_odom(msg)

    def global_cb(self, msg: Odometry) -> None:
        self.prev_global = self.global_odom
        self.global_odom = self.sample_from_odom(msg)

    def gps_cb(self, msg: Odometry) -> None:
        self.prev_gps = self.gps_odom
        self.gps_odom = self.sample_from_odom(msg)

    def heading_imu_cb(self, msg: Imu) -> None:
        self.heading_imu_yaw = yaw_from_quat(msg.orientation.z, msg.orientation.w)

    def heading_deg_cb(self, msg: Float64) -> None:
        self.heading_deg_raw = float(msg.data)

    def course_cb(self, msg: Float64) -> None:
        self.course_deg_raw = float(msg.data)

    def gps_vel_cb(self, msg: TwistStamped) -> None:
        self.gps_vel_mps = float(msg.twist.linear.x)

    def diag_cb(self, msg: DiagnosticArray) -> None:
        for status in msg.status:
            for kv in status.values:
                if kv.key == "fix_quality":
                    try:
                        self.fix_quality = int(kv.value)
                    except ValueError:
                        pass
                elif kv.key == "ths_status":
                    self.ths_status = kv.value
                elif kv.key == "ths_heading_deg":
                    try:
                        self.ths_heading_deg = float(kv.value)
                    except ValueError:
                        pass

    def tf_cb(self, msg: TFMessage) -> None:
        for transform in msg.transforms:
            if transform.header.frame_id == "map" and transform.child_frame_id == "odom":
                self.map_to_odom = self.sample_from_tf(transform)

    def classify_stage(self) -> str:
        if self.local is None:
            return "unknown"

        local_speed = math.hypot(self.local.vx, self.local.vy)
        gps_speed = abs(self.gps_vel_mps) if self.gps_vel_mps is not None else 0.0
        wz = abs(self.local.wz)

        if local_speed < 0.05 and gps_speed < 0.10 and wz < 0.05:
            return "stationary"

        if local_speed > 0.15 and gps_speed > 0.10 and wz < 0.15:
            return "forward"

        return "transition"

    def build_snapshot(self) -> Optional[dict[str, Any]]:
        if self.local is None or self.global_odom is None or self.gps_odom is None or self.heading_imu_yaw is None:
            return None

        local_delta = self.delta_from_samples(self.local, self.prev_local)
        global_delta = self.delta_from_samples(self.global_odom, self.prev_global)
        gps_delta = self.delta_from_samples(self.gps_odom, self.prev_gps)

        map_dx = None
        map_dy = None
        map_dyaw_deg = None
        map_odom_yaw_deg = None
        if self.map_to_odom is not None:
            map_odom_yaw_deg = deg(self.map_to_odom[2])
            if self.prev_map_to_odom is not None:
                map_dx = self.map_to_odom[0] - self.prev_map_to_odom[0]
                map_dy = self.map_to_odom[1] - self.prev_map_to_odom[1]
                map_dyaw_deg = deg(wrap_to_pi(self.map_to_odom[2] - self.prev_map_to_odom[2]))

        heading_local_dyaw = wrap_to_pi(self.heading_imu_yaw - self.local.yaw)
        heading_global_dyaw = wrap_to_pi(self.heading_imu_yaw - self.global_odom.yaw)
        global_local_dyaw = wrap_to_pi(self.global_odom.yaw - self.local.yaw)

        heading_vs_local_motion_deg = None
        if local_delta.heading is not None and local_delta.distance > 0.05:
            heading_vs_local_motion_deg = deg(wrap_to_pi(self.heading_imu_yaw - local_delta.heading))

        heading_vs_gps_motion_deg = None
        if gps_delta.heading is not None and gps_delta.distance > 0.05:
            heading_vs_gps_motion_deg = deg(wrap_to_pi(self.heading_imu_yaw - gps_delta.heading))

        heading_vs_global_motion_deg = None
        if global_delta.heading is not None and global_delta.distance > 0.05:
            heading_vs_global_motion_deg = deg(wrap_to_pi(self.heading_imu_yaw - global_delta.heading))

        ths_minus_course_deg = None
        if self.ths_heading_deg is not None and self.course_deg_raw is not None:
            ths_minus_course_deg = deg(
                wrap_to_pi(math.radians(self.ths_heading_deg - self.course_deg_raw))
            )

        snapshot = {
            "stamp_sec": self.local.stamp_sec,
            "stage": self.classify_stage(),
            "fix_quality": self.fix_quality,
            "ths_status": self.ths_status,
            "ths_heading_deg": self.ths_heading_deg,
            "gps_heading_deg_raw": self.heading_deg_raw,
            "course_deg_raw": self.course_deg_raw,
            "gps_vel_mps": self.gps_vel_mps,
            "local_yaw_deg": deg(self.local.yaw),
            "global_yaw_deg": deg(self.global_odom.yaw),
            "heading_imu_yaw_deg": deg(self.heading_imu_yaw),
            "global_local_dyaw_deg": deg(global_local_dyaw),
            "heading_local_dyaw_deg": deg(heading_local_dyaw),
            "heading_global_dyaw_deg": deg(heading_global_dyaw),
            "ths_minus_course_deg": ths_minus_course_deg,
            "local_step_m": local_delta.distance,
            "global_step_m": global_delta.distance,
            "gps_step_m": gps_delta.distance,
            "local_motion_heading_deg": deg(local_delta.heading) if local_delta.heading is not None else None,
            "global_motion_heading_deg": deg(global_delta.heading) if global_delta.heading is not None else None,
            "gps_motion_heading_deg": deg(gps_delta.heading) if gps_delta.heading is not None else None,
            "heading_vs_local_motion_deg": heading_vs_local_motion_deg,
            "heading_vs_global_motion_deg": heading_vs_global_motion_deg,
            "heading_vs_gps_motion_deg": heading_vs_gps_motion_deg,
            "map_odom_yaw_deg": map_odom_yaw_deg,
            "map_odom_step_x": map_dx,
            "map_odom_step_y": map_dy,
            "map_odom_step_yaw_deg": map_dyaw_deg,
        }
        return snapshot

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

    def summarize_samples(self, stage_name: str, samples: list[dict[str, Any]]) -> dict[str, Any]:
        summary: dict[str, Any] = {
            "stage": stage_name,
            "sample_count": len(samples),
        }

        def collect(key: str) -> list[float]:
            return [float(s[key]) for s in samples if s.get(key) is not None]

        summary["avg_heading_global_dyaw_deg"] = self.avg(collect("heading_global_dyaw_deg"))
        summary["avg_heading_local_dyaw_deg"] = self.avg(collect("heading_local_dyaw_deg"))
        summary["avg_global_local_dyaw_deg"] = self.avg(collect("global_local_dyaw_deg"))
        summary["avg_ths_minus_course_deg"] = self.avg(collect("ths_minus_course_deg"))
        summary["avg_heading_vs_local_motion_deg"] = self.avg(collect("heading_vs_local_motion_deg"))
        summary["avg_heading_vs_global_motion_deg"] = self.avg(collect("heading_vs_global_motion_deg"))
        summary["avg_heading_vs_gps_motion_deg"] = self.avg(collect("heading_vs_gps_motion_deg"))
        summary["avg_local_step_m"] = self.avg(collect("local_step_m"))
        summary["avg_global_step_m"] = self.avg(collect("global_step_m"))
        summary["avg_gps_step_m"] = self.avg(collect("gps_step_m"))
        summary["avg_gps_heading_deg_raw"] = self.avg(collect("gps_heading_deg_raw"))
        summary["avg_heading_imu_yaw_deg"] = self.avg(collect("heading_imu_yaw_deg"))
        summary["avg_map_odom_step_abs_xy"] = self.avg_abs(
            [
                math.hypot(float(s["map_odom_step_x"]), float(s["map_odom_step_y"]))
                for s in samples
                if s.get("map_odom_step_x") is not None and s.get("map_odom_step_y") is not None
            ]
        )
        summary["fix_quality_values"] = sorted({int(s["fix_quality"]) for s in samples if s.get("fix_quality") is not None})
        summary["ths_status_values"] = sorted({str(s["ths_status"]) for s in samples if s.get("ths_status")})

        if stage_name == "stationary" and self.reference_heading_deg is not None:
            avg_heading_raw = summary["avg_gps_heading_deg_raw"]
            avg_heading_imu = summary["avg_heading_imu_yaw_deg"]
            if avg_heading_raw is not None and avg_heading_imu is not None and self.reference_yaw_deg is not None:
                base_formula_yaw_deg = wrap_deg(90.0 - avg_heading_raw)
                inferred_current_offset_deg = wrap_deg(avg_heading_imu - base_formula_yaw_deg)
                suggested_heading_yaw_offset_deg = wrap_deg(self.reference_yaw_deg - base_formula_yaw_deg)
                summary["reference_heading_deg"] = self.reference_heading_deg
                summary["reference_yaw_deg"] = self.reference_yaw_deg
                summary["ths_minus_reference_heading_deg"] = wrap_deg(avg_heading_raw - self.reference_heading_deg)
                summary["heading_imu_minus_reference_yaw_deg"] = wrap_deg(avg_heading_imu - self.reference_yaw_deg)
                summary["inferred_current_offset_deg"] = inferred_current_offset_deg
                summary["suggested_heading_yaw_offset_deg"] = suggested_heading_yaw_offset_deg
                summary["offset_delta_deg"] = wrap_deg(
                    suggested_heading_yaw_offset_deg - inferred_current_offset_deg
                )
        return summary

    def finalize_stage(self, next_stage: str) -> None:
        if self.current_stage in ("unknown", "transition"):
            self.stage_samples.clear()
            self.current_stage = next_stage
            self.stage_started_sec = self.last_report_snapshot["stamp_sec"] if self.last_report_snapshot else None
            return

        if self.stage_started_sec is None or self.last_report_snapshot is None:
            self.stage_samples.clear()
            self.current_stage = next_stage
            self.stage_started_sec = self.last_report_snapshot["stamp_sec"] if self.last_report_snapshot else None
            return

        duration = self.last_report_snapshot["stamp_sec"] - self.stage_started_sec
        if duration >= self.min_stage_duration and self.stage_samples:
            summary = self.summarize_samples(self.current_stage, self.stage_samples)
            summary["duration_sec"] = duration
            self.completed_stages.append(summary)
            self.get_logger().info(
                f"stage_summary stage={self.current_stage} duration={duration:.1f}s "
                f"heading_global_dyaw={summary['avg_heading_global_dyaw_deg']:.1f} "
                f"heading_local_dyaw={summary['avg_heading_local_dyaw_deg']:.1f} "
                f"global_local_dyaw={summary['avg_global_local_dyaw_deg']:.1f}"
            )
            if summary.get("suggested_heading_yaw_offset_deg") is not None:
                self.get_logger().info(
                    "stage_calibration "
                    f"reference_heading={fmt(summary.get('reference_heading_deg'))} "
                    f"reference_yaw={fmt(summary.get('reference_yaw_deg'))} "
                    f"ths_minus_reference={fmt(summary.get('ths_minus_reference_heading_deg'))} "
                    f"heading_imu_minus_reference={fmt(summary.get('heading_imu_minus_reference_yaw_deg'))} "
                    f"inferred_current_offset={fmt(summary.get('inferred_current_offset_deg'))} "
                    f"suggested_heading_yaw_offset={fmt(summary.get('suggested_heading_yaw_offset_deg'))} "
                    f"offset_delta={fmt(summary.get('offset_delta_deg'))}"
                )

        self.stage_samples.clear()
        self.current_stage = next_stage
        self.stage_started_sec = self.last_report_snapshot["stamp_sec"]

    def derive_conclusions(self, stage_summaries: list[dict[str, Any]]) -> list[str]:
        conclusions: list[str] = []
        stationary = [s for s in stage_summaries if s["stage"] == "stationary"]
        forward = [s for s in stage_summaries if s["stage"] == "forward"]

        if stationary:
            avg_heading_global = self.avg(
                [s["avg_heading_global_dyaw_deg"] for s in stationary if s["avg_heading_global_dyaw_deg"] is not None]
            )
            avg_global_local = self.avg(
                [s["avg_global_local_dyaw_deg"] for s in stationary if s["avg_global_local_dyaw_deg"] is not None]
            )
            if avg_heading_global is not None and abs(avg_heading_global) < 10.0 and avg_global_local is not None and abs(avg_global_local) > 45.0:
                conclusions.append(
                    "A: global 朝向基本被 /gps/heading_imu 锁住，而不是跟随 local odom；问题主线偏向 heading 链。"
                )

        if forward:
            avg_ths_course = self.avg(
                [s["avg_ths_minus_course_deg"] for s in forward if s["avg_ths_minus_course_deg"] is not None]
            )
            avg_local_motion = self.avg(
                [s["avg_heading_vs_local_motion_deg"] for s in forward if s["avg_heading_vs_local_motion_deg"] is not None]
            )
            avg_global_motion = self.avg(
                [s["avg_heading_vs_global_motion_deg"] for s in forward if s["avg_heading_vs_global_motion_deg"] is not None]
            )
            avg_gps_motion = self.avg(
                [s["avg_heading_vs_gps_motion_deg"] for s in forward if s["avg_heading_vs_gps_motion_deg"] is not None]
            )
            if avg_local_motion is not None and (abs(abs(avg_local_motion) - 90.0) < 20.0 or abs(abs(avg_local_motion) - 180.0) < 20.0):
                conclusions.append(
                    "B: heading_imu 与 local 运动方向长期存在固定大角度偏差，gnss_heading_to_imu.py 的转换公式高度可疑。"
                )
            if avg_gps_motion is not None and (abs(abs(avg_gps_motion) - 90.0) < 20.0 or abs(abs(avg_gps_motion) - 180.0) < 20.0):
                conclusions.append(
                    "C: THS 原始 heading 与 GPS 运动方向也长期不一致，更像设备输出语义或安装朝向问题，而不只是滤波配置问题。"
                )
            if avg_ths_course is not None and abs(avg_ths_course) < 15.0:
                conclusions.append(
                    "E: THS 与 course 基本一致，UM982 原始 heading 语义大概率正常；问题更偏向 ROS 朝向链或 local/global 坐标系约定。"
                )
            if avg_global_motion is not None and abs(avg_global_motion) < 15.0:
                conclusions.append(
                    "F: global 运动方向和 heading_imu 基本一致，说明 global 链内部自洽；主要矛盾集中在 heading 链相对 local 的固定偏差。"
                )

        if stationary:
            avg_map_step = self.avg(
                [s["avg_map_odom_step_abs_xy"] for s in stationary if s["avg_map_odom_step_abs_xy"] is not None]
            )
            avg_gps_step = self.avg(
                [s["avg_gps_step_m"] for s in stationary if s["avg_gps_step_m"] is not None]
            )
            if avg_map_step is not None and avg_gps_step is not None and avg_map_step > 0.02 and avg_gps_step > 0.01:
                conclusions.append(
                    "D: 静止时 map->odom 位移仍和 GPS 步长同步，说明全局漂移仍部分受 GPS 位置输入推动。"
                )

        if not conclusions:
            conclusions.append("当前样本不足以锁定单一根因，需要按静止-直行-静止流程补完整测试。")

        if stationary and self.reference_heading_deg is not None:
            candidates = [
                s for s in stationary
                if s.get("suggested_heading_yaw_offset_deg") is not None
            ]
            if candidates:
                candidate = candidates[-1]
                conclusions.append(
                    "G: 基于人工参考方向，当前 heading_imu 相对真实车头仍有固定偏差；"
                    f"建议把 heading_yaw_offset_deg 调到 {candidate['suggested_heading_yaw_offset_deg']:.1f}° "
                    f"(相对当前估计偏移 {candidate['offset_delta_deg']:+.1f}°)。"
                )
        return conclusions

    def write_report(self, report: dict[str, Any]) -> None:
        if not self.report_path:
            return
        self.report_path.parent.mkdir(parents=True, exist_ok=True)
        self.report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        self.get_logger().info(f"report_written path={self.report_path}")

    def report(self) -> None:
        snapshot = self.build_snapshot()
        if snapshot is None:
            self.get_logger().warn(
                "Waiting for /odometry/local /odometry/global /odometry/gps /gps/heading_imu"
            )
            return

        self.last_report_snapshot = snapshot
        next_stage = snapshot["stage"]
        if self.current_stage == "unknown":
            self.current_stage = next_stage
            self.stage_started_sec = snapshot["stamp_sec"]
        elif next_stage != self.current_stage:
            self.finalize_stage(next_stage)

        if next_stage in ("stationary", "forward"):
            self.stage_samples.append(snapshot)

        self.get_logger().info(
            "heading_diag "
            f"stage={snapshot['stage']} "
            f"fixq={snapshot['fix_quality']} "
            f"ths={snapshot['ths_status']} "
            f"heading_raw={fmt(snapshot['gps_heading_deg_raw'])}"
        )
        self.get_logger().info(
            "heading_diag2 "
            f"local_yaw={fmt(snapshot['local_yaw_deg'])} "
            f"global_yaw={fmt(snapshot['global_yaw_deg'])} "
            f"heading_imu_yaw={fmt(snapshot['heading_imu_yaw_deg'])} "
            f"global_local_dyaw={fmt(snapshot['global_local_dyaw_deg'])} "
            f"heading_local_dyaw={fmt(snapshot['heading_local_dyaw_deg'])} "
            f"heading_global_dyaw={fmt(snapshot['heading_global_dyaw_deg'])}"
        )
        self.get_logger().info(
            "heading_diag3 "
            f"local_step={snapshot['local_step_m']:.3f} "
            f"global_step={snapshot['global_step_m']:.3f} "
            f"gps_step={snapshot['gps_step_m']:.3f} "
            f"local_motion_heading={fmt(snapshot['local_motion_heading_deg'])} "
            f"global_motion_heading={fmt(snapshot['global_motion_heading_deg'])} "
            f"gps_motion_heading={fmt(snapshot['gps_motion_heading_deg'])} "
            f"heading_vs_local_motion={fmt(snapshot['heading_vs_local_motion_deg'])} "
            f"heading_vs_global_motion={fmt(snapshot['heading_vs_global_motion_deg'])} "
            f"heading_vs_gps_motion={fmt(snapshot['heading_vs_gps_motion_deg'])}"
        )
        self.get_logger().info(
            "heading_diag5 "
            f"course_raw={fmt(snapshot['course_deg_raw'])} "
            f"ths_minus_course={fmt(snapshot['ths_minus_course_deg'])}"
        )
        if self.reference_heading_deg is not None and self.reference_yaw_deg is not None:
            if snapshot["gps_heading_deg_raw"] is not None:
                ths_minus_reference = wrap_deg(snapshot["gps_heading_deg_raw"] - self.reference_heading_deg)
            else:
                ths_minus_reference = None
            heading_imu_minus_reference = wrap_deg(
                snapshot["heading_imu_yaw_deg"] - self.reference_yaw_deg
            )
            self.get_logger().info(
                "heading_diag6 "
                f"reference_heading={fmt(self.reference_heading_deg)} "
                f"reference_yaw={fmt(self.reference_yaw_deg)} "
                f"ths_minus_reference={fmt(ths_minus_reference)} "
                f"heading_imu_minus_reference={fmt(heading_imu_minus_reference)}"
            )
        if snapshot["map_odom_step_x"] is not None:
            self.get_logger().info(
                "heading_diag4 "
                f"map_odom_yaw={fmt(snapshot['map_odom_yaw_deg'])} "
                f"map_odom_step=({fmt(snapshot['map_odom_step_x'], 3)},{fmt(snapshot['map_odom_step_y'], 3)},{fmt(snapshot['map_odom_step_yaw_deg'])})"
            )

        self.prev_map_to_odom = self.map_to_odom

    def finalize(self) -> dict[str, Any]:
        if self.last_report_snapshot is not None:
            self.finalize_stage("unknown")

        conclusions = self.derive_conclusions(self.completed_stages)
        report = {
            "completed_stages": self.completed_stages,
            "conclusions": conclusions,
            "latest_snapshot": self.last_report_snapshot,
        }
        self.write_report(report)
        for conclusion in conclusions:
            self.get_logger().info(f"conclusion {conclusion}")
        return report


def main() -> None:
    parser = argparse.ArgumentParser(description="Diagnose GNSS heading -> heading_imu -> ekf_global chain.")
    parser.add_argument("--report-json", default="", help="Optional path to write a JSON summary report.")
    parser.add_argument("--min-stage-duration", type=float, default=3.0, help="Minimum duration in seconds for a stage summary.")
    parser.add_argument(
        "--reference-heading-deg",
        type=float,
        default=None,
        help="Optional true vehicle nose heading in GNSS convention (0=N, 90=E, clockwise) for stationary calibration.",
    )
    args = parser.parse_args()

    rclpy.init(args=None)
    node = HeadingChainDiagnoser(
        report_path=args.report_json or None,
        min_stage_duration=args.min_stage_duration,
        reference_heading_deg=args.reference_heading_deg,
    )

    def handle_signal(signum, frame):  # type: ignore[no-untyped-def]
        del signum, frame
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, handle_signal)
    report: Optional[dict[str, Any]] = None
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        report = node.finalize()
    finally:
        if report is None:
            report = node.finalize()
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
