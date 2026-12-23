#!/usr/bin/env python3

import math
from collections import deque
from typing import Any

import pyproj
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


LARGE_VARIANCE = 1.0e6


def load_yaml(path: str) -> dict[str, Any]:
    with open(path, "r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    if "datum" not in data:
        raise ValueError("datum.yaml must contain top-level 'datum'")
    return data["datum"]


def yaw_from_quat(q: Quaternion) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class GpsFixToMapOdometry(Node):
    def __init__(self) -> None:
        super().__init__("gps_fix_to_map_odometry")

        default_datum_file = (
            get_package_share_directory("pb2025_gnss_nav_adapter") +
            "/config/datum.yaml"
        )
        self.declare_parameter("gps_fix_topic", "/gps/fix")
        self.declare_parameter("heading_topic", "/gps/heading_imu")
        self.declare_parameter("local_odom_topic", "/odometry/local")
        self.declare_parameter("output_topic", "/odometry/gps_map")
        self.declare_parameter("raw_output_topic", "/odometry/gps_map_raw")
        self.declare_parameter("status_topic", "/gps_map_filter/status")
        self.declare_parameter("base_frame_id", "base_footprint")
        self.declare_parameter("gps_frame_id", "gps_link")
        self.declare_parameter("map_frame_id", "map")
        self.declare_parameter("datum_file", default_datum_file)
        self.declare_parameter("tf_timeout_sec", 0.2)
        self.declare_parameter("warn_throttle_sec", 5.0)
        self.declare_parameter("wait_for_gps_tf_sec", 5.0)
        self.declare_parameter("enable_jump_filter", True)
        self.declare_parameter("max_gps_step_m", 0.25)
        self.declare_parameter("max_gps_age_ms", 500.0)
        self.declare_parameter("gps_step_margin_m", 0.10)
        self.declare_parameter("publish_raw_gps_map", True)
        self.declare_parameter("enable_startup_stability_gate", True)
        self.declare_parameter("startup_stable_sample_count", 12)
        self.declare_parameter("startup_stable_step_m", 0.20)
        self.declare_parameter("ready_error_threshold_m", 0.30)
        self.declare_parameter("min_xy_variance", 4.0)

        gps_fix_topic = str(self.get_parameter("gps_fix_topic").value)
        heading_topic = str(self.get_parameter("heading_topic").value)
        local_odom_topic = str(self.get_parameter("local_odom_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)
        raw_output_topic = str(self.get_parameter("raw_output_topic").value)
        status_topic = str(self.get_parameter("status_topic").value)
        self.base_frame_id = str(self.get_parameter("base_frame_id").value)
        self.gps_frame_id = str(self.get_parameter("gps_frame_id").value)
        self.map_frame_id = str(self.get_parameter("map_frame_id").value)
        datum_file = str(self.get_parameter("datum_file").value)
        self.tf_timeout = Duration(seconds=float(self.get_parameter("tf_timeout_sec").value))
        self.warn_throttle_sec = float(self.get_parameter("warn_throttle_sec").value)
        self.wait_for_gps_tf_sec = float(self.get_parameter("wait_for_gps_tf_sec").value)
        self.enable_jump_filter = bool(self.get_parameter("enable_jump_filter").value)
        self.max_gps_step_m = float(self.get_parameter("max_gps_step_m").value)
        self.max_gps_age_ms = float(self.get_parameter("max_gps_age_ms").value)
        self.gps_step_margin_m = float(self.get_parameter("gps_step_margin_m").value)
        self.publish_raw_gps_map = bool(self.get_parameter("publish_raw_gps_map").value)
        self.enable_startup_stability_gate = bool(
            self.get_parameter("enable_startup_stability_gate").value
        )
        self.startup_stable_sample_count = int(
            self.get_parameter("startup_stable_sample_count").value
        )
        self.startup_stable_step_m = float(self.get_parameter("startup_stable_step_m").value)
        self.ready_error_threshold_m = float(self.get_parameter("ready_error_threshold_m").value)
        self.min_xy_variance = float(self.get_parameter("min_xy_variance").value)

        datum = load_yaml(datum_file)
        self.datum_lat = float(datum["latitude"])
        self.datum_lon = float(datum["longitude"])
        self.datum_alt = float(datum.get("altitude", 0.0))
        self.map_x = float(datum["map_x"])
        self.map_y = float(datum["map_y"])
        self.map_yaw_rad = math.radians(
            float(datum.get("map_yaw_deg", 0.0)) - float(datum.get("yaw_deg", 0.0))
        )

        self.transformer = pyproj.Transformer.from_crs(
            "EPSG:4326",
            str(datum.get("map_crs", "EPSG:32651")),
            always_xy=True,
        )
        self.datum_proj_x, self.datum_proj_y = self.transformer.transform(
            self.datum_lon,
            self.datum_lat,
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.heading_yaw: float | None = None
        self.local_speed_mps = 0.0
        self.last_accepted_gps: tuple[float, float, float] | None = None
        self.last_raw_gps: tuple[float, float, float] | None = None
        self.startup_raw_window: deque[tuple[float, float, float]] = deque(
            maxlen=max(1, self.startup_stable_sample_count)
        )
        self.startup_stable_count = 0
        self.startup_gate_open = not self.enable_startup_stability_gate
        self.filter_state = "ready" if self.startup_gate_open else "waiting_tf"
        self.last_raw_step_m = 0.0
        self.raw_filtered_error_m = 0.0
        self.limited_count = 0
        self.last_tf_warning_ns: int | None = None
        self.last_jump_warning_ns: int | None = None
        self.gps_tf_ready = False
        self.start_time_ns = self.get_clock().now().nanoseconds

        self.pub = self.create_publisher(Odometry, output_topic, 10)
        self.raw_pub = (
            self.create_publisher(Odometry, raw_output_topic, 10)
            if self.publish_raw_gps_map else None
        )
        self.status_pub = self.create_publisher(String, status_topic, 10)
        self.create_subscription(
            NavSatFix,
            gps_fix_topic,
            self._gps_fix_cb,
            qos_profile_sensor_data,
        )
        self.create_subscription(Imu, heading_topic, self._heading_cb, qos_profile_sensor_data)
        self.create_subscription(
            Odometry,
            local_odom_topic,
            self._local_odom_cb,
            qos_profile_sensor_data,
        )

    def _heading_cb(self, msg: Imu) -> None:
        self.heading_yaw = yaw_from_quat(msg.orientation)

    def _local_odom_cb(self, msg: Odometry) -> None:
        vx = float(msg.twist.twist.linear.x)
        vy = float(msg.twist.twist.linear.y)
        self.local_speed_mps = math.hypot(vx, vy)

    def _throttled_warn(self, message: str) -> None:
        now_ns = self.get_clock().now().nanoseconds
        throttle_ns = int(self.warn_throttle_sec * 1_000_000_000)
        if self.last_tf_warning_ns is None or now_ns - self.last_tf_warning_ns >= throttle_ns:
            self.get_logger().warning(message)
            self.last_tf_warning_ns = now_ns

    def _throttled_jump_warn(self, message: str) -> None:
        now_ns = self.get_clock().now().nanoseconds
        throttle_ns = int(self.warn_throttle_sec * 1_000_000_000)
        if self.last_jump_warning_ns is None or now_ns - self.last_jump_warning_ns >= throttle_ns:
            self.get_logger().warning(message)
            self.last_jump_warning_ns = now_ns

    def _tf_wait_timed_out(self) -> bool:
        elapsed_sec = (self.get_clock().now().nanoseconds - self.start_time_ns) / 1_000_000_000.0
        return elapsed_sec >= self.wait_for_gps_tf_sec

    def _lookup_gps_offset(self, stamp) -> tuple[float, float, float] | None:
        if not self.tf_buffer.can_transform(
            self.base_frame_id,
            self.gps_frame_id,
            stamp,
            timeout=self.tf_timeout,
        ):
            if self._tf_wait_timed_out():
                self._throttled_warn(
                    f"Waiting for TF {self.base_frame_id}->{self.gps_frame_id}; "
                    "check gps_static_tf and frame naming."
                )
            return None

        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame_id,
                self.gps_frame_id,
                stamp,
                timeout=self.tf_timeout,
            )
        except TransformException as exc:
            if self._tf_wait_timed_out():
                self._throttled_warn(
                    f"Failed to lookup {self.base_frame_id}->{self.gps_frame_id}: {exc}"
                )
            return None

        self.gps_tf_ready = True
        translation = transform.transform.translation
        return float(translation.x), float(translation.y), float(translation.z)

    def _apply_lever_arm(
        self,
        gps_map_x: float,
        gps_map_y: float,
        gps_offset_x: float,
        gps_offset_y: float,
    ) -> tuple[float, float]:
        if abs(gps_offset_x) < 1e-6 and abs(gps_offset_y) < 1e-6:
            return gps_map_x, gps_map_y

        if self.heading_yaw is None:
            self.get_logger().warning(
                "GPS lever arm is non-zero but /gps/heading_imu is unavailable; "
                "publishing antenna position."
            )
            return gps_map_x, gps_map_y

        cos_yaw = math.cos(self.heading_yaw)
        sin_yaw = math.sin(self.heading_yaw)
        offset_map_x = cos_yaw * gps_offset_x - sin_yaw * gps_offset_y
        offset_map_y = sin_yaw * gps_offset_x + cos_yaw * gps_offset_y
        return gps_map_x - offset_map_x, gps_map_y - offset_map_y

    def _stamp_to_sec(self, stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def _gps_age_ms(self, stamp) -> float:
        stamp_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
        return max(0.0, (self.get_clock().now().nanoseconds - stamp_ns) / 1_000_000.0)

    def _publish_status(
        self,
        state: str | None = None,
        age_ms: float = 0.0,
        cov_x: float = 0.0,
        cov_y: float = 0.0,
    ) -> None:
        if state is not None:
            self.filter_state = state
        self.status_pub.publish(String(data=(
            f"state={self.filter_state} "
            f"stable_count={self.startup_stable_count} "
            f"raw_step_m={self.last_raw_step_m:.3f} "
            f"raw_filtered_error_m={self.raw_filtered_error_m:.3f} "
            f"limited_count={self.limited_count} "
            f"age_ms={age_ms:.1f} "
            f"cov_x={cov_x:.3f} "
            f"cov_y={cov_y:.3f} "
            f"local_speed_mps={self.local_speed_mps:.3f}"
        )))

    def _median_startup_raw(self) -> tuple[float, float]:
        xs = sorted(sample[1] for sample in self.startup_raw_window)
        ys = sorted(sample[2] for sample in self.startup_raw_window)
        mid = len(xs) // 2
        if len(xs) % 2 == 1:
            return xs[mid], ys[mid]
        return (xs[mid - 1] + xs[mid]) * 0.5, (ys[mid - 1] + ys[mid]) * 0.5

    def _passes_jump_filter(self, odom: Odometry) -> bool:
        if not self.enable_jump_filter:
            self.startup_gate_open = True
            self.startup_stable_count = self.startup_stable_sample_count
            self.last_accepted_gps = (
                self._stamp_to_sec(odom.header.stamp),
                float(odom.pose.pose.position.x),
                float(odom.pose.pose.position.y),
            )
            self.raw_filtered_error_m = 0.0
            self.limited_count = 0
            self._publish_status("ready")
            return True

        stamp_sec = self._stamp_to_sec(odom.header.stamp)
        x = float(odom.pose.pose.position.x)
        y = float(odom.pose.pose.position.y)
        age_ms = self._gps_age_ms(odom.header.stamp)
        cov_x = float(odom.pose.covariance[0])
        cov_y = float(odom.pose.covariance[7])

        if age_ms > self.max_gps_age_ms:
            self._throttled_jump_warn(
                "Reject stale gps_map: "
                f"age_ms={age_ms:.1f}, max_age_ms={self.max_gps_age_ms:.1f}, "
                f"cov_x={cov_x:.3f}, cov_y={cov_y:.3f}"
            )
            state = "warming_raw" if not self.startup_gate_open else "settling_filtered"
            self._publish_status(state, age_ms, cov_x, cov_y)
            return False

        if not self.startup_gate_open:
            if self.last_raw_gps is None:
                self.startup_stable_count = 1
                self.last_raw_step_m = 0.0
                self.startup_raw_window.clear()
                self.startup_raw_window.append((stamp_sec, x, y))
            else:
                _, raw_x, raw_y = self.last_raw_gps
                raw_step_m = math.hypot(x - raw_x, y - raw_y)
                self.last_raw_step_m = raw_step_m
                if raw_step_m <= self.startup_stable_step_m:
                    self.startup_stable_count += 1
                    self.startup_raw_window.append((stamp_sec, x, y))
                else:
                    self.startup_stable_count = 1
                    self.startup_raw_window.clear()
                    self.startup_raw_window.append((stamp_sec, x, y))
                    self._throttled_jump_warn(
                        "Waiting for stable gps_map startup: "
                        f"raw_step_m={raw_step_m:.3f}, "
                        f"stable_count={self.startup_stable_count}/"
                        f"{self.startup_stable_sample_count}, "
                        f"stable_step_m={self.startup_stable_step_m:.3f}, "
                        f"age_ms={age_ms:.1f}, cov_x={cov_x:.3f}, cov_y={cov_y:.3f}"
                    )

            self.last_raw_gps = (stamp_sec, x, y)
            if self.startup_stable_count < self.startup_stable_sample_count:
                self.raw_filtered_error_m = 0.0
                self._publish_status("warming_raw", age_ms, cov_x, cov_y)
                return False

            self.startup_gate_open = True
            init_x, init_y = self._median_startup_raw()
            odom.pose.pose.position.x = init_x
            odom.pose.pose.position.y = init_y
            self.raw_filtered_error_m = math.hypot(x - init_x, y - init_y)
            self.limited_count = 0
            self.last_accepted_gps = (stamp_sec, init_x, init_y)
            self.get_logger().info(
                "gps_map startup stability gate opened: "
                f"stable_count={self.startup_stable_count}, "
                f"stable_step_m={self.startup_stable_step_m:.3f}, "
                f"raw_filtered_error_m={self.raw_filtered_error_m:.3f}"
            )
            state = (
                "ready"
                if self.raw_filtered_error_m <= self.ready_error_threshold_m
                else "settling_filtered"
            )
            self._publish_status(state, age_ms, cov_x, cov_y)
            return True

        if self.last_raw_gps is not None:
            _, raw_x, raw_y = self.last_raw_gps
            self.last_raw_step_m = math.hypot(x - raw_x, y - raw_y)
        self.last_raw_gps = (stamp_sec, x, y)

        if self.last_accepted_gps is None:
            self.last_accepted_gps = (stamp_sec, x, y)
            self.raw_filtered_error_m = 0.0
            self.limited_count = 0
            self._publish_status("ready", age_ms, cov_x, cov_y)
            return True

        last_stamp, last_x, last_y = self.last_accepted_gps
        dt = max(0.0, stamp_sec - last_stamp)
        step_m = math.hypot(x - last_x, y - last_y)
        motion_allowed_step = self.local_speed_mps * dt + self.gps_step_margin_m
        allowed_step = min(self.max_gps_step_m, motion_allowed_step)

        if step_m > allowed_step:
            scale = allowed_step / step_m if step_m > 1e-9 else 0.0
            limited_x = last_x + (x - last_x) * scale
            limited_y = last_y + (y - last_y) * scale
            self._throttled_jump_warn(
                "Limit gps_map jump: "
                f"step_m={step_m:.3f}, allowed_step_m={allowed_step:.3f}, "
                f"motion_allowed_step_m={motion_allowed_step:.3f}, "
                f"dt={dt:.3f}, local_speed_mps={self.local_speed_mps:.3f}, "
                f"age_ms={age_ms:.1f}, cov_x={cov_x:.3f}, cov_y={cov_y:.3f}"
            )
            odom.pose.pose.position.x = limited_x
            odom.pose.pose.position.y = limited_y
            self.last_accepted_gps = (stamp_sec, limited_x, limited_y)
            self.raw_filtered_error_m = math.hypot(x - limited_x, y - limited_y)
            self.limited_count += 1
            state = (
                "ready"
                if self.raw_filtered_error_m <= self.ready_error_threshold_m
                else "settling_filtered"
            )
            self._publish_status(state, age_ms, cov_x, cov_y)
            return True

        self.last_accepted_gps = (stamp_sec, x, y)
        self.raw_filtered_error_m = 0.0
        self.limited_count = 0
        self._publish_status("ready", age_ms, cov_x, cov_y)
        return True

    def _gps_fix_cb(self, msg: NavSatFix) -> None:
        if math.isnan(msg.latitude) or math.isnan(msg.longitude):
            return
        if msg.status.status < 0:
            return

        gps_offset = self._lookup_gps_offset(msg.header.stamp)
        if gps_offset is None:
            self._publish_status("waiting_tf")
            return

        proj_x, proj_y = self.transformer.transform(float(msg.longitude), float(msg.latitude))
        east = proj_x - self.datum_proj_x
        north = proj_y - self.datum_proj_y

        cos_yaw = math.cos(self.map_yaw_rad)
        sin_yaw = math.sin(self.map_yaw_rad)
        gps_map_x = self.map_x + cos_yaw * east - sin_yaw * north
        gps_map_y = self.map_y + sin_yaw * east + cos_yaw * north

        base_map_x, base_map_y = self._apply_lever_arm(
            gps_map_x,
            gps_map_y,
            gps_offset[0],
            gps_offset[1],
        )

        odom = Odometry()
        odom.header = msg.header
        odom.header.frame_id = self.map_frame_id
        odom.child_frame_id = self.base_frame_id
        odom.pose.pose.position.x = base_map_x
        odom.pose.pose.position.y = base_map_y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.w = 1.0

        covariance = [0.0] * 36
        covariance[0] = max(
            float(msg.position_covariance[0]) if msg.position_covariance[0] > 0.0 else 1.0,
            self.min_xy_variance,
        )
        covariance[7] = max(
            float(msg.position_covariance[4]) if msg.position_covariance[4] > 0.0 else 1.0,
            self.min_xy_variance,
        )
        covariance[14] = LARGE_VARIANCE
        covariance[21] = LARGE_VARIANCE
        covariance[28] = LARGE_VARIANCE
        covariance[35] = LARGE_VARIANCE
        odom.pose.covariance = covariance

        odom.twist.covariance[0] = LARGE_VARIANCE
        odom.twist.covariance[7] = LARGE_VARIANCE
        odom.twist.covariance[14] = LARGE_VARIANCE
        odom.twist.covariance[21] = LARGE_VARIANCE
        odom.twist.covariance[28] = LARGE_VARIANCE
        odom.twist.covariance[35] = LARGE_VARIANCE

        if self.raw_pub is not None:
            self.raw_pub.publish(odom)

        if not self._passes_jump_filter(odom):
            return

        self.pub.publish(odom)


def main() -> None:
    rclpy.init()
    node = GpsFixToMapOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
