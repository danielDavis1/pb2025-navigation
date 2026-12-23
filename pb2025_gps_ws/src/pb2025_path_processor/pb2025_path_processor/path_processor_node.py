#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from pb2025_mission_msgs.msg import PathPoint, ProcessedPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from .path_utils import (
    compute_accumulated_s,
    compute_polyline_length,
    compute_speed_limits,
    compute_yaws,
    pose_to_xy,
    remove_duplicate_points,
    resample_polyline,
    smooth_corners,
    validate_path,
)


def latched_qos():
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def yaw_to_quaternion(yaw):
    q = PoseStamped().pose.orientation
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


class PathProcessor(Node):
    def __init__(self):
        super().__init__('path_processor')
        self.declare_parameter('raw_path_topic', '/gps_mission/raw_path')
        self.declare_parameter('active_path_topic', '/gps_mission/active_path')
        self.declare_parameter('resampled_path_topic', '/gps_follower/resampled_path')
        self.declare_parameter('input_frame', 'map')
        self.declare_parameter('output_frame', 'map')
        self.declare_parameter('validation.min_points', 2)
        self.declare_parameter('validation.min_total_length', 1.0)
        self.declare_parameter('validation.min_segment_length', 0.3)
        self.declare_parameter('validation.max_segment_length', 200.0)
        self.declare_parameter('validation.remove_duplicate_distance', 0.05)
        self.declare_parameter('resample.resolution', 0.3)
        self.declare_parameter('resample.keep_original_waypoints', True)
        self.declare_parameter('corner_smoothing.enabled', False)
        self.declare_parameter('corner_smoothing.method', 'fillet')
        self.declare_parameter('corner_smoothing.radius', 1.2)
        self.declare_parameter('corner_smoothing.min_turn_angle_deg', 20.0)
        self.declare_parameter('corner_smoothing.max_turn_angle_deg', 140.0)
        self.declare_parameter('corner_smoothing.min_segment_length', 2.0)
        self.declare_parameter('corner_smoothing.arc_resolution', 0.2)
        self.declare_parameter('corner_smoothing.max_cut_ratio', 0.4)
        self.declare_parameter('speed_profile.default_speed', 0.25)
        self.declare_parameter('speed_profile.min_speed', 0.08)
        self.declare_parameter('speed_profile.max_speed', 0.5)
        self.declare_parameter('speed_profile.max_lateral_accel', 0.25)
        self.declare_parameter('speed_profile.end_slowdown_distance', 2.0)
        self.declare_parameter('speed_profile.corner_slowdown_enabled', True)

        self._path_version = 0
        raw_path_topic = self.get_parameter('raw_path_topic').value
        active_path_topic = self.get_parameter('active_path_topic').value
        resampled_path_topic = self.get_parameter('resampled_path_topic').value
        self._active_pub = self.create_publisher(ProcessedPath, active_path_topic, latched_qos())
        self._viz_pub = self.create_publisher(Path, resampled_path_topic, 10)
        self.create_subscription(Path, raw_path_topic, self._path_callback, 10)

    def _path_callback(self, msg):
        expected_frame = self.get_parameter('input_frame').value
        if msg.header.frame_id and msg.header.frame_id != expected_frame:
            self.get_logger().error('invalid frame_id')
            return
        points = []
        for pose in msg.poses:
            xy = pose_to_xy(pose)
            if not math.isfinite(xy[0]) or not math.isfinite(xy[1]):
                self.get_logger().error('contains NaN or Inf')
                return
            points.append(xy)
        raw_count = len(points)
        points = remove_duplicate_points(points, float(self.get_parameter('validation.remove_duplicate_distance').value))
        params = {
            'min_points': self.get_parameter('validation.min_points').value,
            'min_total_length': self.get_parameter('validation.min_total_length').value,
            'min_segment_length': self.get_parameter('validation.min_segment_length').value,
            'max_segment_length': self.get_parameter('validation.max_segment_length').value,
        }
        ok, reason = validate_path(points, params)
        if not ok:
            self.get_logger().error(reason)
            return
        smoothing_enabled = bool(self.get_parameter('corner_smoothing.enabled').value)
        if smoothing_enabled:
            smoothing_params = {
                'method': self.get_parameter('corner_smoothing.method').value,
                'radius': self.get_parameter('corner_smoothing.radius').value,
                'min_turn_angle_deg': self.get_parameter('corner_smoothing.min_turn_angle_deg').value,
                'max_turn_angle_deg': self.get_parameter('corner_smoothing.max_turn_angle_deg').value,
                'min_segment_length': self.get_parameter('corner_smoothing.min_segment_length').value,
                'arc_resolution': self.get_parameter('corner_smoothing.arc_resolution').value,
                'max_cut_ratio': self.get_parameter('corner_smoothing.max_cut_ratio').value,
            }
            points = smooth_corners(points, smoothing_params)
        resolution = float(self.get_parameter('resample.resolution').value)
        keep_waypoints = bool(self.get_parameter('resample.keep_original_waypoints').value)
        samples = resample_polyline(points, resolution, keep_waypoints)
        yaws = compute_yaws(samples)
        distances = compute_accumulated_s(samples)
        total = compute_polyline_length(samples)
        speed_limits, corner_flags = compute_speed_limits(samples, yaws, self._speed_profile_params())
        self._path_version += 1

        processed = ProcessedPath()
        processed.header.stamp = self.get_clock().now().to_msg()
        processed.header.frame_id = self.get_parameter('output_frame').value
        processed.mission_id = 'mission_001'
        processed.path_version = self._path_version
        processed.source_stamp = msg.header.stamp
        processed.total_length = total
        processed.resample_resolution = resolution
        processed.corner_smoothed = smoothing_enabled

        viz_path = Path()
        viz_path.header = processed.header
        for index, point in enumerate(samples):
            pose = PoseStamped()
            pose.header = processed.header
            pose.pose.position.x = point[0]
            pose.pose.position.y = point[1]
            pose.pose.orientation = yaw_to_quaternion(yaws[index])
            viz_path.poses.append(pose)
            path_point = PathPoint()
            path_point.pose = pose.pose
            path_point.s = distances[index]
            path_point.speed_limit = speed_limits[index]
            path_point.segment_id = index
            path_point.is_corner = corner_flags[index]
            processed.points.append(path_point)

        smoothing_state = 'enabled' if smoothing_enabled else 'disabled'
        self.get_logger().info(f'raw={raw_count} dedup={len(points)} resampled={len(samples)} total={total:.2f} resolution={resolution:.2f} smoothing={smoothing_state}')
        self._active_pub.publish(processed)
        self._viz_pub.publish(viz_path)

    def _speed_profile_params(self):
        return {
            'default_speed': self.get_parameter('speed_profile.default_speed').value,
            'min_speed': self.get_parameter('speed_profile.min_speed').value,
            'max_speed': self.get_parameter('speed_profile.max_speed').value,
            'max_lateral_accel': self.get_parameter('speed_profile.max_lateral_accel').value,
            'corner_slowdown_enabled': self.get_parameter('speed_profile.corner_slowdown_enabled').value,
        }


def main(args=None):
    rclpy.init(args=args)
    node = PathProcessor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
