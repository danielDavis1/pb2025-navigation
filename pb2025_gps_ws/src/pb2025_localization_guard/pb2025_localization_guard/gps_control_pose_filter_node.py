#!/usr/bin/env python3
import json
import math
from copy import deepcopy

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String


class GpsControlPoseFilter(Node):
    def __init__(self):
        super().__init__('gps_control_pose_filter')
        self.declare_parameter('input_topic', '/odometry/gps_map')
        self.declare_parameter('output_topic', '/pb2025_gps/odom_control')
        self.declare_parameter('debug_topic', '/pb2025_gps/pose_filter_debug')
        self.declare_parameter('position_filter_alpha', 0.65)
        self.declare_parameter('max_position_jump', 0.8)
        self.declare_parameter('max_valid_speed', 4.0)
        self.declare_parameter('max_filter_lag', 0.4)
        self.declare_parameter('reset_on_large_lag', True)

        self._filtered_msg = None
        self._filtered_x = None
        self._filtered_y = None
        self._last_raw_x = None
        self._last_raw_y = None
        self._last_raw_time = None
        self._rejected_jump_count = 0
        self._reset_count = 0

        self._pub = self.create_publisher(Odometry, self.get_parameter('output_topic').value, 10)
        self._debug_pub = self.create_publisher(String, self.get_parameter('debug_topic').value, 10)
        self.create_subscription(Odometry, self.get_parameter('input_topic').value, self._odom_callback, 10)

    def _odom_callback(self, msg):
        position = msg.pose.pose.position
        raw_x = float(position.x)
        raw_y = float(position.y)
        if not math.isfinite(raw_x) or not math.isfinite(raw_y):
            return

        now = self._now_sec()
        if self._is_jump(raw_x, raw_y, now):
            self._rejected_jump_count += 1
            self._publish_debug(raw_x, raw_y)
            return

        if self._filtered_x is None or self._filtered_y is None:
            self._reset_filter(msg, raw_x, raw_y)
        else:
            alpha = self._clamp_alpha(float(self.get_parameter('position_filter_alpha').value))
            self._filtered_x += alpha * (raw_x - self._filtered_x)
            self._filtered_y += alpha * (raw_y - self._filtered_y)
            lag = math.hypot(raw_x - self._filtered_x, raw_y - self._filtered_y)
            if lag > float(self.get_parameter('max_filter_lag').value):
                if bool(self.get_parameter('reset_on_large_lag').value):
                    self._reset_filter(msg, raw_x, raw_y)
                else:
                    scale = float(self.get_parameter('max_filter_lag').value) / max(lag, 1e-6)
                    self._filtered_x = raw_x + (self._filtered_x - raw_x) * scale
                    self._filtered_y = raw_y + (self._filtered_y - raw_y) * scale
                    self._filtered_msg = msg
            else:
                self._filtered_msg = msg

        self._last_raw_x = raw_x
        self._last_raw_y = raw_y
        self._last_raw_time = now
        self._publish_filtered()
        self._publish_debug(raw_x, raw_y)

    def _is_jump(self, raw_x, raw_y, now):
        if self._last_raw_x is None or self._last_raw_y is None or self._last_raw_time is None:
            return False
        distance = math.hypot(raw_x - self._last_raw_x, raw_y - self._last_raw_y)
        if distance > float(self.get_parameter('max_position_jump').value):
            return True
        dt = max(now - self._last_raw_time, 1e-6)
        return distance / dt > float(self.get_parameter('max_valid_speed').value)

    def _reset_filter(self, msg, raw_x, raw_y):
        self._filtered_x = raw_x
        self._filtered_y = raw_y
        self._filtered_msg = msg
        self._reset_count += 1

    def _publish_filtered(self):
        if self._filtered_msg is None:
            return
        msg = Odometry()
        msg.header = self._filtered_msg.header
        msg.child_frame_id = self._filtered_msg.child_frame_id
        msg.pose = deepcopy(self._filtered_msg.pose)
        msg.twist = deepcopy(self._filtered_msg.twist)
        msg.pose.pose.position.x = float(self._filtered_x)
        msg.pose.pose.position.y = float(self._filtered_y)
        self._pub.publish(msg)

    def _publish_debug(self, raw_x, raw_y):
        filtered_x = self._filtered_x if self._filtered_x is not None else raw_x
        filtered_y = self._filtered_y if self._filtered_y is not None else raw_y
        msg = String()
        msg.data = json.dumps({
            'raw_x': float(raw_x),
            'raw_y': float(raw_y),
            'filtered_x': float(filtered_x),
            'filtered_y': float(filtered_y),
            'raw_filtered_distance': float(math.hypot(raw_x - filtered_x, raw_y - filtered_y)),
            'rejected_jump_count': int(self._rejected_jump_count),
            'reset_count': int(self._reset_count),
        }, separators=(',', ':'))
        self._debug_pub.publish(msg)

    def _now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _clamp_alpha(self, value):
        return min(1.0, max(0.0, value))


def main(args=None):
    rclpy.init(args=args)
    node = GpsControlPoseFilter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
