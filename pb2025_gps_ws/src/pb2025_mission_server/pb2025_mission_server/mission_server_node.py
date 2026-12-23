#!/usr/bin/env python3
import json
import math
import os
from datetime import datetime

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from nav_msgs.msg import Path
from pb2025_mission_msgs.msg import FollowerEvent, MissionState
from pb2025_mission_msgs.srv import LoadMission, MissionCommand
from std_msgs.msg import Bool


def latched_qos():
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def yaw_from_quaternion(q):
    norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if not math.isfinite(norm) or norm <= 0.0:
        return 0.0
    x = q.x / norm
    y = q.y / norm
    z = q.z / norm
    w = q.w / norm
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quaternion_from_yaw(yaw):
    pose = PoseStamped()
    pose.pose.orientation.z = math.sin(yaw * 0.5)
    pose.pose.orientation.w = math.cos(yaw * 0.5)
    return pose.pose.orientation


def path_length(path):
    total = 0.0
    previous = None
    for pose in path.poses:
        current = (float(pose.pose.position.x), float(pose.pose.position.y))
        if previous is not None:
            total += math.hypot(current[0] - previous[0], current[1] - previous[1])
        previous = current
    return total


class MissionServer(Node):
    def __init__(self):
        super().__init__('mission_server')
        self.declare_parameter('mission_dir', '/home/tom/Downloads/pb2025_gps_ws/missions')
        self.declare_parameter('default_mission_id', 'mission_001')
        self.declare_parameter('vizanti_path_topic', '/vizanti_waypoints_path')
        self.declare_parameter('raw_path_topic', '/gps_mission/raw_path')
        self.declare_parameter('state_topic', '/gps_mission/state')
        self.declare_parameter('localization_ready_topic', '/pb2025_gps/localization_ready')
        self.declare_parameter('follower_event_topic', '/gps_follower/event')
        self.declare_parameter('emergency_stop_topic', '/pb2025_gps/emergency_stop')
        self.declare_parameter('auto_load_vizanti_path', True)
        self.declare_parameter('publish_state_rate', 5.0)
        self.declare_parameter('require_localization_ready_to_start', True)
        self.declare_parameter('require_start_pose_check', True)
        self.declare_parameter('require_initial_heading_check', True)

        self._mission_id = self.get_parameter('default_mission_id').value
        self._state = 'IDLE'
        self._reason = 'boot'
        self._path_loaded = False
        self._path_version = 0
        self._localization_ready = False
        self._cmd_vel_enabled = False
        self._emergency_stop = False
        self._current_path = None
        self._last_mission_file = None
        os.makedirs(self.get_parameter('mission_dir').value, exist_ok=True)

        self._raw_path_pub = self.create_publisher(Path, self.get_parameter('raw_path_topic').value, 10)
        self._state_pub = self.create_publisher(MissionState, self.get_parameter('state_topic').value, latched_qos())
        self.create_subscription(Path, self.get_parameter('vizanti_path_topic').value, self._path_callback, 10)
        self.create_subscription(Bool, self.get_parameter('localization_ready_topic').value, self._localization_callback, latched_qos())
        self.create_subscription(FollowerEvent, self.get_parameter('follower_event_topic').value, self._event_callback, 10)
        self.create_subscription(Bool, self.get_parameter('emergency_stop_topic').value, self._estop_callback, 10)
        self.create_service(LoadMission, '/gps_mission/load_path', self._load_mission)
        self.create_service(MissionCommand, '/gps_mission/command', self._command)
        self.create_timer(1.0 / float(self.get_parameter('publish_state_rate').value), self._publish_state)

    def _path_callback(self, msg):
        if not bool(self.get_parameter('auto_load_vizanti_path').value):
            self.get_logger().info('vizanti path ignored because auto_load_vizanti_path=false')
            return
        success, message, _ = self._load_path(
            mission_id=self.get_parameter('default_mission_id').value,
            path=msg,
            source='vizanti',
            overwrite_existing=True,
            save_json=True,
        )
        if not success:
            self._state = 'ERROR'
            self._reason = message
            self._publish_state()

    def _localization_callback(self, msg):
        self._localization_ready = bool(msg.data)
        self._publish_state()

    def _estop_callback(self, msg):
        self._emergency_stop = bool(msg.data)
        if self._emergency_stop:
            self._cmd_vel_enabled = False
            self._state = 'EMERGENCY_STOP'
            self._reason = 'emergency stop'
        self._publish_state()

    def _event_callback(self, msg):
        if msg.event == 'FINISHED':
            self._state = 'FINISHED'
            self._reason = msg.reason or 'follower finished'
        elif msg.event.startswith('ERROR_'):
            self._state = 'ERROR'
            self._reason = msg.reason or msg.event
        else:
            return
        self._publish_state()

    def _load_mission(self, request, response):
        success, message, total_length = self._load_path(
            mission_id=request.mission_id or self._mission_id,
            path=request.path,
            source='service',
            overwrite_existing=bool(request.overwrite_existing),
            save_json=True,
        )
        response.success = success
        response.message = message
        response.point_count = len(request.path.poses)
        response.total_length = total_length
        return response

    def _command(self, request, response):
        cmd = request.command.strip().upper()
        if cmd == 'START':
            if not self._path_loaded:
                response.success, response.message = False, 'path not loaded'
            elif self.get_parameter('require_localization_ready_to_start').value and not self._localization_ready:
                response.success, response.message = False, 'localization not ready'
            elif self._emergency_stop:
                response.success, response.message = False, 'emergency stop active'
            else:
                self._cmd_vel_enabled = True
                self._state = 'RUNNING'
                self._reason = 'start command'
                response.success, response.message = True, 'started'
        elif cmd == 'PAUSE':
            self._state, self._reason = 'PAUSED', 'pause command'
            response.success, response.message = True, 'paused'
        elif cmd == 'RESUME':
            if not self._path_loaded:
                response.success, response.message = False, 'path not loaded'
            elif self.get_parameter('require_localization_ready_to_start').value and not self._localization_ready:
                response.success, response.message = False, 'localization not ready'
            elif self._emergency_stop:
                response.success, response.message = False, 'emergency stop active'
            else:
                self._state, self._reason = 'RUNNING', 'resume command'
                response.success, response.message = True, 'resumed'
        elif cmd == 'STOP':
            self._state, self._reason = 'STOPPED', 'stop command'
            response.success, response.message = True, 'stopped'
        elif cmd == 'CLEAR':
            self._path_loaded = False
            self._current_path = None
            self._state, self._reason = 'IDLE', 'clear command'
            response.success, response.message = True, 'cleared'
        elif cmd == 'RELOAD_LAST':
            success, message = self._reload_last()
            response.success, response.message = success, message
        elif cmd == 'ENABLE_CMD':
            self._cmd_vel_enabled = True
            self._reason = 'cmd enabled'
            response.success, response.message = True, 'cmd enabled'
        elif cmd == 'DISABLE_CMD':
            self._cmd_vel_enabled = False
            self._reason = 'cmd disabled'
            response.success, response.message = True, 'cmd disabled'
        else:
            response.success, response.message = False, 'unsupported command'
        response.state = self._state
        self._publish_state()
        return response

    def _load_path(self, mission_id, path, source, overwrite_existing, save_json):
        mission_id = self._sanitize_mission_id(mission_id or self.get_parameter('default_mission_id').value)
        valid, message = self._validate_path(path)
        if not valid:
            return False, message, 0.0
        mission_file = self._mission_file(mission_id)
        if save_json and os.path.exists(mission_file) and not overwrite_existing:
            return False, f'mission already exists: {mission_id}', path_length(path)
        total_length = path_length(path)
        if save_json:
            self._save_mission_json(mission_file, mission_id, path, source)
        self._mission_id = mission_id
        self._current_path = path
        self._path_loaded = True
        self._path_version += 1
        self._state = 'LOADED'
        self._reason = f'path loaded from {source}'
        self._last_mission_file = mission_file
        self._raw_path_pub.publish(path)
        self._publish_state()
        self.get_logger().info(f'loaded mission={mission_id} points={len(path.poses)} length={total_length:.2f} version={self._path_version}')
        return True, self._reason, total_length

    def _validate_path(self, path):
        if len(path.poses) < 2:
            return False, 'path has fewer than 2 poses'
        for pose in path.poses:
            x = float(pose.pose.position.x)
            y = float(pose.pose.position.y)
            if not math.isfinite(x) or not math.isfinite(y):
                return False, 'path contains NaN or Inf'
        return True, ''

    def _save_mission_json(self, mission_file, mission_id, path, source):
        frame_id = path.header.frame_id or 'map'
        data = {
            'mission_id': mission_id,
            'version': 1,
            'created_at': datetime.utcnow().replace(microsecond=0).isoformat(),
            'frame_id': frame_id,
            'type': 'polyline_follow',
            'source': source,
            'path': [
                {
                    'x': float(pose.pose.position.x),
                    'y': float(pose.pose.position.y),
                    'yaw': yaw_from_quaternion(pose.pose.orientation),
                }
                for pose in path.poses
            ],
            'params': {
                'resample_resolution': 0.3,
                'corner_smoothing_enabled': False,
                'corner_radius': 1.2,
                'default_speed': 0.25,
                'goal_tolerance': 0.4,
            },
        }
        with open(mission_file, 'w', encoding='utf-8') as handle:
            json.dump(data, handle, indent=2)

    def _reload_last(self):
        mission_file = self._last_mission_file or self._latest_mission_file()
        if not mission_file:
            return False, 'no mission json found'
        try:
            path, mission_id = self._path_from_mission_json(mission_file)
        except (OSError, json.JSONDecodeError, KeyError, TypeError, ValueError) as exc:
            return False, f'failed to reload mission: {exc}'
        success, message, _ = self._load_path(
            mission_id=mission_id,
            path=path,
            source='reload_last',
            overwrite_existing=True,
            save_json=False,
        )
        return success, message

    def _path_from_mission_json(self, mission_file):
        with open(mission_file, 'r', encoding='utf-8') as handle:
            data = json.load(handle)
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = data.get('frame_id', 'map')
        for item in data['path']:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = float(item['x'])
            pose.pose.position.y = float(item['y'])
            pose.pose.orientation = quaternion_from_yaw(float(item.get('yaw', 0.0)))
            path.poses.append(pose)
        return path, self._sanitize_mission_id(data.get('mission_id', self.get_parameter('default_mission_id').value))

    def _latest_mission_file(self):
        mission_dir = self.get_parameter('mission_dir').value
        candidates = [
            os.path.join(mission_dir, name)
            for name in os.listdir(mission_dir)
            if name.endswith('.json')
        ]
        if not candidates:
            return None
        return max(candidates, key=os.path.getmtime)

    def _mission_file(self, mission_id):
        return os.path.join(self.get_parameter('mission_dir').value, f'{mission_id}.json')

    def _sanitize_mission_id(self, mission_id):
        safe = ''.join(char if char.isalnum() or char in ('_', '-') else '_' for char in mission_id.strip())
        return safe or self.get_parameter('default_mission_id').value

    def _publish_state(self):
        msg = MissionState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.mission_id = self._mission_id
        msg.state = self._state
        msg.reason = self._reason
        msg.localization_ready = self._localization_ready
        msg.path_loaded = self._path_loaded
        msg.cmd_vel_enabled = self._cmd_vel_enabled
        msg.path_version = self._path_version
        self._state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MissionServer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
