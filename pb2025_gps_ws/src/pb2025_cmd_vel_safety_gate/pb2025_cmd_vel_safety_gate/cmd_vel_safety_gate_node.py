#!/usr/bin/env python3
import rclpy
from geometry_msgs.msg import Twist
from pb2025_mission_msgs.msg import MissionState
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String


def latched_qos():
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def cmd_qos():
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)


def clamp(value, low, high):
    return max(low, min(high, value))


class CmdVelSafetyGate(Node):
    def __init__(self):
        super().__init__('cmd_vel_safety_gate')
        self.declare_parameter('input_cmd_vel_topic', '/pb2025_gps/cmd_vel_raw')
        self.declare_parameter('output_cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('mission_state_topic', '/gps_mission/state')
        self.declare_parameter('localization_ready_topic', '/pb2025_gps/localization_ready')
        self.declare_parameter('emergency_stop_topic', '/pb2025_gps/emergency_stop')
        self.declare_parameter('status_topic', '/pb2025_gps/cmd_vel_gate_status')
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('cmd_timeout', 0.3)
        self.declare_parameter('state_timeout', 0.8)
        self.declare_parameter('localization_timeout', 0.8)
        self.declare_parameter('max_linear_x', 0.5)
        self.declare_parameter('max_angular_z', 0.5)
        self.declare_parameter('reverse_enabled', False)
        self.declare_parameter('zero_when_blocked', True)
        self.declare_parameter('zero_repeat_on_blocked', True)
        self._raw = Twist()
        self._state = MissionState()
        self._ready = False
        self._estop = False
        self._last_raw_time = None
        self._last_state_time = None
        self._last_ready_time = None
        self._cmd_pub = self.create_publisher(Twist, self.get_parameter('output_cmd_vel_topic').value, cmd_qos())
        self._status_pub = self.create_publisher(String, self.get_parameter('status_topic').value, 10)
        self.create_subscription(Twist, self.get_parameter('input_cmd_vel_topic').value, self._raw_callback, cmd_qos())
        self.create_subscription(MissionState, self.get_parameter('mission_state_topic').value, self._state_callback, latched_qos())
        self.create_subscription(Bool, self.get_parameter('localization_ready_topic').value, self._ready_callback, latched_qos())
        self.create_subscription(Bool, self.get_parameter('emergency_stop_topic').value, self._estop_callback, 10)
        self.create_timer(1.0 / float(self.get_parameter('publish_rate').value), self._tick)

    def _raw_callback(self, msg):
        self._raw = msg
        self._last_raw_time = self._now_sec()

    def _state_callback(self, msg):
        self._state = msg
        self._last_state_time = self._now_sec()

    def _ready_callback(self, msg):
        self._ready = bool(msg.data)
        self._last_ready_time = self._now_sec()

    def _estop_callback(self, msg):
        self._estop = bool(msg.data)

    def _tick(self):
        allow, reason = self._allow_reason()
        out = Twist()
        status = String()
        if allow:
            max_linear = float(self.get_parameter('max_linear_x').value)
            min_linear = -max_linear if bool(self.get_parameter('reverse_enabled').value) else 0.0
            out.linear.x = clamp(self._raw.linear.x, min_linear, max_linear)
            out.angular.z = clamp(self._raw.angular.z, -float(self.get_parameter('max_angular_z').value), float(self.get_parameter('max_angular_z').value))
            status.data = 'PASS'
        else:
            status.data = f'BLOCKED:{reason}'
        self._cmd_pub.publish(out)
        self._status_pub.publish(status)

    def _allow_reason(self):
        if self._last_raw_time is None:
            return False, 'NO_RAW_CMD'
        if self._timed_out(self._last_raw_time, 'cmd_timeout'):
            return False, 'RAW_CMD_TIMEOUT'
        if self._last_state_time is None:
            return False, 'NO_MISSION_STATE'
        if self._timed_out(self._last_state_time, 'state_timeout'):
            return False, 'MISSION_STATE_TIMEOUT'
        if self._state.state != 'RUNNING':
            return False, f'STATE_{self._state.state or "UNKNOWN"}'
        if not self._state.cmd_vel_enabled:
            return False, 'CMD_DISABLED'
        if self._last_ready_time is None:
            return False, 'NO_LOCALIZATION_READY'
        if self._timed_out(self._last_ready_time, 'localization_timeout'):
            return False, 'LOCALIZATION_TIMEOUT'
        if not self._ready:
            return False, 'LOCALIZATION_NOT_READY'
        if self._estop:
            return False, 'EMERGENCY_STOP'
        return True, 'PASS'

    def _timed_out(self, stamp_sec, parameter_name):
        return self._now_sec() - stamp_sec > float(self.get_parameter(parameter_name).value)

    def _now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelSafetyGate()
    try:
        rclpy.spin(node)
    finally:
        node._cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
