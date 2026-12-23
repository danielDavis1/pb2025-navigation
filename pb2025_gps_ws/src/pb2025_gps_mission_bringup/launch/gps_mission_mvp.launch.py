from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def config(name):
    return PathJoinSubstitution([FindPackageShare('pb2025_gps_mission_bringup'), 'config', name])


def generate_launch_description():
    return LaunchDescription([
        Node(package='pb2025_localization_guard', executable='localization_guard_node', name='localization_guard_gps_only', parameters=[config('localization_guard.yaml')]),
        Node(package='pb2025_localization_guard', executable='mvp_tf_bridge_node', name='mvp_map_base_tf_bridge', parameters=[config('mvp_tf_bridge.yaml')]),
        Node(package='pb2025_localization_guard', executable='gps_control_pose_filter_node', name='gps_control_pose_filter', parameters=[config('gps_control_pose_filter.yaml')]),
        Node(package='pb2025_localization_guard', executable='smooth_pose_publisher_node', name='smooth_pose_publisher', parameters=[config('smooth_pose_publisher.yaml')]),
        Node(package='pb2025_mission_server', executable='mission_server_node', name='mission_server', parameters=[config('mission_server.yaml')]),
        Node(package='pb2025_path_processor', executable='path_processor_node', name='path_processor', parameters=[config('path_processor.yaml')]),
        Node(package='pb2025_gps_path_follower', executable='gps_path_follower_node', name='gps_path_follower', parameters=[config('gps_path_follower.yaml')]),
        Node(package='pb2025_cmd_vel_safety_gate', executable='cmd_vel_safety_gate_node', name='cmd_vel_safety_gate', parameters=[config('cmd_vel_safety_gate.yaml')]),
    ])
