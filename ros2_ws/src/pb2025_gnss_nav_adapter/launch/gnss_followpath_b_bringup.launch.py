#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory("pb2025_gnss_nav_adapter")
    ekf_local_default = os.path.join(
        pkg_dir,
        "config",
        "diagnostics",
        "ekf_local_no_point_lio.yaml",
    )
    ekf_global_default = os.path.join(
        pkg_dir,
        "config",
        "robot_localization",
        "ekf_global.yaml",
    )

    scout_setup_bash = LaunchConfiguration("scout_setup_bash")
    scout_can_interface = LaunchConfiguration("scout_can_interface")
    scout_is_scout_mini = LaunchConfiguration("scout_is_scout_mini")
    scout_is_omni_wheel = LaunchConfiguration("scout_is_omni_wheel")
    imu_port = LaunchConfiguration("imu_port")
    imu_baudrate = LaunchConfiguration("imu_baudrate")
    imu_topic = LaunchConfiguration("imu_topic")
    imu_frame_id = LaunchConfiguration("imu_frame_id")
    ekf_local_params_file = LaunchConfiguration("ekf_local_params_file")
    ekf_global_params_file = LaunchConfiguration("ekf_global_params_file")
    enable_detour_manager = LaunchConfiguration("enable_detour_manager")
    enable_collision_monitor = LaunchConfiguration("enable_collision_monitor")
    use_fast_livox_obstacle_filter = LaunchConfiguration("use_fast_livox_obstacle_filter")
    livox_obstacle_output_stamp_mode = LaunchConfiguration("livox_obstacle_output_stamp_mode")
    resample_interval = LaunchConfiguration("resample_interval")

    return LaunchDescription([
        SetEnvironmentVariable("RMW_FASTRTPS_USE_SHM", "0"),
        DeclareLaunchArgument(
            "scout_setup_bash",
            default_value="/home/tom/Downloads/zdw/ros2_ws/install/setup.bash",
        ),
        DeclareLaunchArgument("scout_can_interface", default_value="can0"),
        DeclareLaunchArgument("scout_is_scout_mini", default_value="true"),
        DeclareLaunchArgument("scout_is_omni_wheel", default_value="false"),
        DeclareLaunchArgument(
            "imu_port",
            default_value="/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0",
        ),
        DeclareLaunchArgument("imu_baudrate", default_value="921600"),
        DeclareLaunchArgument("imu_topic", default_value="/imu"),
        DeclareLaunchArgument("imu_frame_id", default_value="imu_link"),
        DeclareLaunchArgument("ekf_local_params_file", default_value=ekf_local_default),
        DeclareLaunchArgument("ekf_global_params_file", default_value=ekf_global_default),
        DeclareLaunchArgument("enable_detour_manager", default_value="true"),
        DeclareLaunchArgument("enable_collision_monitor", default_value="true"),
        DeclareLaunchArgument("use_fast_livox_obstacle_filter", default_value="true"),
        DeclareLaunchArgument("livox_obstacle_output_stamp_mode", default_value="cloud"),
        DeclareLaunchArgument("resample_interval", default_value="0.2"),
        Node(
            package="pb2025_gnss_nav_adapter",
            executable="n100_imu_driver.py",
            name="n100_imu_driver",
            output="screen",
            respawn=True,
            respawn_delay=2.0,
            parameters=[{
                "port": imu_port,
                "baudrate": imu_baudrate,
                "topic": imu_topic,
                "frame_id": imu_frame_id,
            }],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="n100_imu_static_tf",
            arguments=[
                "--x", "0.0",
                "--y", "0.0",
                "--z", "0.0",
                "--roll", "0.0",
                "--pitch", "0.0",
                "--yaw", "0.0",
                "--frame-id", "base_footprint",
                "--child-frame-id", imu_frame_id,
            ],
        ),
        Node(
            package="pb2025_gnss_nav_adapter",
            executable="b_bringup_supervisor.py",
            name="b_bringup_supervisor",
            output="screen",
            parameters=[{
                "scout_setup_bash": scout_setup_bash,
                "scout_can_interface": scout_can_interface,
                "scout_is_scout_mini": scout_is_scout_mini,
                "scout_is_omni_wheel": scout_is_omni_wheel,
                "imu_topic": imu_topic,
                "ekf_local_params_file": ekf_local_params_file,
                "ekf_global_params_file": ekf_global_params_file,
                "publish_livox_imu_static_tf": False,
                "require_localization_ready": True,
                "enable_detour_manager": enable_detour_manager,
                "enable_collision_monitor": enable_collision_monitor,
                "use_fast_livox_obstacle_filter": use_fast_livox_obstacle_filter,
                "livox_obstacle_output_stamp_mode": livox_obstacle_output_stamp_mode,
                "resample_interval": resample_interval,
            }],
        ),
    ])
