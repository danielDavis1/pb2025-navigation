#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    port = LaunchConfiguration("port")
    baudrate = LaunchConfiguration("baudrate")
    topic = LaunchConfiguration("topic")
    frame_id = LaunchConfiguration("frame_id")

    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="/dev/ttyUSB1"),
        DeclareLaunchArgument("baudrate", default_value="921600"),
        DeclareLaunchArgument("topic", default_value="/imu"),
        DeclareLaunchArgument("frame_id", default_value="imu_link"),
        Node(
            package="pb2025_gnss_nav_adapter",
            executable="n100_imu_driver.py",
            name="n100_imu_driver",
            output="screen",
            parameters=[{
                "port": port,
                "baudrate": baudrate,
                "topic": topic,
                "frame_id": frame_id,
            }],
        ),
    ])
