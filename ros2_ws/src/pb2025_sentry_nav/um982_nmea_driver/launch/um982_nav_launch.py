#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS2 Humble launch file for UM982 NMEA driver.

功能：
- 启动 um982_nmea_driver_node
- 支持通过 launch 参数配置串口、波特率、frame_id 等
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    # ---------- Launch arguments ----------
    port_arg = DeclareLaunchArgument(
        "port",
        default_value="/dev/ttyUSB1",
        description="Serial port device, e.g. /dev/ttyUSB1",
    )
    baud_arg = DeclareLaunchArgument(
        "baud",
        default_value="115200",
        description="Serial baud rate, e.g. 115200",
    )
    frame_id_arg = DeclareLaunchArgument(
        "frame_id",
        default_value="gps_link",
        description="Frame id for NavSatFix header.frame_id",
    )
    base_frame_id_arg = DeclareLaunchArgument(
        "base_frame_id",
        default_value="base_link",
        description="Frame id for velocity (TwistStamped) header.frame_id",
    )
    use_ellipsoid_height_arg = DeclareLaunchArgument(
        "use_ellipsoid_height",
        default_value="true",
        description="If true: altitude = MSL + geoid_sep; else: use MSL altitude",
    )
    publish_static_tf_arg = DeclareLaunchArgument(
        "publish_static_tf",
        default_value="true",
        description="Publish a static TF from base_frame_id to frame_id",
    )
    gps_offset_x_arg = DeclareLaunchArgument(
        "gps_offset_x",
        default_value="0.0",
        description="Static TF translation x from base_frame_id to frame_id",
    )
    gps_offset_y_arg = DeclareLaunchArgument(
        "gps_offset_y",
        default_value="0.0",
        description="Static TF translation y from base_frame_id to frame_id",
    )
    gps_offset_z_arg = DeclareLaunchArgument(
        "gps_offset_z",
        default_value="0.0",
        description="Static TF translation z from base_frame_id to frame_id",
    )
    gps_roll_arg = DeclareLaunchArgument(
        "gps_roll",
        default_value="0.0",
        description="Static TF roll from base_frame_id to frame_id in radians",
    )
    gps_pitch_arg = DeclareLaunchArgument(
        "gps_pitch",
        default_value="0.0",
        description="Static TF pitch from base_frame_id to frame_id in radians",
    )
    gps_yaw_arg = DeclareLaunchArgument(
        "gps_yaw",
        default_value="0.0",
        description="Static TF yaw from base_frame_id to frame_id in radians",
    )
    publish_diag_arg = DeclareLaunchArgument(
        "publish_diag",
        default_value="true",
        description="Publish /gps/diag (diagnostic_msgs/DiagnosticArray)",
    )
    log_throttle_sec_arg = DeclareLaunchArgument(
        "log_throttle_sec",
        default_value="1.0",
        description="Throttle seconds for printing GGA status logs",
    )

    # ---------- Node ----------
    um982_node = Node(
        package="um982_nmea_driver",
        executable="um982_nmea_driver_node",
        name="um982_nmea_driver",
        output="screen",
        parameters=[
            {
                "port": LaunchConfiguration("port"),
                "baud": LaunchConfiguration("baud"),
                "frame_id": LaunchConfiguration("frame_id"),
                "base_frame_id": LaunchConfiguration("base_frame_id"),
                "use_ellipsoid_height": LaunchConfiguration("use_ellipsoid_height"),
                "publish_diag": LaunchConfiguration("publish_diag"),
                "log_throttle_sec": LaunchConfiguration("log_throttle_sec"),
            }
        ],
        # 需要的话可加 remappings
        # remappings=[
        #     ("/gps/fix", "/gps/fix"),
        # ],
    )

    static_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="um982_static_tf",
        condition=IfCondition(LaunchConfiguration("publish_static_tf")),
        arguments=[
            "--x",
            LaunchConfiguration("gps_offset_x"),
            "--y",
            LaunchConfiguration("gps_offset_y"),
            "--z",
            LaunchConfiguration("gps_offset_z"),
            "--roll",
            LaunchConfiguration("gps_roll"),
            "--pitch",
            LaunchConfiguration("gps_pitch"),
            "--yaw",
            LaunchConfiguration("gps_yaw"),
            "--frame-id",
            LaunchConfiguration("base_frame_id"),
            "--child-frame-id",
            LaunchConfiguration("frame_id"),
        ],
    )

    return LaunchDescription(
        [
            port_arg,
            baud_arg,
            frame_id_arg,
            base_frame_id_arg,
            use_ellipsoid_height_arg,
            publish_static_tf_arg,
            gps_offset_x_arg,
            gps_offset_y_arg,
            gps_offset_z_arg,
            gps_roll_arg,
            gps_pitch_arg,
            gps_yaw_arg,
            publish_diag_arg,
            log_throttle_sec_arg,
            um982_node,
            static_tf_node,
        ]
    )
