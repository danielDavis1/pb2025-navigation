#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    pkg_dir = get_package_share_directory("pb2025_gnss_nav_adapter")
    bringup_dir = get_package_share_directory("pb2025_nav_bringup")
    nav2_params_file = LaunchConfiguration("nav2_params_file")
    ekf_local_params_file = LaunchConfiguration("ekf_local_params_file")
    ekf_global_params_file = LaunchConfiguration("ekf_global_params_file")
    gps_port = LaunchConfiguration("gps_port")
    gps_baud = LaunchConfiguration("gps_baud")
    imu_topic = LaunchConfiguration("imu_topic")
    gps_frame_id = LaunchConfiguration("gps_frame_id")
    base_frame_id = LaunchConfiguration("base_frame_id")
    gps_offset_x = LaunchConfiguration("gps_offset_x")
    gps_offset_y = LaunchConfiguration("gps_offset_y")
    gps_offset_z = LaunchConfiguration("gps_offset_z")
    gps_roll = LaunchConfiguration("gps_roll")
    gps_pitch = LaunchConfiguration("gps_pitch")
    gps_yaw = LaunchConfiguration("gps_yaw")
    imu_frame_id = LaunchConfiguration("imu_frame_id")
    lidar_frame_id = LaunchConfiguration("lidar_frame_id")
    heading_yaw_offset_deg = LaunchConfiguration("heading_yaw_offset_deg")
    publish_livox_imu_static_tf = LaunchConfiguration("publish_livox_imu_static_tf")
    publish_livox_filter_stats = LaunchConfiguration("publish_livox_filter_stats")
    localization_ready_topic = LaunchConfiguration("localization_ready_topic")
    localization_ready_status_topic = LaunchConfiguration("localization_ready_status_topic")
    localization_health_topic = LaunchConfiguration("localization_health_topic")
    localization_health_status_topic = LaunchConfiguration("localization_health_status_topic")
    gps_map_filter_status_topic = LaunchConfiguration("gps_map_filter_status_topic")
    require_localization_ready = LaunchConfiguration("require_localization_ready")
    enable_detour_manager = LaunchConfiguration("enable_detour_manager")
    enable_collision_monitor = LaunchConfiguration("enable_collision_monitor")
    use_fast_livox_obstacle_filter = LaunchConfiguration("use_fast_livox_obstacle_filter")
    livox_obstacle_output_stamp_mode = LaunchConfiguration("livox_obstacle_output_stamp_mode")
    resample_interval = LaunchConfiguration("resample_interval")
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")

    declare_prior_pcd = DeclareLaunchArgument(
        "prior_pcd_file",
        default_value="",
        description="Deprecated; kept for compatibility with older launch callers",
    )
    declare_nav2_params = DeclareLaunchArgument(
        "nav2_params_file",
        default_value=os.path.join(pkg_dir, "config", "nav2_params_gnss_followpath.yaml"),
        description="Adapter Nav2 params",
    )
    declare_ekf_local_params = DeclareLaunchArgument(
        "ekf_local_params_file",
        default_value=os.path.join(pkg_dir, "config", "robot_localization", "ekf_local.yaml"),
        description="ekf_local params file; override for diagnostics/A-B localization trials",
    )
    declare_ekf_global_params = DeclareLaunchArgument(
        "ekf_global_params_file",
        default_value=os.path.join(pkg_dir, "config", "robot_localization", "ekf_global.yaml"),
        description="ekf_global params file; override for diagnostics/A-B localization trials",
    )
    declare_gps_port = DeclareLaunchArgument(
        "gps_port",
        default_value=(
            "/dev/serial/by-id/"
            "usb-Prolific_Technology_Inc._USB-Serial_Controller_EPDNe14A312-if00-port0"
        ),
    )
    declare_gps_baud = DeclareLaunchArgument("gps_baud", default_value="115200")
    declare_imu_topic = DeclareLaunchArgument("imu_topic", default_value="/imu/data")
    declare_gps_frame = DeclareLaunchArgument("gps_frame_id", default_value="gps_link")
    declare_base_frame = DeclareLaunchArgument("base_frame_id", default_value="base_footprint")
    declare_gps_offset_x = DeclareLaunchArgument("gps_offset_x", default_value="0.0")
    declare_gps_offset_y = DeclareLaunchArgument("gps_offset_y", default_value="0.0")
    declare_gps_offset_z = DeclareLaunchArgument("gps_offset_z", default_value="0.0")
    declare_gps_roll = DeclareLaunchArgument("gps_roll", default_value="0.0")
    declare_gps_pitch = DeclareLaunchArgument("gps_pitch", default_value="0.0")
    declare_gps_yaw = DeclareLaunchArgument("gps_yaw", default_value="0.0")
    declare_imu_frame = DeclareLaunchArgument("imu_frame_id", default_value="livox_frame")
    declare_lidar_frame = DeclareLaunchArgument("lidar_frame_id", default_value="front_mid360")
    declare_body_frame = DeclareLaunchArgument(
        "body_frame_id",
        default_value="body",
        description="Deprecated; Point-LIO body frame is not used by this bringup",
    )
    declare_heading_yaw_offset = DeclareLaunchArgument(
        "heading_yaw_offset_deg",
        default_value="-167.8",
    )
    declare_publish_livox_imu_static_tf = DeclareLaunchArgument(
        "publish_livox_imu_static_tf",
        default_value="true",
    )
    declare_publish_livox_filter_stats = DeclareLaunchArgument(
        "publish_livox_filter_stats",
        default_value="false",
    )
    declare_localization_ready_topic = DeclareLaunchArgument(
        "localization_ready_topic",
        default_value="/localization_ready",
    )
    declare_localization_ready_status_topic = DeclareLaunchArgument(
        "localization_ready_status_topic",
        default_value="/localization_ready/status",
    )
    declare_localization_health_topic = DeclareLaunchArgument(
        "localization_health_topic",
        default_value="/localization_health",
    )
    declare_localization_health_status_topic = DeclareLaunchArgument(
        "localization_health_status_topic",
        default_value="/localization_health/status",
    )
    declare_gps_map_filter_status_topic = DeclareLaunchArgument(
        "gps_map_filter_status_topic",
        default_value="/gps_map_filter/status",
    )
    declare_require_localization_ready = DeclareLaunchArgument(
        "require_localization_ready",
        default_value="false",
    )
    declare_enable_detour_manager = DeclareLaunchArgument(
        "enable_detour_manager",
        default_value="true",
        description="Start detour_manager takeover node for obstacle detours",
    )
    declare_enable_collision_monitor = DeclareLaunchArgument(
        "enable_collision_monitor",
        default_value="true",
        description="Start collision_monitor and route smoothed velocity through it",
    )
    declare_use_fast_livox_obstacle_filter = DeclareLaunchArgument(
        "use_fast_livox_obstacle_filter",
        default_value="true",
        description="Use C++ /livox/lidar -> /obstacle_scan filter and bypass Python cloud filter",
    )
    declare_livox_obstacle_output_stamp_mode = DeclareLaunchArgument(
        "livox_obstacle_output_stamp_mode",
        default_value="cloud",
        description="Debug only: /obstacle_scan stamp mode for the fast Livox filter: cloud or now",
    )
    declare_resample_interval = DeclareLaunchArgument(
        "resample_interval",
        default_value="0.2",
        description="Path resampling interval in meters before sending FollowPath goals",
    )
    declare_use_sim_time = DeclareLaunchArgument("use_sim_time", default_value="false")
    declare_autostart = DeclareLaunchArgument("autostart", default_value="true")
    declare_use_respawn = DeclareLaunchArgument("use_respawn", default_value="False")
    declare_log_level = DeclareLaunchArgument("log_level", default_value="info")

    configured_nav2_params = ParameterFile(
        RewrittenYaml(
            source_file=nav2_params_file,
            param_rewrites={
                "use_sim_time": use_sim_time,
            },
            convert_types=True,
        ),
        allow_substs=True,
    )

    navsat_params = os.path.join(pkg_dir, "config", "robot_localization", "navsat_transform.yaml")
    collision_params = os.path.join(pkg_dir, "config", "collision_monitor.yaml")
    task_manager_params = os.path.join(pkg_dir, "config", "task_manager.yaml")
    lifecycle_manager_params = os.path.join(pkg_dir, "config", "lifecycle_manager.yaml")

    return LaunchDescription([
        SetEnvironmentVariable("RMW_FASTRTPS_USE_SHM", "0"),
        declare_prior_pcd,
        declare_nav2_params,
        declare_ekf_local_params,
        declare_ekf_global_params,
        declare_gps_port,
        declare_gps_baud,
        declare_imu_topic,
        declare_gps_frame,
        declare_base_frame,
        declare_gps_offset_x,
        declare_gps_offset_y,
        declare_gps_offset_z,
        declare_gps_roll,
        declare_gps_pitch,
        declare_gps_yaw,
        declare_imu_frame,
        declare_lidar_frame,
        declare_body_frame,
        declare_heading_yaw_offset,
        declare_publish_livox_imu_static_tf,
        declare_publish_livox_filter_stats,
        declare_localization_ready_topic,
        declare_localization_ready_status_topic,
        declare_localization_health_topic,
        declare_localization_health_status_topic,
        declare_gps_map_filter_status_topic,
        declare_require_localization_ready,
        declare_enable_detour_manager,
        declare_enable_collision_monitor,
        declare_use_fast_livox_obstacle_filter,
        declare_livox_obstacle_output_stamp_mode,
        declare_resample_interval,
        declare_use_sim_time,
        declare_autostart,
        declare_use_respawn,
        declare_log_level,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    bringup_dir,
                    "launch",
                    "robot_state_publisher_launch.py",
                )
            ),
            launch_arguments={
                "namespace": "",
                "use_sim_time": use_sim_time,
                "robot_name": "pb2025_sentry_robot",
            }.items(),
        ),
        Node(
            package="um982_nmea_driver",
            executable="um982_nmea_driver_node",
            name="um982_nmea_driver",
            output="screen",
            parameters=[{
                "port": gps_port,
                "baud": gps_baud,
                "frame_id": gps_frame_id,
                "base_frame_id": base_frame_id,
                "use_ellipsoid_height": True,
                "publish_diag": True,
                "log_throttle_sec": 1.0,
            }],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="gps_static_tf",
            arguments=[
                "--x", gps_offset_x,
                "--y", gps_offset_y,
                "--z", gps_offset_z,
                "--roll", gps_roll,
                "--pitch", gps_pitch,
                "--yaw", gps_yaw,
                "--frame-id", base_frame_id,
                "--child-frame-id", gps_frame_id,
            ],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="livox_static_tf",
            arguments=[
                "--x", "-0.05",
                "--y", "0.136",
                "--z", "0.538",
                "--roll", "0.0",
                "--pitch", "0.0",
                "--yaw", "0.0",
                "--frame-id", base_frame_id,
                "--child-frame-id", lidar_frame_id,
            ],
        ),
        Node(
            package="pb2025_gnss_nav_adapter",
            executable="livox_obstacle_filter.py",
            name="livox_obstacle_filter",
            output="screen",
            condition=UnlessCondition(use_fast_livox_obstacle_filter),
            parameters=[{
                "input_topic": "/livox/lidar",
                "output_topic": "/livox/obstacle_cloud",
                "target_frame": base_frame_id,
                "min_range": 0.25,
                "max_range": 8.0,
                "min_height": 0.20,
                "max_height": 1.20,
                "body_x_min": -1.0,
                "body_x_max": 0.85,
                "body_y_min": -0.75,
                "body_y_max": 0.75,
                "body_z_min": -0.25,
                "body_z_max": 1.65,
                "verbose": publish_livox_filter_stats,
            }],
        ),
        Node(
            package="pb2025_gnss_nav_adapter",
            executable="livox_obstacle_scan_filter",
            name="livox_obstacle_scan_filter",
            output="screen",
            condition=IfCondition(use_fast_livox_obstacle_filter),
            parameters=[{
                "input_topic": "/livox/lidar",
                "scan_topic": "/obstacle_scan",
                "debug_cloud_topic": "/livox/obstacle_cloud_debug",
                "target_frame": base_frame_id,
                "min_range": 0.25,
                "max_range": 8.0,
                "min_height": 0.20,
                "max_height": 1.20,
                "body_x_min": -1.0,
                "body_x_max": 0.85,
                "body_y_min": -0.75,
                "body_y_max": 0.75,
                "body_z_min": -0.25,
                "body_z_max": 1.65,
                "angle_min": -3.141592653589793,
                "angle_max": 3.141592653589793,
                "angle_increment": 0.008726646259971648,
                "scan_time": 0.05,
                "range_min": 0.3,
                "range_max": 8.0,
                "publish_debug_cloud": False,
                "stats_log_period_sec": 2.0,
                "range_persistence_sec": 0.12,
                "output_stamp_mode": livox_obstacle_output_stamp_mode,
            }],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="livox_imu_static_tf",
            condition=IfCondition(publish_livox_imu_static_tf),
            arguments=[
                "--x", "0.0",
                "--y", "0.0",
                "--z", "0.0",
                "--roll", "0.0",
                "--pitch", "0.0",
                "--yaw", "0.0",
                "--frame-id", lidar_frame_id,
                "--child-frame-id", imu_frame_id,
            ],
        ),
        Node(
            package="livox_ros_driver2",
            executable="livox_ros_driver2_node",
            name="livox_ros_driver2",
            output="screen",
            parameters=[configured_nav2_params],
        ),
        Node(
            package="pb2025_gnss_nav_adapter",
            executable="gnss_heading_to_imu.py",
            name="gnss_heading_to_imu",
            output="screen",
            parameters=[{
                "heading_topic": "/gps/heading_deg",
                "imu_topic": "/gps/heading_imu",
                "frame_id": base_frame_id,
                "heading_sigma_deg": 2.0,
                "yaw_offset_deg": heading_yaw_offset_deg,
            }],
        ),
        Node(
            package="pb2025_gnss_nav_adapter",
            executable="gps_fix_to_map_odometry.py",
            name="gps_fix_to_map_odometry",
            output="screen",
            parameters=[{
                "gps_fix_topic": "/gps/fix",
                "heading_topic": "/gps/heading_imu",
                "output_topic": "/odometry/gps_map",
                "raw_output_topic": "/odometry/gps_map_raw",
                "status_topic": gps_map_filter_status_topic,
                "base_frame_id": base_frame_id,
                "gps_frame_id": gps_frame_id,
                "map_frame_id": "map",
                "warn_throttle_sec": 5.0,
                "wait_for_gps_tf_sec": 5.0,
                "startup_stable_sample_count": 12,
                "startup_stable_step_m": 0.20,
                "ready_error_threshold_m": 0.30,
            }],
        ),
        Node(
            package="pointcloud_to_laserscan",
            executable="pointcloud_to_laserscan_node",
            name="pointcloud_to_laserscan",
            output="screen",
            condition=UnlessCondition(use_fast_livox_obstacle_filter),
            parameters=[configured_nav2_params],
            remappings=[
                ("cloud_in", "/livox/obstacle_cloud"),
                ("scan", "/obstacle_scan"),
            ],
        ),
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_local",
            output="screen",
            parameters=[ekf_local_params_file],
            remappings=[
                ("/imu/data", imu_topic),
                ("odometry/filtered", "/odometry/local"),
                ("set_pose", "/ekf_local/set_pose"),
            ],
        ),
        Node(
            package="robot_localization",
            executable="navsat_transform_node",
            name="navsat_transform",
            output="screen",
            parameters=[navsat_params],
            remappings=[
                ("imu", "/gps/heading_imu"),
                ("gps/fix", "/gps/fix"),
                ("odometry/filtered", "/odometry/local"),
                ("odometry/gps", "/odometry/gps"),
            ],
        ),
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_global",
            output="screen",
            parameters=[ekf_global_params_file],
            remappings=[
                ("/imu/data", imu_topic),
                ("odometry/filtered", "/odometry/global"),
                ("set_pose", "/ekf_global/set_pose"),
            ],
        ),
        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            respawn=use_respawn,
            respawn_delay=2.0,
            parameters=[configured_nav2_params],
            remappings=[("cmd_vel", "cmd_vel_controller")],
            arguments=["--ros-args", "--log-level", log_level],
        ),
        Node(
            package="nav2_smoother",
            executable="smoother_server",
            name="smoother_server",
            output="screen",
            respawn=use_respawn,
            respawn_delay=2.0,
            parameters=[configured_nav2_params],
            remappings=[
                ("cmd_vel", "cmd_vel_behavior"),
            ],
            arguments=["--ros-args", "--log-level", log_level],
        ),
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            respawn=use_respawn,
            respawn_delay=2.0,
            parameters=[configured_nav2_params],
            arguments=["--ros-args", "--log-level", log_level],
        ),
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            respawn=use_respawn,
            respawn_delay=2.0,
            parameters=[configured_nav2_params],
            remappings=[("cmd_vel", "cmd_vel_behavior")],
            arguments=["--ros-args", "--log-level", log_level],
        ),
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            respawn=use_respawn,
            respawn_delay=2.0,
            parameters=[configured_nav2_params],
            remappings=[("cmd_vel", "cmd_vel_nav2_result")],
            arguments=["--ros-args", "--log-level", log_level],
        ),
        Node(
            package="nav2_waypoint_follower",
            executable="waypoint_follower",
            name="waypoint_follower",
            output="screen",
            respawn=use_respawn,
            respawn_delay=2.0,
            parameters=[configured_nav2_params],
            arguments=["--ros-args", "--log-level", log_level],
        ),
        Node(
            package="nav2_velocity_smoother",
            executable="velocity_smoother",
            name="velocity_smoother",
            output="screen",
            respawn=use_respawn,
            respawn_delay=2.0,
            condition=IfCondition(enable_collision_monitor),
            parameters=[configured_nav2_params],
            remappings=[
                ("cmd_vel", "cmd_vel_controller"),
                ("cmd_vel_smoothed", "cmd_vel_nav2_result"),
            ],
            arguments=["--ros-args", "--log-level", log_level],
        ),
        Node(
            package="nav2_velocity_smoother",
            executable="velocity_smoother",
            name="velocity_smoother",
            output="screen",
            respawn=use_respawn,
            respawn_delay=2.0,
            condition=UnlessCondition(enable_collision_monitor),
            parameters=[configured_nav2_params],
            remappings=[
                ("cmd_vel", "cmd_vel_controller"),
                ("cmd_vel_smoothed", "cmd_vel"),
            ],
            arguments=["--ros-args", "--log-level", log_level],
        ),
        Node(
            package="nav2_collision_monitor",
            executable="collision_monitor",
            name="collision_monitor",
            output="screen",
            respawn=use_respawn,
            respawn_delay=2.0,
            condition=IfCondition(enable_collision_monitor),
            parameters=[collision_params],
            arguments=["--ros-args", "--log-level", log_level],
        ),
        Node(
            package="pb2025_gnss_nav_adapter",
            executable="nav_stack_manager.py",
            name="nav_stack_manager",
            output="screen",
            condition=IfCondition(enable_collision_monitor),
            parameters=[lifecycle_manager_params],
        ),
        Node(
            package="pb2025_gnss_nav_adapter",
            executable="nav_stack_manager.py",
            name="nav_stack_manager",
            output="screen",
            condition=UnlessCondition(enable_collision_monitor),
            parameters=[{
                "managed_nodes": [
                    "/controller_server",
                    "/smoother_server",
                    "/planner_server",
                    "/behavior_server",
                    "/bt_navigator",
                    "/waypoint_follower",
                    "/velocity_smoother",
                ],
                "wait_service_timeout_sec": 20.0,
                "transition_timeout_sec": 8.0,
                "retry_period_sec": 1.0,
                "settle_period_sec": 0.5,
            }],
        ),
        Node(
            package="pb2025_gnss_nav_adapter",
            executable="localization_ready_gate.py",
            name="localization_ready_gate",
            output="screen",
            condition=IfCondition(require_localization_ready),
            parameters=[{
                "ready_topic": localization_ready_topic,
                "status_topic": localization_ready_status_topic,
                "health_topic": localization_health_topic,
                "health_status_topic": localization_health_status_topic,
                "gps_map_filter_status_topic": gps_map_filter_status_topic,
                "require_gps_map_filter_ready": True,
                "gps_map_filter_error_threshold_m": 0.30,
                "gps_map_filter_ready_hold_count": 3,
                "gps_map_odom_topic": "/odometry/gps_map",
                "require_global_gps_map_consistency": True,
                "global_gps_map_error_threshold_m": 0.50,
                "global_gps_map_ready_hold_count": 3,
                "enable_global_pose_seed": True,
                "global_set_pose_topic": "/ekf_global/set_pose",
                "global_pose_seed_error_threshold_m": 0.75,
                "global_pose_seed_max_attempts": 3,
                "global_pose_seed_cooldown_sec": 2.0,
                "global_pose_seed_max_speed_mps": 0.10,
                "map_odom_step_threshold_m": 0.05,
                "map_odom_ready_hold_count": 3,
                "runtime_map_odom_step_warn_m": 0.20,
                "runtime_gps_map_filter_error_warn_m": 0.70,
                "runtime_global_gps_map_error_warn_m": 1.00,
                "runtime_health_warning_hold_count": 3,
                "imu_topic": imu_topic,
                "base_frame": base_frame_id,
                "expected_sensor_scan_publishers": 0,
                "check_lifecycle": False,
            }],
        ),
        Node(
            package="pb2025_gnss_nav_adapter",
            executable="route_task_manager.py",
            name="route_task_manager",
            output="screen",
            parameters=[task_manager_params],
        ),
        Node(
            package="pb2025_gnss_nav_adapter",
            executable="vizanti_followpath_bridge.py",
            name="path_to_follow_path_node",
            output="screen",
            parameters=[{
                "path_topic": "/vizanti_waypoints_path",
                "action_name": "/follow_path",
                "start_topic": "/traj_execute_selected",
                "controller_id": "FollowPath",
                "goal_checker_id": "general_goal_checker",
                "robot_base_frame": "base_footprint",
                "start_from_closest_waypoint": True,
                "detour_active_topic": "/detour_manager/active",
                "traj_preview_topic": "/traj_preview",
                "localization_ready_topic": localization_ready_topic,
                "require_localization_ready": require_localization_ready,
                "resample_interval": resample_interval,
            }],
        ),
        Node(
            package="detour_manager",
            executable="detour_manager_node",
            name="detour_manager",
            output="screen",
            condition=IfCondition(enable_detour_manager),
            parameters=[
                os.path.join(
                    get_package_share_directory("detour_manager"),
                    "config",
                    "detour_manager.yaml",
                ),
                {
                    "use_sim_time": False,
                    "global_frame": "map",
                    "robot_base_frame": "base_footprint",
                    "takeover_cancel_all_goals": True,
                    "ref_viz_topic": "/vizanti_waypoints_path",
                    "ref_lib_topic": "/traj_preview",
                },
            ],
        ),
    ])
