from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Launch the integrated detour-follow chain with safer startup ordering."""
    return LaunchDescription(
        [
            Node(
                package="detour_follow_path",
                executable="detour_follow_path_node",
                name="path_to_follow_path_node",
                output="screen",
                parameters=[
                    {
                        "path_topic": "/vizanti_waypoints_path",
                        "action_name": "/follow_path",
                        "controller_id": "FollowPath",
                        "goal_checker_id": "general_goal_checker",
                        "progress_checker_id": "progress_checker",
                        "robot_base_frame": "gimbal_yaw_fake",
                        "resume_selected_on_detour_release": True,
                    }
                ],
            ),
            TimerAction(
                period=3.0,
                actions=[
                    Node(
                        package="detour_manager",
                        executable="detour_manager_node",
                        name="detour_manager",
                        output="screen",
                        parameters=[
                            {
                                "use_sim_time": False,
                                "robot_base_frame": "gimbal_yaw_fake",
                                "takeover_cancel_all_goals": False,
                                "ref_viz_topic": "/vizanti_waypoints_path",
                                "ref_lib_topic": "/traj_preview",
                            },
                            "/home/tom/Downloads/ros2_ws/src/pb2025_sentry_nav/detour_manager/config/detour_manager.yaml",
                        ],
                    )
                ],
            ),
        ]
    )
