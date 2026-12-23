from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Launch path_to_follow_path_node with default parameters."""
    return LaunchDescription(
        [
            Node(
                package="path_to_follow_path",
                executable="path_to_follow_path_node",
                name="path_to_follow_path_node",
                output="screen",
                parameters=[
                    {
                        "path_topic": "/vizanti_waypoints_path",
                        "action_name": "/follow_path",
                        "controller_id": "FollowPath",
                        "goal_checker_id": "general_goal_checker",
                        "progress_checker_id": "progress_checker",
                    }
                ],
            ),
        ]
    )
