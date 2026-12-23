from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            Node(
                package="detour_manager",
                executable="detour_manager_node",
                name="detour_manager",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": False,
                    },
                    # 你也可以换成绝对路径
                    "/home/tom/Downloads/ros2_ws/src/pb2025_sentry_nav/detour_manager/config/detour_manager.yaml",
                ],
            ),
        ]
    )
