from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory("gps_path_toolkit"),
        "param",
        "gps_path_toolkit.yaml",
    )

    node = Node(
        package="gps_path_toolkit",
        executable="gps_path_publisher.py",
        name="gps_path_publisher",
        output="screen",
        parameters=[params],
    )

    return LaunchDescription([node])
