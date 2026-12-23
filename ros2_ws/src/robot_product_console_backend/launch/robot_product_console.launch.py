import launch
import launch_ros.actions


def generate_launch_description():
    port = launch.substitutions.LaunchConfiguration("port", default="5055")
    vizanti_port = launch.substitutions.LaunchConfiguration("vizanti_port", default="5000")
    robot_id = launch.substitutions.LaunchConfiguration("robot_id", default="scout-01")
    map_name = launch.substitutions.LaunchConfiguration("map_name", default="yuanqu")
    robot_config_path = launch.substitutions.LaunchConfiguration(
        "robot_config_path", default="/home/tom/Downloads/robot_config0430.json"
    )

    console_node = launch_ros.actions.Node(
        package="robot_product_console_backend",
        executable="server.py",
        name="robot_product_console_backend",
        output="screen",
        parameters=[
            {"host": "0.0.0.0"},
            {"port": port},
            {"vizanti_port": vizanti_port},
            {"vizanti_path": "/"},
            {"robot_id": robot_id},
            {"map_name": map_name},
            {"robot_config_path": robot_config_path},
            {"allow_remote_task_dispatch": True},
            {"default_speed": 0.6},
            {"auto_detour_enabled": True},
            {"goal_topic": "/goal_pose"},
            {"pause_topic": "/pause_follow_path"},
            {"resume_topic": "/resume_follow_path"},
            {"stop_topic": "/stop_follow_path"},
            {"clear_topic": "/traj_clear_selected"},
            {"traj_next_topic": "/traj_next"},
            {"traj_execute_topic": "/traj_execute_selected"},
            {"cmd_vel_topic": "/cmd_vel"},
        ],
    )

    return launch.LaunchDescription([console_node])
