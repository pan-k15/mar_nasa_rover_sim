"""Launch the Mars Rover task nodes."""

from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("robot_tasks")
    use_sim_time = LaunchConfiguration("use_sim_time", default="true")

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),

        Node(
            package="robot_tasks",
            executable="rover_navigator",
            name="rover_navigator",
            parameters=[
                str(Path(pkg) / "config" / "navigator_params.yaml"),
                {"use_sim_time": use_sim_time},
            ],
            output="screen",
        ),
    ])
