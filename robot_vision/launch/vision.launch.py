"""Launch the full Mars Rover vision stack."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    pkg = get_package_share_directory("robot_vision")
    use_sim_time = LaunchConfiguration("use_sim_time", default="true")

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),

        # Obstacle detection from LiDAR
        Node(
            package="robot_vision",
            executable="obstacle_detector",
            name="obstacle_detector",
            parameters=[
                str(Path(pkg) / "config" / "vision_params.yaml"),
                {"use_sim_time": use_sim_time},
            ],
            output="screen",
        ),

        # Rock classifier (Python / OpenCV)
        Node(
            package="robot_vision",
            executable="rock_classifier.py",
            name="rock_classifier",
            parameters=[{"use_sim_time": use_sim_time}],
            output="screen",
        ),

        # Terrain segmentation
        Node(
            package="robot_vision",
            executable="terrain_segmentation.py",
            name="terrain_segmenter",
            parameters=[{"use_sim_time": use_sim_time}],
            output="screen",
        ),

        # image_transport republisher (for compressed topics over low-bandwidth)
        Node(
            package="image_transport",
            executable="republish",
            name="camera_republish",
            arguments=["raw", "compressed"],
            remappings=[
                ("in",  "/camera/image_raw"),
                ("out", "/camera/image_compressed"),
            ],
            parameters=[{"use_sim_time": use_sim_time}],
        ),
    ])
