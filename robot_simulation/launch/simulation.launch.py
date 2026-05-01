"""
Full Mars Rover simulation launch:
  GazeboSim Harmonic  →  ros_gz_bridge  →  ros2_control  →  RViz2
"""

import os
import shutil
import subprocess
import tempfile
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ── Package paths ───────────────────────────────────────────────────────
    sim_pkg  = get_package_share_directory("robot_simulation")
    desc_pkg = get_package_share_directory("robot_description")
    gz_pkg   = get_package_share_directory("ros_gz_sim")

    # ── URDF (for robot_state_publisher / ROS TF) ───────────────────────────
    xacro_file = Path(desc_pkg) / "urdf" / "mars_rover.urdf.xacro"
    robot_description = xacro.process_file(str(xacro_file)).toxml()

    # ── SDF (for Gazebo spawning) ────────────────────────────────────────────
    # Gazebo's internal URDF→SDF converter drops the text content of custom
    # plugin child elements (including <parameters>), so gz_ros2_control never
    # sees the params-file path. Pre-convert with `gz sdf -p` which preserves
    # the element correctly, then spawn from the SDF string directly.
    with tempfile.NamedTemporaryFile(suffix=".urdf", mode="w", delete=False) as f:
        f.write(robot_description)
        urdf_tmp = f.name
    try:
        result = subprocess.run(
            ["gz", "sdf", "-p", urdf_tmp],
            capture_output=True, text=True, check=True,
        )
        robot_sdf = result.stdout
    finally:
        os.unlink(urdf_tmp)

    # ── Launch arguments ─────────────────────────────────────────────────────
    world_arg = DeclareLaunchArgument(
        "world",
        default_value=str(Path(sim_pkg) / "worlds" / "mars_surface.sdf"),
        description="Full path to GazeboSim world file",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz", default_value="true", description="Launch RViz2"
    )
    x_arg = DeclareLaunchArgument("x_pose", default_value="0.0")
    y_arg = DeclareLaunchArgument("y_pose", default_value="0.0")
    z_arg = DeclareLaunchArgument("z_pose", default_value="0.2")

    world    = LaunchConfiguration("world")
    use_rviz = LaunchConfiguration("use_rviz")
    x_pose   = LaunchConfiguration("x_pose")
    y_pose   = LaunchConfiguration("y_pose")
    z_pose   = LaunchConfiguration("z_pose")

    # ── SDF path workaround ──────────────────────────────────────────────────
    # ros2_control's determine_controller_node_options silently drops any CM
    # NodeOptions arg whose value string contains "robot_description" (it was
    # meant to filter namespace remaps). The yaml install path passes through
    # robot_description/, so the --params-file path gets stripped, leaving the
    # flag consuming the next arg (-p) as the filename. Copy to /tmp to keep
    # the path neutral.
    #
    # IMPORTANT: this replacement must happen BEFORE spawn_rover is constructed,
    # because Python strings are immutable — assigning robot_sdf after the Node
    # is built has no effect on the arguments list already captured by the Node.
    ctrl_params_src = str(Path(desc_pkg) / "config" / "ros2_control.yaml")
    ctrl_params = "/tmp/mars_rover_ros2_control.yaml"
    shutil.copy(ctrl_params_src, ctrl_params)
    robot_sdf = robot_sdf.replace(ctrl_params_src, ctrl_params)

    # ── GazeboSim Harmonic ───────────────────────────────────────────────────
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(gz_pkg) / "launch" / "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": ["-r -v4 ", world]}.items(),
    )

    # ── robot_state_publisher ────────────────────────────────────────────────
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": True,
        }],
    )

    # ── Spawn rover in Gazebo from pre-converted SDF ─────────────────────────
    # Constructed AFTER robot_sdf.replace() so the /tmp path is baked in.
    spawn_rover = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name",   "mars_rover",
            "-string", robot_sdf,
            "-x",      x_pose,
            "-y",      y_pose,
            "-z",      z_pose,
        ],
        output="screen",
    )

    # ── ros_gz_bridge ────────────────────────────────────────────────────────
    bridge_config = str(Path(sim_pkg) / "config" / "ros_gz_bridge.yaml")
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"config_file": bridge_config}],
        output="screen",
    )

    # ── cmd_vel relay ────────────────────────────────────────────────────────
    # diff_drive_controller (use_stamped_vel=false) subscribes to
    # ~/cmd_vel_unstamped; relay /cmd_vel so teleop/nav tools work as-is.
    cmd_vel_relay = Node(
        package="topic_tools",
        executable="relay",
        name="cmd_vel_relay",
        arguments=["/cmd_vel", "/diff_drive_controller/cmd_vel_unstamped"],
        output="screen",
    )

    # ── Controller spawners ──────────────────────────────────────────────────
    jsb_spawner = TimerAction(
        period=5.0,
        actions=[Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster"],
            output="screen",
        )],
    )

    drive_spawner = TimerAction(
        period=6.0,
        actions=[Node(
            package="controller_manager",
            executable="spawner",
            arguments=["diff_drive_controller"],
            output="screen",
        )],
    )

    # ── RViz2 ────────────────────────────────────────────────────────────────
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", str(Path(sim_pkg) / "config" / "simulation.rviz")],
        condition=IfCondition(use_rviz),
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription([
        world_arg, use_rviz_arg, x_arg, y_arg, z_arg,
        gz_sim,
        rsp,
        bridge,
        cmd_vel_relay,
        TimerAction(period=2.0, actions=[spawn_rover]),
        jsb_spawner,
        drive_spawner,
        rviz,
    ])