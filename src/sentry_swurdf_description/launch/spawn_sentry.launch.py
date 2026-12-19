#!/usr/bin/env python3
"""Spawn the Gazebo sentry and publish its ROS 2 description/joint states."""

import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("sentry_swurdf_description")
    urdf_path = os.path.join(pkg_share, "urdf", "sentry_gazebo_step_calibrated.urdf")
    sdf_path = os.path.join(pkg_share, "urdf", "sentry_gazebo.sdf")
    bridge_config = os.path.join(pkg_share, "config", "sentry_ros_gz_bridge.yaml")
    robot_description = Path(urdf_path).read_text(encoding="utf-8")
    correct_pkg_share = get_package_share_directory("sentry_swurdf")
    correct_urdf_path = os.path.join(
        correct_pkg_share, "urdf", "sentry_swURDF_gazebo.urdf"
    )
    correct_robot_description = Path(correct_urdf_path).read_text(encoding="utf-8")

    # Gazebo Fortress does not consistently resolve model:// mesh URIs for a
    # model inserted through ros_gz_sim/create.  Rewrite only the temporary
    # spawn copy to plain absolute paths based on this installation's share
    # directory.  Fortress 6.18 does not decode percent-encoded Chinese
    # filenames produced by Path.as_uri().  The checked-in SDF stays
    # relocatable; no /home/yugui path is hard-coded.
    sdf_root = ET.parse(sdf_path).getroot()
    model_prefix = "model://sentry_swurdf_description/"
    for uri in sdf_root.findall(".//mesh/uri"):
        if not uri.text or not uri.text.startswith(model_prefix):
            continue
        relative_path = uri.text[len(model_prefix):]
        uri.text = str((Path(pkg_share) / relative_path).resolve())
    resolved_sdf_path = os.path.join(
        tempfile.gettempdir(), f"sentry_gazebo_resolved_{os.getpid()}.sdf"
    )
    ET.ElementTree(sdf_root).write(
        resolved_sdf_path, encoding="utf-8", xml_declaration=True
    )

    declare_use_confirmed_urdf = DeclareLaunchArgument(
        "use_confirmed_urdf",
        default_value="true",
        description=(
            "Use sentry_swurdf's confirmed visual model with isolated Gazebo/Nav "
            "frame adapters and joint-state mapping. Set false for the legacy URDF."
        ),
    )
    declare_world_name = DeclareLaunchArgument(
        "world_name",
        default_value="default",
        description="Gazebo world name used by ros_gz_sim/create.",
    )
    declare_x = DeclareLaunchArgument("x", default_value="0.0")
    declare_y = DeclareLaunchArgument("y", default_value="0.0")
    declare_z = DeclareLaunchArgument(
        "z",
        default_value="0.277",
        description=(
            "Root height. Use 0.277 for the RMU 2025 field floor (z=0.2); "
            "use 0.077 for a z=0 ground plane."
        ),
    )
    declare_yaw = DeclareLaunchArgument("yaw", default_value="0.0")
    declare_bridge_clock = DeclareLaunchArgument(
        "bridge_clock",
        default_value="true",
        description="Set false when another launch already bridges /clock.",
    )
    declare_pitch_controller = DeclareLaunchArgument(
        "pitch_linkage_control",
        default_value="true",
        description="Coordinate the GM6020_2/crank/coupler/pitch Gazebo joints.",
    )
    declare_odom_tf = DeclareLaunchArgument(
        "odom_tf_broadcast",
        default_value="true",
        description="Broadcast flat odom -> base_footprint from /odom.",
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_sentry",
        output="screen",
        arguments=[
            "-world",
            LaunchConfiguration("world_name"),
            "-file",
            resolved_sdf_path,
            "-name",
            "sentry",
            "-allow_renaming",
            "false",
            "-x",
            LaunchConfiguration("x"),
            "-y",
            LaunchConfiguration("y"),
            "-z",
            LaunchConfiguration("z"),
            "-Y",
            LaunchConfiguration("yaw"),
        ],
    )

    legacy_robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="sentry_robot_state_publisher",
        output="screen",
        condition=UnlessCondition(LaunchConfiguration("use_confirmed_urdf")),
        parameters=[
            {
                "use_sim_time": True,
                "robot_description": robot_description,
            }
        ],
    )

    confirmed_robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="sentry_robot_state_publisher",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_confirmed_urdf")),
        parameters=[
            {
                "use_sim_time": True,
                "robot_description": correct_robot_description,
            }
        ],
        remappings=[("joint_states", "/joint_states_correct")],
    )

    correct_joint_adapter = Node(
        package="sentry_swurdf",
        executable="joint_adapter.py",
        name="correct_urdf_joint_adapter",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_confirmed_urdf")),
        parameters=[
            {
                "use_sim_time": True,
                "urdf_path": correct_urdf_path,
            }
        ],
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="sentry_ros_gz_bridge",
        output="screen",
        parameters=[{"config_file": bridge_config, "use_sim_time": True}],
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="sentry_clock_bridge",
        output="screen",
        condition=IfCondition(LaunchConfiguration("bridge_clock")),
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        parameters=[{"use_sim_time": True}],
    )

    pitch_controller = Node(
        package="sentry_swurdf_description",
        executable="gazebo_pitch_controller.py",
        name="gazebo_pitch_controller",
        output="screen",
        condition=IfCondition(LaunchConfiguration("pitch_linkage_control")),
        parameters=[{"use_sim_time": True}],
    )

    odom_tf_broadcaster = Node(
        package="sentry_swurdf_description",
        executable="odom_tf_broadcaster.py",
        name="sentry_odom_tf_broadcaster",
        output="screen",
        condition=IfCondition(LaunchConfiguration("odom_tf_broadcast")),
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription(
        [
            declare_use_confirmed_urdf,
            declare_world_name,
            declare_x,
            declare_y,
            declare_z,
            declare_yaw,
            declare_bridge_clock,
            declare_pitch_controller,
            declare_odom_tf,
            spawn,
            legacy_robot_state_publisher,
            confirmed_robot_state_publisher,
            correct_joint_adapter,
            bridge,
            clock_bridge,
            pitch_controller,
            odom_tf_broadcaster,
        ]
    )
