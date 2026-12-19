#!/usr/bin/env python3
"""Standalone empty-ground Gazebo test; does not require rmu_gazebo_simulator."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression, TextSubstitution


def generate_launch_description():
    pkg_sentry = get_package_share_directory("sentry_swurdf_description")
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")
    world_path = os.path.join(pkg_sentry, "worlds", "empty.sdf")

    declare_x = DeclareLaunchArgument("x", default_value="0.0")
    declare_y = DeclareLaunchArgument("y", default_value="0.0")
    declare_z = DeclareLaunchArgument(
        "z",
        default_value="0.077",
        description="Root height for a z=0 ground plane (wheel bottom ~0.077 m below root).",
    )
    declare_yaw = DeclareLaunchArgument("yaw", default_value="0.0")
    declare_gui = DeclareLaunchArgument(
        "gui", default_value="true", description="Set false for headless server only."
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_version": "6",
            "on_exit_shutdown": "true",
            "gz_args": [
                world_path,
                TextSubstitution(text=" -r --render-engine ogre"),
                PythonExpression(
                    [
                        "' -s' if '",
                        LaunchConfiguration("gui"),
                        "'.lower() in ('false', '0') else ''",
                    ]
                ),
            ],
        }.items(),
    )
    spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_sentry, "launch", "spawn_sentry.launch.py")
        ),
        launch_arguments={
            "x": LaunchConfiguration("x"),
            "y": LaunchConfiguration("y"),
            "z": LaunchConfiguration("z"),
            "yaw": LaunchConfiguration("yaw"),
            "bridge_clock": "true",
        }.items(),
    )
    return LaunchDescription(
        [declare_x, declare_y, declare_z, declare_yaw, declare_gui, gazebo, spawn]
    )
