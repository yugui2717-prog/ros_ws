# SPDX-License-Identifier: Apache-2.0
"""Run Nav2 on a fresh MID360 occupancy grid, sharing the driver, LIO and serial port."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    share = get_package_share_directory("mid360_mapping")
    bringup = get_package_share_directory("pb2025_nav_bringup")
    # The grid and the navigation cloud must have the same floor height.
    nav_params = RewrittenYaml(
        source_file=LaunchConfiguration("params_file"),
        param_rewrites={"loam_interface.ros__parameters.imu_height": LaunchConfiguration("imu_height")},
        convert_types=True,
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            "rviz_config_file", default_value=os.path.join(share, "rviz", "navigation.rviz")
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(bringup, "config", "reality", "nav2_params.yaml"),
        ),
        DeclareLaunchArgument(
            "serial_mode", default_value="receive_only",
            choices=["control", "receive_only", "external", "fixed"],
            description="Use control for guarded serial output during navigation tests",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "grid.launch.py"))
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup, "launch", "rm_navigation_reality_launch.py")
            ),
            launch_arguments={
                "slam": "true",
                "slam_external_map": "true",
                "params_file": nav_params,
                "serial_mode": LaunchConfiguration("serial_mode"),
            }.items(),
        ),
    ])
