# SPDX-License-Identifier: Apache-2.0
"""Project already registered Point-LIO clouds onto the shared map frame."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    grid_options = {
        "resolution": ("0.05", "Grid resolution in meters per cell"),
        "map_size": ("40.0", "Side length in meters, centered on the initial IMU"),
        "imu_height": ("0.31", "MID360 IMU height above the floor in meters"),
        "min_height": ("0.08", "Minimum obstacle height above the floor in meters"),
        "max_height": ("1.0", "Maximum obstacle height above the floor in meters"),
        "min_range": ("0.4", "Minimum horizontal distance in meters"),
        "max_range": ("12.0", "Maximum horizontal distance in meters"),
        "max_tilt_deg": ("12.0", "Pause above this tilt from startup, zero to disable"),
        "max_z_change": ("0.08", "Pause above this IMU height change in meters, zero to disable"),
    }
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            *[
                DeclareLaunchArgument(
                    name, default_value=default, description=description
                )
                for name, (default, description) in grid_options.items()
            ],
            Node(
                package="mid360_mapping",
                executable="mid360_grid",
                parameters=[
                    {
                        name: ParameterValue(
                            LaunchConfiguration(name), value_type=float
                        )
                        for name in grid_options
                    },
                    {"use_sim_time": sim_time},
                ],
                output="screen",
            ),
        ]
    )
