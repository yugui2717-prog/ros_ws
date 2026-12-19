# SPDX-License-Identifier: Apache-2.0
"""MID360 mapping with optional receive-only gimbal feedback. No motion commands."""

import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable,
)
from launch.conditions import IfCondition, LaunchConfigurationEquals, LaunchConfigurationNotEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile, ParameterValue


def generate_launch_description():
    share = get_package_share_directory("mid360_mapping")
    bringup = get_package_share_directory("pb2025_nav_bringup")
    description = get_package_share_directory("sentry_swurdf_description")
    sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    params = ParameterFile(
        os.path.join(bringup, "config", "reality", "nav2_params.yaml"),
        allow_substs=True,
    )
    # Keep PCL from loading the incompatible libusb shipped by MVS.
    library_path = ":".join(
        entry
        for entry in os.environ.get("LD_LIBRARY_PATH", "").split(":")
        if entry and not entry.startswith("/opt/MVS")
    )
    sdk = os.path.join(
        get_package_prefix("livox_ros_driver2"), "lib", "liblivox_lidar_sdk_shared.so"
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "start_driver",
                default_value="true",
                description="Disable for rosbag or an existing Livox driver",
            ),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument(
                "robot_mode", default_value="lidar", choices=["lidar", "serial", "topic"],
                description="lidar only, receive-only serial feedback, or existing status topic",
            ),
            DeclareLaunchArgument("port", default_value="auto"),
            DeclareLaunchArgument("yaw_sign", default_value="1.0"),
            DeclareLaunchArgument("yaw_offset", default_value="0.0"),
            SetEnvironmentVariable("LD_LIBRARY_PATH", library_path),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(share, "launch", "grid.launch.py"))
            ),
            GroupAction(
                condition=LaunchConfigurationNotEquals("robot_mode", "lidar"),
                actions=[
                    Node(
                        condition=LaunchConfigurationEquals("robot_mode", "serial"),
                        package="navigation_serial",
                        executable="navigation_serial_node",
                        name="mapping_status_receiver",
                        parameters=[{
                            "receive_only": True,
                            "port": ParameterValue(LaunchConfiguration("port"), value_type=str),
                        }],
                        output="screen",
                    ),
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(os.path.join(
                            description, "launch", "real_robot_description.launch.py"
                        )),
                        launch_arguments={
                            "use_gimbal_feedback": "true",
                            "use_sim_time": LaunchConfiguration("use_sim_time"),
                            "yaw_sign": LaunchConfiguration("yaw_sign"),
                            "yaw_offset": LaunchConfiguration("yaw_offset"),
                        }.items(),
                    ),
                    Node(
                        package="tf2_ros",
                        executable="static_transform_publisher",
                        name="map_to_odom",
                        arguments=["--frame-id", "map", "--child-frame-id", "odom"],
                        parameters=[{"use_sim_time": sim_time}],
                    ),
                    Node(
                        package="loam_interface",
                        executable="loam_interface_node",
                        name="loam_interface",
                        parameters=[params, {
                            "use_sim_time": sim_time,
                            "imu_height": ParameterValue(LaunchConfiguration("imu_height"), value_type=float),
                        }],
                        output="screen",
                    ),
                    Node(
                        package="sensor_scan_generation",
                        executable="sensor_scan_generation_node",
                        name="sensor_scan_generation",
                        parameters=[params, {"use_sim_time": sim_time}],
                        output="screen",
                    ),
                ],
            ),
            Node(
                package="livox_ros_driver2",
                executable="livox_ros_driver2_node",
                name="livox_ros_driver2",
                condition=IfCondition(LaunchConfiguration("start_driver")),
                # The bundled SDK exports its own spdlog ABI. Load it first for the
                # driver only and keep ROS file logging out of this process.
                additional_env={"LD_PRELOAD": sdk},
                arguments=["--ros-args", "--disable-external-lib-logs"],
                parameters=[params],
                output="screen",
            ),
            Node(
                package="point_lio",
                executable="pointlio_mapping",
                name="point_lio",
                parameters=[
                    params,
                    {
                        "prior_pcd.enable": False,
                        "use_sim_time": sim_time,
                        "pcd_save.pcd_save_en": False,
                        "publish.tf_send_en": True,
                        "publish.scan_publish_en": True,
                        # A single pose at exactly the same end-of-scan stamp as the cloud.
                        "odometry.publish_odometry_without_downsample": False,
                        "init_map_size": 15000,
                        "point_filter_num": 4,
                        "filter_size_surf": 0.08,
                        "filter_size_map": 0.1,
                        "mapping.plane_thr": 0.05,
                    },
                ],
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", os.path.join(share, "rviz", "mapping.rviz")],
                parameters=[{"use_sim_time": sim_time}],
                condition=IfCondition(LaunchConfiguration("use_rviz")),
                output="screen",
            ),
        ]
    )
