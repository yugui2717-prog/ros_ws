#!/usr/bin/env python3
"""Publish the real-vehicle TF tree using the current project's URDF.

Default URDF is ``sentry_swurdf_description/urdf/sentry_real.urdf``: the
visually calibrated project model with only the chassis chain and the big-yaw
frame (``gimbal_yaw``) articulated.  Other joints are fixed at zero for now.
Override with ``urdf_file:=/path/to/robot.urdf`` if needed.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import FileContent, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory("sentry_swurdf_description")
    default_urdf = os.path.join(
        pkg_share, "urdf", "sentry_real.urdf"
    )
    default_params = os.path.join(
        pkg_share, "config", "real_robot_description.yaml"
    )

    namespace = LaunchConfiguration("namespace")
    use_sim_time = LaunchConfiguration("use_sim_time")
    urdf_file = LaunchConfiguration("urdf_file")
    params_file = LaunchConfiguration("params_file")
    robot_description = ParameterValue(FileContent(urdf_file), value_type=str)
    feedback = LaunchConfiguration("use_gimbal_feedback")

    return LaunchDescription([
        DeclareLaunchArgument(
            "namespace", default_value="", description="Top-level namespace"
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation clock (must be false on the real vehicle)",
        ),
        DeclareLaunchArgument(
            "urdf_file",
            default_value=default_urdf,
            description="URDF used for the real robot TF tree (kept unmodified)",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=default_params,
            description="joint_state_publisher / robot_state_publisher parameters",
        ),
        DeclareLaunchArgument("use_gimbal_feedback", default_value="false"),
        DeclareLaunchArgument("yaw_sign", default_value="1.0"),
        DeclareLaunchArgument("yaw_offset", default_value="0.0"),
        Node(
            condition=IfCondition(feedback),
            package="sentry_swurdf_description",
            executable="gimbal_joint_state.py",
            namespace=namespace,
            output="screen",
            parameters=[{
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "yaw_sign": ParameterValue(LaunchConfiguration("yaw_sign"), value_type=float),
                "yaw_offset": ParameterValue(LaunchConfiguration("yaw_offset"), value_type=float),
            }],
        ),
        Node(
            condition=UnlessCondition(feedback),
            package="joint_state_publisher",
            executable="joint_state_publisher",
            name="joint_state_publisher",
            namespace=namespace,
            output="screen",
            # Load the URDF directly so JSP doesn't depend on the
            # robot_description topic availability across ROS Humble builds.
            arguments=[urdf_file],
            parameters=[
                params_file,
                {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
            ],
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            namespace=namespace,
            output="screen",
            parameters=[
                params_file,
                {
                    "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                    "robot_description": robot_description,
                },
            ],
        ),
    ])
