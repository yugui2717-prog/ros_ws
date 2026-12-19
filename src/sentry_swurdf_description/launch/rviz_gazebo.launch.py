#!/usr/bin/env python3
"""RViz for a running Gazebo sentry; do not start another joint publisher."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("sentry_swurdf_description")
    default_config = os.path.join(pkg_share, "rviz", "gazebo_sentry.rviz")

    declare_config = DeclareLaunchArgument(
        "rviz_config",
        default_value=default_config,
        description="RViz config for the Gazebo/odom TF tree.",
    )
    declare_goal_follower = DeclareLaunchArgument(
        "goal_follower",
        default_value="true",
        description=(
            "Subscribe to /goal_pose and drive /cmd_vel using odom. "
            "Set false when running Nav2 or another navigation stack."
        ),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="sentry_rviz2",
        output="screen",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        parameters=[{"use_sim_time": True}],
    )

    goal_follower = Node(
        package="sentry_swurdf_description",
        executable="goal_pose_follower.py",
        name="sentry_goal_pose_follower",
        output="screen",
        condition=IfCondition(LaunchConfiguration("goal_follower")),
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription(
        [declare_config, declare_goal_follower, rviz, goal_follower]
    )
