#!/usr/bin/env python3
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('sentry_swurdf'))
    urdf_path = share / 'urdf' / 'sentry_swURDF_gazebo.urdf'
    rviz_config = share / 'rviz' / 'display.rviz'
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='sentry_robot_state_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'robot_description': urdf_path.read_text(encoding='utf-8'),
            }],
            remappings=[('joint_states', '/joint_states_correct')],
        ),
        Node(
            package='sentry_swurdf',
            executable='joint_adapter.py',
            name='correct_urdf_joint_adapter',
            output='screen',
            parameters=[{'use_sim_time': True, 'urdf_path': str(urdf_path)}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='correct_urdf_rviz',
            output='screen',
            arguments=['-d', str(rviz_config)],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
