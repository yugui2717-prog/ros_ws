from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('pb2025_robot_description'))
    urdf = share / 'resource' / 'urdf' / 'pb2025_sentry_22link_mid360.urdf'
    rviz = share / 'rviz' / 'pb2025_sentry_22link.rviz'
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf.read_text(encoding='utf-8')}], output='screen'),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             remappings=[('joint_states', 'joint_states_raw')], output='screen'),
        Node(package='sentry_swurdf_description', executable='pitch_linkage_publisher.py',
             output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(rviz)], output='screen'),
    ])
