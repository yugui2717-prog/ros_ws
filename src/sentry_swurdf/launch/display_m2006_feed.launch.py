from launch import LaunchDescription
from launch.substitutions import FileContent, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package = FindPackageShare('sentry_swurdf')
    urdf_path = PathJoinSubstitution([
        package, 'urdf', 'sentry_swURDF_m2006_feed_cleanbox.urdf',
    ])
    rviz_config = PathJoinSubstitution([package, 'rviz', 'display.rviz'])
    initial_positions = PathJoinSubstitution([
        package, 'config', 'initial_joint_positions.yaml',
    ])
    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': ParameterValue(
                    FileContent(urdf_path), value_type=str,
                ),
            }],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen',
            parameters=[initial_positions],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
        ),
    ])
