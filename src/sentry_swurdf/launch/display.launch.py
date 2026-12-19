from launch import LaunchDescription
from launch.substitutions import FileContent, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    urdf_path = PathJoinSubstitution([
        FindPackageShare('sentry_swurdf'),
        'urdf',
        'sentry_swURDF.urdf',
    ])
    robot_description = FileContent(urdf_path)

    rviz_config = PathJoinSubstitution([
        FindPackageShare('sentry_swurdf'),
        'rviz',
        'display.rviz',
    ])

    initial_joint_positions = PathJoinSubstitution([
        FindPackageShare('sentry_swurdf'),
        'config',
        'initial_joint_positions.yaml',
    ])

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': ParameterValue(robot_description, value_type=str)
            }],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen',
            parameters=[initial_joint_positions],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
        ),
    ])
