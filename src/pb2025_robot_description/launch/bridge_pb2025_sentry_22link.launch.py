from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('pb2025_robot_description'))
    sentry = Path(get_package_share_directory('sentry_swurdf_description'))
    urdf = share / 'resource' / 'urdf' / 'pb2025_sentry_22link_mid360.urdf'
    bridge_config = sentry / 'config' / 'sentry_ros_gz_bridge.yaml'
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='sentry_robot_state_publisher', output='screen',
             parameters=[{'use_sim_time': True, 'robot_description': urdf.read_text(encoding='utf-8')}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='sentry_ros_gz_bridge',
             output='screen', parameters=[{'config_file': str(bridge_config), 'use_sim_time': True}]),
        Node(package='sentry_swurdf_description', executable='gazebo_pitch_controller.py',
             name='gazebo_pitch_controller', output='screen', parameters=[{'use_sim_time': True}]),
        Node(package='sentry_swurdf_description', executable='odom_tf_broadcaster.py',
             name='sentry_odom_tf_broadcaster', output='screen', parameters=[{'use_sim_time': True, 'relative_to_initial_pose': True}]),
        Node(package='tf2_ros', executable='static_transform_publisher', name='front_mid360_scan_tf',
             arguments=['--x','0.3214928683','--y','0.0614861945','--z','0.5019046387',
                        '--roll','0','--pitch','0','--yaw','-0.5235987756',
                        '--frame-id','front_mid360','--child-frame-id','front_mid360_scan']),
        Node(package='tf2_ros', executable='static_transform_publisher', name='front_mid360_imu_tf',
             arguments=['--x','0.3214928683','--y','0.0614861945','--z','0.5019046387',
                        '--roll','0','--pitch','0','--yaw','-0.5235987756',
                        '--frame-id','front_mid360','--child-frame-id','front_mid360_imu']),
    ])
