import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _normalize_hex_id(value):
    s = value.strip().lower()
    if s.startswith('0x'):
        s = s[2:]
    if not s:
        return ''
    # Keep an explicit 0x prefix so launch's YAML emitter quotes the value;
    # otherwise "0483" can be parsed as a number by the ROS parameter parser.
    return '0x' + s.zfill(4)


def _as_bool(value):
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def _launch_setup(context: LaunchContext, *args, **kwargs):
    def get(name):
        return LaunchConfiguration(name).perform(context)

    parameters = [
        get('config_file'),
        {
            'port': get('port'),
            'usb_vid': _normalize_hex_id(get('usb_vid')),
            'usb_pid': _normalize_hex_id(get('usb_pid')),
            'usb_serial': get('usb_serial'),
            'reconnect_interval_ms': int(get('reconnect_interval_ms')),
            'link_timeout_ms': int(get('link_timeout_ms')),
            'baud': int(get('baud')),
            'cmd_vel_topic': get('cmd_vel_topic'),
            'publish_rate_hz': float(get('publish_rate_hz')),
            'spin_flag': _as_bool(get('spin_flag')),
            'closed_loop_flag': _as_bool(get('closed_loop_flag')),
            'enable_time_sync': _as_bool(get('enable_time_sync')),
        },
    ]
    return [
        Node(
            package='navigation_serial',
            executable='navigation_serial_node',
            name='navigation_serial_node',
            output='screen',
            parameters=parameters,
        )
    ]


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('navigation_serial'),
        'config',
        'navigation_serial.yaml',
    )
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=default_config),
        DeclareLaunchArgument('port', default_value='auto'),
        DeclareLaunchArgument('usb_vid', default_value='0x0483'),
        DeclareLaunchArgument('usb_pid', default_value='0x5740'),
        DeclareLaunchArgument('usb_serial', default_value=''),
        DeclareLaunchArgument('reconnect_interval_ms', default_value='500'),
        DeclareLaunchArgument('link_timeout_ms', default_value='2000'),
        DeclareLaunchArgument('baud', default_value='115200'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('publish_rate_hz', default_value='50.0'),
        DeclareLaunchArgument('spin_flag', default_value='false'),
        DeclareLaunchArgument('closed_loop_flag', default_value='false'),
        DeclareLaunchArgument('enable_time_sync', default_value='true'),
        OpaqueFunction(function=_launch_setup),
    ])
