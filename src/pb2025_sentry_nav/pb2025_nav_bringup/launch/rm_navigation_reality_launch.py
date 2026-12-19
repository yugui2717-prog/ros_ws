# Copyright 2025 Lihan Chen
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile, ParameterValue
from nav2_common.launch import RewrittenYaml


def validate_mapping_mode(context):
    if (IfCondition(LaunchConfiguration("gimbal_only")).evaluate(context) and
            LaunchConfiguration("serial_mode").perform(context) != "control"):
        raise RuntimeError("gimbal_only requires serial_mode:=control")
    if IfCondition(LaunchConfiguration("mapping_only")).evaluate(context):
        if not IfCondition(LaunchConfiguration("slam")).evaluate(context):
            raise RuntimeError("mapping_only requires slam:=true")
        if (LaunchConfiguration("serial_mode").perform(context) == "control"
                or IfCondition(LaunchConfiguration("use_joy")).evaluate(context)):
            raise RuntimeError("mapping_only excludes serial_mode:=control and use_joy:=true")


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("pb2025_nav_bringup")
    launch_dir = os.path.join(bringup_dir, "launch")
    field_dir = get_package_share_directory("foray_rmul_2027_field")
    default_map = os.path.join(
        field_dir, "maps", "rmul_2027", "rmul_2027.yaml"
    )
    default_prior_pcd = os.path.join(
        field_dir, "maps", "rmul_2027", "rmul_2027.pcd"
    )
    default_urdf = os.path.join(
        get_package_share_directory("sentry_swurdf_description"),
        "urdf",
        "sentry_real.urdf",
    )

    # /opt/MVS ships an old libusb that breaks PCL's libpcl_io in Point-LIO
    # and small_gicp. Remove it for this launch's child processes.
    clean_ld_library_path = ":".join(
        entry
        for entry in os.environ.get("LD_LIBRARY_PATH", "").split(":")
        if entry and not entry.startswith("/opt/MVS")
    )

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    slam = LaunchConfiguration("slam")
    map_yaml_file = LaunchConfiguration("map")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    autostart = LaunchConfiguration("autostart")
    use_composition = LaunchConfiguration("use_composition")
    use_respawn = LaunchConfiguration("use_respawn")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    use_robot_state_pub = LaunchConfiguration("use_robot_state_pub")
    urdf_file = LaunchConfiguration("urdf_file")
    use_rviz = LaunchConfiguration("use_rviz")

    # Declare the launch arguments
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="Top-level namespace",
    )

    declare_slam_cmd = DeclareLaunchArgument(
        "slam",
        default_value=LaunchConfiguration("mapping_only"),
        description="Whether run a SLAM. If True, it will disable small_gicp and send static tf (map->odom)",
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        "map",
        default_value=default_map,
        description="Full path to map file to load (defaults to current project field map)",
    )

    declare_prior_pcd_file_cmd = DeclareLaunchArgument(
        "prior_pcd_file",
        default_value=default_prior_pcd,
        description="Full path to prior pcd file to load (defaults to current project field PCD)",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="False",
        description="Use simulation (Gazebo) clock if True",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(
            bringup_dir, "config", "reality", "nav2_params.yaml"
        ),
        description="Full path to the ROS2 parameters file to use for all launched nodes",
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart",
        default_value="true",
        description="Automatically startup the nav2 stack",
    )

    declare_use_composition_cmd = DeclareLaunchArgument(
        "use_composition",
        default_value="False",
        description="Whether to use composed bringup",
    )

    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="Whether to respawn if a node crashes. Applied when composition is disabled.",
    )

    declare_use_robot_state_pub_cmd = DeclareLaunchArgument(
        "use_robot_state_pub",
        default_value="True",
        description=(
            "Start robot_state_publisher/joint_state_publisher with the current "
            "project URDF. Set False if a separate description launch is running."
        ),
    )

    declare_urdf_file_cmd = DeclareLaunchArgument(
        "urdf_file",
        default_value=default_urdf,
        description="URDF used for the real robot TF tree (kept unmodified)",
    )

    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        "rviz_config_file",
        default_value=PathJoinSubstitution([
            bringup_dir, "rviz", PythonExpression([
                "'terrain_mapping.rviz' if '", LaunchConfiguration("mapping_only"),
                "'.lower() in ('true', '1') else 'nav2_default_view.rviz'",
            ]),
        ]),
        description="Full path to the RVIZ config file to use",
    )

    declare_use_rviz_cmd = DeclareLaunchArgument(
        "use_rviz", default_value="True", description="Whether to start RVIZ"
    )

    # Create our own temporary YAML files that include substitutions

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites={},
            convert_types=True,
        ),
        allow_substs=True,
    )

    start_robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, "robot_state_publisher_launch.py")
        ),
        # NOTE: This startup file is only used when the navigation module is standalone
        condition=IfCondition(use_robot_state_pub),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "urdf_file": urdf_file,
            "use_gimbal_feedback": PythonExpression(
                ["'", LaunchConfiguration("serial_mode"), "' != 'fixed'"]
            ),
            "params_file": os.path.join(
                get_package_share_directory("sentry_swurdf_description"),
                "config", "real_robot_description.yaml"
            ),
        }.items(),
    )

    start_livox_ros_driver2_node = Node(
        condition=IfCondition(LaunchConfiguration("start_driver")),
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="livox_ros_driver2",
        output="screen",
        namespace=namespace,
        additional_env={"LD_PRELOAD": os.path.join(
            get_package_prefix("livox_ros_driver2"), "lib", "liblivox_lidar_sdk_shared.so"
        )},
        arguments=["--ros-args", "--disable-external-lib-logs"],
        parameters=[configured_params],
    )

    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "rviz_launch.py")),
        condition=IfCondition(use_rviz),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "rviz_config": rviz_config_file,
        }.items(),
    )

    bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "bringup_launch.py")),
        launch_arguments={
            "namespace": namespace,
            "slam": slam,
            "map": map_yaml_file,
            "prior_pcd_file": prior_pcd_file,
            "use_sim_time": use_sim_time,
            "params_file": params_file,
            "autostart": autostart,
            "use_composition": use_composition,
            "use_respawn": use_respawn,
            # odom already has its origin on the floor. No prior or PCD overwrite.
            "slam_cloud_in": "terrain_map_ext",
            "slam_use_scan_primer": "True",
            "slam_map_to_odom_z": "0.0",
            "slam_pcd_save": "false",
            "provide_point_map": "true",
            "mapping_only": LaunchConfiguration("mapping_only"),
        }.items(),
    )

    joy_teleop_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "joy_teleop_launch.py")),
        condition=IfCondition(LaunchConfiguration("use_joy")),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "joy_config_file": params_file,
        }.items(),
    )

    ld = LaunchDescription()

    # Sanitize the library path before starting any navigation/LIO nodes.
    ld.add_action(SetEnvironmentVariable("LD_LIBRARY_PATH", clean_ld_library_path))

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(DeclareLaunchArgument("start_driver", default_value="true"))
    ld.add_action(DeclareLaunchArgument("use_joy", default_value="false"))
    ld.add_action(DeclareLaunchArgument(
        "serial_mode", default_value="external",
        choices=["external", "receive_only", "control", "fixed"],
        description="External status topic, read-only port, velocity output with input freshness checks, or locked yaw",
    ))
    ld.add_action(DeclareLaunchArgument("port", default_value="auto"))
    ld.add_action(DeclareLaunchArgument(
        "gimbal_only", default_value="false", choices=["true", "false"],
        description="Force zero vx and vy at the serial bridge while allowing gimbal wz",
    ))
    ld.add_action(DeclareLaunchArgument("yaw_sign", default_value="1.0"))
    ld.add_action(DeclareLaunchArgument("yaw_offset", default_value="0.0"))
    ld.add_action(DeclareLaunchArgument(
        "mapping_only", default_value="false",
        description="Start terrain SLAM without Nav2 controllers, velocity conversion or teleop",
    ))
    ld.add_action(declare_slam_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_prior_pcd_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_use_robot_state_pub_cmd)
    ld.add_action(declare_urdf_file_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_use_respawn_cmd)

    # Add the actions to launch all of the navigation nodes
    ld.add_action(OpaqueFunction(function=validate_mapping_mode))
    ld.add_action(LogInfo(msg=[
        "Check topics in a terminal with the same environment: ROS_DOMAIN_ID=",
        EnvironmentVariable("ROS_DOMAIN_ID", default_value="0"), " ROS_LOCALHOST_ONLY=",
        EnvironmentVariable("ROS_LOCALHOST_ONLY", default_value="0"),
        " ros2 topic list --no-daemon --spin-time 1",
    ]))
    serial_port = ParameterValue(LaunchConfiguration("port"), value_type=str)
    ld.add_action(Node(
        condition=LaunchConfigurationEquals("serial_mode", "receive_only"),
        package="navigation_serial",
        executable="navigation_serial_node",
        name="mapping_status_receiver",
        namespace=namespace,
        parameters=[{"receive_only": True, "port": serial_port}],
        output="screen",
    ))
    # Current firmware consumes odom-axis vx/vy and routes wz to the gimbal.
    # The bridge applies this limit even if another publisher sends cmd_vel.
    ld.add_action(Node(
        condition=LaunchConfigurationEquals("serial_mode", "control"),
        package="navigation_serial",
        executable="navigation_serial_node",
        name="navigation_serial_node",
        namespace=namespace,
        parameters=[{
            "port": serial_port,
            "cmd_vel_topic": "cmd_vel",
            "guard_feedback": True,
            "vel_timeout_ms": 150,
            "max_odom_age_ms": 350,
            "max_linear_speed": ParameterValue(PythonExpression([
                "0.0 if '", LaunchConfiguration("gimbal_only"), "' == 'true' else 0.50",
            ]), value_type=float),
            "max_angular_speed": 0.50,
            "spin_flag": False,
        }],
        output="screen",
    ))
    # The description has a separate params_file from the navigation stack.
    ld.add_action(GroupAction([start_robot_state_publisher_cmd]))
    ld.add_action(start_livox_ros_driver2_node)
    ld.add_action(bringup_cmd)
    ld.add_action(joy_teleop_cmd)
    ld.add_action(rviz_cmd)

    return ld
