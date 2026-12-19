#!/usr/bin/env python3
"""One-command Gazebo RMUL 2027 + miniPC pb2025 navigation integration."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory("sentry_swurdf_description")

    def value(name):
        return LaunchConfiguration(name).perform(context)

    # Evaluate the parent's rviz value before including rmul2027_sentry.  That
    # included launch also declares an `rviz` argument; passing the literal
    # evaluated boolean to navigation prevents the child default "false" from
    # overwriting the parent launch configuration in the shared context.
    rviz = value("rviz")
    odom_source = value("odom_source")
    if odom_source not in {"lio", "gazebo_truth"}:
        raise ValueError(
            "odom_source must be 'lio' or 'gazebo_truth', "
            f"got {odom_source!r}"
        )
    truth_odom = odom_source == "gazebo_truth"

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, "launch", "rmul2027_sentry.launch.py")
        ),
        condition=IfCondition(LaunchConfiguration("start_simulation")),
        launch_arguments={
            "gui": value("gui"),
            "rviz": "false",
            "goal_follower": "false",
            # LIO mode: sensor_scan_generation owns odom -> base_footprint.
            # Truth mode: minipc_navigation starts the single Gazebo /odom
            # broadcaster, so this simulation-local copy stays disabled.
            "odom_tf_broadcast": "false",
            "x": value("x"),
            "y": value("y"),
            "z": value("z"),
            "yaw": value("yaw"),
        }.items(),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, "launch", "minipc_navigation.launch.py")
        ),
        launch_arguments={
            "slam": value("slam"),
            "rviz": rviz,
            "use_sim_time": "true",
            "use_composition": value("use_composition"),
            "truth_odom": "true" if truth_odom else "false",
            "map_odom_x": value("map_odom_x"),
            "map_odom_y": value("map_odom_y"),
            "map_odom_yaw": value("map_odom_yaw"),
            "params_file": value("params_file"),
            "map": value("map"),
            "spin_speed": value("spin_speed"),
        }.items(),
    )

    actions = [simulation, navigation]
    start_simulation = value("start_simulation").lower() in {"true", "1", "yes", "on"}
    if start_simulation and value("field_keepout").lower() in {"true", "1", "yes", "on"}:
        slam_mapping = value("slam").strip().lower() in {"true", "1", "yes", "on"}
        keepout_offset_x = float(value("x")) if slam_mapping else 0.0
        keepout_offset_y = float(value("y")) if slam_mapping else 0.0
        actions.append(
            Node(
                package="sentry_swurdf_description",
                executable="field_keepout_publisher.py",
                name="field_keepout_publisher",
                output="screen",
                parameters=[{
                    "use_sim_time": True,
                    "map_offset_x": keepout_offset_x,
                    "map_offset_y": keepout_offset_y,
                }],
            )
        )
    if start_simulation and value("highland_keepout").lower() in {"true", "1", "yes", "on"}:
        slam_mapping = value("slam").strip().lower() in {"true", "1", "yes", "on"}
        highland_offset_x = float(value("x")) if slam_mapping else 0.0
        highland_offset_y = float(value("y")) if slam_mapping else 0.0
        actions.append(
            Node(
                package="sentry_swurdf_description",
                executable="highland_keepout_publisher.py",
                name="highland_keepout_publisher",
                output="screen",
                parameters=[{
                    "use_sim_time": True,
                    "map_offset_x": highland_offset_x,
                    "map_offset_y": highland_offset_y,
                }],
            )
        )
    attitude_guard = value("attitude_guard").lower() in {"true", "1", "yes", "on"}
    if start_simulation and attitude_guard:
        actions.append(
            Node(
                package="sentry_swurdf_description",
                executable="sim_attitude_guard.py",
                name="sim_attitude_guard",
                output="screen",
                parameters=[{
                    "use_sim_time": True,
                    "odom_topic": "/odom",
                    "cmd_vel_topic": "/cmd_vel",
                    "nav_cmd_topic": "/cmd_vel_nav2_result",
                    "tilt_threshold_deg": 15.0,
                    "publish_rate": 50.0,
                }],
            )
        )
    return actions


def generate_launch_description():
    declare_simulation = DeclareLaunchArgument(
        "start_simulation",
        default_value="true",
        description="Set false to attach only navigation to an already running Gazebo.",
    )
    declare_gui = DeclareLaunchArgument(
        "gui",
        default_value="true",
        description="Open the Gazebo GUI. Set false for a headless simulation.",
    )
    declare_attitude_guard = DeclareLaunchArgument(
        "attitude_guard",
        default_value="true",
        description=(
            "Stop the robot and cancel navigation when Gazebo truth |roll| "
            "or |pitch| exceeds 15 degrees."
        ),
    )
    declare_map = DeclareLaunchArgument(
        "map",
        default_value=os.path.join(
            get_package_share_directory("foray_rmul_2027_field"),
            "maps", "rmul_2027", "rmul_2027.yaml",
        ),
        description=(
            "2D map YAML used by map_server in navigation mode; override "
            "with a saved SLAM map."
        ),
    )
    declare_field_keepout = DeclareLaunchArgument(
        "field_keepout",
        default_value="false",
        description=(
            "Publish the old virtual center_control ring obstacle. Disabled by "
            "default: it blocked the only through-route; the 1 cm mat edge is "
            "now handled by collision bevel ramps instead."
        ),
    )
    declare_highland_keepout = DeclareLaunchArgument(
        "highland_keepout",
        default_value="true",
        description=(
            "Publish the raised 20 cm highland deck footprint as a solid "
            "costmap keepout so 2-D SLAM ray clearing cannot make the planner "
            "cross it."
        ),
    )
    declare_rviz = DeclareLaunchArgument(
        "rviz",
        default_value="false",
        description="Open RViz with the navigation stack and goal follower disabled.",
    )
    declare_slam = DeclareLaunchArgument("slam", default_value="true")
    declare_params_file = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(
            get_package_share_directory("pb2025_nav_bringup"),
            "config", "simulation", "nav2_params.yaml",
        ),
        description="Nav2 parameter YAML; Gazebo overrides are merged at launch.",
    )
    declare_odom_source = DeclareLaunchArgument(
        "odom_source",
        default_value="lio",
        choices=["lio", "gazebo_truth"],
        description=(
            "lio: Point-LIO/loam/sensor_scan_generation. gazebo_truth: use "
            "Gazebo /odom and static map->odom; those three nodes are not "
            "started and the static field map is used."
        ),
    )
    declare_map_odom_x = DeclareLaunchArgument("map_odom_x", default_value="0.0")
    declare_map_odom_y = DeclareLaunchArgument("map_odom_y", default_value="0.0")
    declare_map_odom_yaw = DeclareLaunchArgument("map_odom_yaw", default_value="0.0")
    declare_x = DeclareLaunchArgument("x", default_value="1.25")
    declare_y = DeclareLaunchArgument("y", default_value="6.75")
    declare_z = DeclareLaunchArgument("z", default_value="0.080")
    declare_yaw = DeclareLaunchArgument("yaw", default_value="0.0")
    declare_use_composition = DeclareLaunchArgument(
        "use_composition",
        default_value="false",
        description="Use Nav2 component containers (false is easier to debug in VMware).",
    )
    declare_spin_speed = DeclareLaunchArgument(
        "spin_speed",
        default_value="0.0",
        description=(
            "Little-top mode chassis spin speed in rad/s added by "
            "fake_vel_transform; 0.0 (default) disables it."
        ),
    )

    return LaunchDescription(
        [
            declare_simulation,
            declare_gui,
            declare_attitude_guard,
            declare_map,
            declare_field_keepout,
            declare_highland_keepout,
            declare_rviz,
            declare_slam,
            declare_params_file,
            declare_odom_source,
            declare_map_odom_x,
            declare_map_odom_y,
            declare_map_odom_yaw,
            declare_x,
            declare_y,
            declare_z,
            declare_yaw,
            declare_use_composition,
            declare_spin_speed,
            OpaqueFunction(function=launch_setup),
        ]
    )
