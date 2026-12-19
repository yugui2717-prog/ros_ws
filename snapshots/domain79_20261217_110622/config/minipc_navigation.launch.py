#!/usr/bin/env python3
"""Run the miniPC pb2025 navigation stack against the Gazebo sentry.

The miniPC project remains the source of truth for Nav2/Point-LIO frames and
topics.  Its YAML is loaded and deep-merged with the small Gazebo-only override
file in this package.  This launch deliberately does NOT start the temporary
identity base_footprint->gimbal_yaw or gimbal_yaw->front_mid360 transforms from
rm_navigation_simulation_launch.py: those relations now come from the real URDF.
"""

import copy
import os
import tempfile

import yaml
from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import ReplaceString, RewrittenYaml


def _field_file(relative_path):
    try:
        share = get_package_share_directory("foray_rmul_2027_field")
    except PackageNotFoundError:
        return ""
    return os.path.join(share, relative_path)


def _deep_merge(base, override):
    result = copy.deepcopy(base)
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(result.get(key), dict):
            result[key] = _deep_merge(result[key], value)
        else:
            result[key] = copy.deepcopy(value)
    return result


def _default_params_file():
    share = get_package_share_directory("pb2025_nav_bringup")
    return os.path.join(share, "config", "simulation", "nav2_params.yaml")


def _apply_mapping_profile(merged_params, nav_share):
    """Apply conservative speeds and recovery only while SLAM is mapping."""
    def node_params(node_name):
        return merged_params.setdefault(node_name, {}).setdefault("ros__parameters", {})

    follow = node_params("controller_server").setdefault("FollowPath", {})
    follow.update({
        "v_linear_min": -0.6,
        "v_linear_max": 0.6,
        "v_angular_min": -0.45,
        "v_angular_max": 0.45,
        "min_approach_linear_velocity": 0.2,
    })
    node_params("velocity_smoother").update({
        "max_velocity": [0.6, 0.6, 0.45],
        "min_velocity": [-0.6, -0.6, -0.45],
        "max_accel": [0.7, 0.7, 0.8],
        "max_decel": [-0.9, -0.9, -1.0],
    })
    node_params("behavior_server").update({
        "max_rotational_vel": 0.45,
        "min_rotational_vel": 0.25,
        "rotational_acc_lim": 0.8,
        "max_radius": 1.0,
    })
    node_params("bt_navigator")["default_nav_to_pose_bt_xml"] = os.path.join(
        nav_share, "behavior_trees", "navigate_to_pose_safe.xml"
    )


def launch_setup(context, *args, **kwargs):
    sentry_share = get_package_share_directory("sentry_swurdf_description")
    nav_share = get_package_share_directory("pb2025_nav_bringup")

    source_params = LaunchConfiguration("params_file").perform(context)
    overrides_file = LaunchConfiguration("sentry_overrides_file").perform(context)
    with open(source_params, encoding="utf-8") as stream:
        params = yaml.safe_load(stream) or {}
    with open(overrides_file, encoding="utf-8") as stream:
        overrides = yaml.safe_load(stream) or {}
    merged_params = _deep_merge(params, overrides)
    slam_mode = LaunchConfiguration("slam").perform(context).strip().lower()
    if slam_mode in {"true", "1", "yes", "on"}:
        _apply_mapping_profile(merged_params, nav_share)
    spin_raw = LaunchConfiguration("spin_speed").perform(context).strip().lower()
    if spin_raw in {"", "auto"}:
        spin_speed = 0.0 if slam_mode in {"true", "1", "yes", "on"} else 1.0
    else:
        spin_speed = float(spin_raw)
    merged_params.setdefault("fake_vel_transform", {}).setdefault(
        "ros__parameters", {}
    )["init_spin_speed"] = spin_speed

    merged_path = os.path.join(
        tempfile.gettempdir(),
        f"sentry_minipc_nav_params_{os.getpid()}.yaml",
    )
    with open(merged_path, "w", encoding="utf-8") as stream:
        yaml.safe_dump(merged_params, stream, allow_unicode=True, sort_keys=False)

    def python_bool(name):
        value = LaunchConfiguration(name).perform(context).strip().lower()
        if value not in {"true", "1", "yes", "on", "false", "0", "no", "off"}:
            raise ValueError(f"{name} must be a boolean, got {value!r}")
        return "True" if value in {"true", "1", "yes", "on"} else "False"

    slam = python_bool("slam")
    use_composition = python_bool("use_composition")
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context)
    autostart = LaunchConfiguration("autostart").perform(context)
    use_respawn = LaunchConfiguration("use_respawn").perform(context)
    map_yaml = LaunchConfiguration("map").perform(context)
    prior_pcd = LaunchConfiguration("prior_pcd_file").perform(context)
    map_odom_x = LaunchConfiguration("map_odom_x").perform(context)
    map_odom_y = LaunchConfiguration("map_odom_y").perform(context)
    map_odom_yaw = LaunchConfiguration("map_odom_yaw").perform(context)

    truth_odom = python_bool("truth_odom") == "True"
    sim_time_enabled = python_bool("use_sim_time") == "True"
    autostart_enabled = python_bool("autostart") == "True"
    use_respawn_enabled = python_bool("use_respawn") == "True"

    if truth_odom:
        if use_composition == "True":
            raise ValueError(
                "Gazebo truth-odom mode currently requires use_composition:=false"
            )

        # Rewrite only launch-owned substitutions.  The source Nav2 YAML and
        # the Gazebo override retain every costmap/planner/controller/BT/
        # recovery value, including odom_topic: odometry.
        configured_params = ParameterFile(
            RewrittenYaml(
                source_file=ReplaceString(
                    source_file=merged_path,
                    replacements={"<robot_namespace>": ""},
                ),
                root_key="",
                param_rewrites={
                    "use_sim_time": use_sim_time,
                    "autostart": autostart,
                    "yaml_filename": map_yaml,
                },
                convert_types=True,
            ),
            allow_substs=True,
        )

        def truth_nav_node(package, executable, name, extra_remappings=None):
            remappings = [("odometry", "/odom")]
            if extra_remappings:
                remappings.extend(extra_remappings)
            return Node(
                package=package,
                executable=executable,
                name=name,
                output="screen",
                respawn=use_respawn_enabled,
                respawn_delay=2.0,
                parameters=[configured_params],
                remappings=remappings,
            )

        # Exactly one odom -> base_footprint publisher in this mode.  The
        # combined launch disables rmul2027_sentry's copy; keeping it here also
        # supports start_simulation:=false without starting a second one.
        odom_tf_broadcaster = Node(
            package="sentry_swurdf_description",
            executable="odom_tf_broadcaster.py",
            name="sentry_odom_tf_broadcaster",
            output="screen",
            parameters=[
                {
                    "use_sim_time": sim_time_enabled,
                    "odom_topic": "/odom",
                    "parent_frame": "odom",
                    "child_frame": "base_footprint",
                    "relative_to_initial_pose": False,
                }
            ],
        )

        # Gazebo /odom is already in the RMUL field/map coordinates.  Do not
        # reuse small_gicp's [1.25, 6.75] initial map->odom pose here: that
        # offset is for LIO odom which starts near its own origin.
        map_to_odom = Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="static_transform_publisher_map2odom",
            output="screen",
            parameters=[{"use_sim_time": sim_time_enabled}],
            arguments=[
                "--x",
                map_odom_x,
                "--y",
                map_odom_y,
                "--z",
                "0.0",
                "--roll",
                "0.0",
                "--pitch",
                "0.0",
                "--yaw",
                map_odom_yaw,
                "--frame-id",
                "map",
                "--child-frame-id",
                "odom",
            ],
        )

        map_server = truth_nav_node(
            "nav2_map_server", "map_server", "map_server"
        )
        map_lifecycle = Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_localization",
            output="screen",
            parameters=[
                {"use_sim_time": sim_time_enabled},
                {"autostart": autostart_enabled},
                {"node_names": ["map_server"]},
            ],
        )

        lifecycle_nodes = [
            "controller_server",
            "smoother_server",
            "planner_server",
            "behavior_server",
            "bt_navigator",
            "waypoint_follower",
            "velocity_smoother",
        ]
        navigation_lifecycle = Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[
                {"use_sim_time": sim_time_enabled},
                {"autostart": autostart_enabled},
                {"node_names": lifecycle_nodes},
            ],
        )

        actions = [
            odom_tf_broadcaster,
            map_to_odom,
            map_server,
            map_lifecycle,
            truth_nav_node("fake_vel_transform", "fake_vel_transform_node", "fake_vel_transform"),
            truth_nav_node(
                "nav2_controller",
                "controller_server",
                "controller_server",
                [("cmd_vel", "cmd_vel_controller")],
            ),
            truth_nav_node(
                "nav2_smoother", "smoother_server", "smoother_server"
            ),
            truth_nav_node(
                "nav2_planner", "planner_server", "planner_server"
            ),
            truth_nav_node(
                "nav2_behaviors",
                "behavior_server",
                "behavior_server",
                # Keep the existing recovery path through fake_vel_transform.
                [("cmd_vel", "cmd_vel_nav2_result")],
            ),
            truth_nav_node(
                "nav2_bt_navigator",
                "bt_navigator",
                "bt_navigator",
                [("cmd_vel", "cmd_vel_nav2_result")],
            ),
            truth_nav_node(
                "nav2_waypoint_follower",
                "waypoint_follower",
                "waypoint_follower",
            ),
            truth_nav_node(
                "nav2_velocity_smoother",
                "velocity_smoother",
                "velocity_smoother",
                [
                    ("cmd_vel", "cmd_vel_controller"),
                    ("cmd_vel_smoothed", "cmd_vel_nav2_result"),
                ],
            ),
            navigation_lifecycle,
        ]
    else:
        converter_params = (
            merged_params.get("ign_sim_pointcloud_tool", {}).get("ros__parameters", {})
        )
        converter = Node(
            package="ign_sim_pointcloud_tool",
            executable="ign_sim_pointcloud_tool_node",
            name="ign_sim_pointcloud_tool",
            output="screen",
            # Do not pass the whole multi-node YAML dict: launch_ros flattens it
            # into dotted parameter names and this node silently keeps its defaults.
            parameters=[
                converter_params,
                {"use_sim_time": use_sim_time.lower() == "true"},
            ],
        )

        bringup = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav_share, "launch", "bringup_launch.py")
            ),
            launch_arguments={
                # The Gazebo model and RSP currently use the empty namespace.  Do
                # not set red_standard_robot1 unless the whole simulation tree is
                # namespaced too.
                "namespace": "",
                "slam": slam,
                "map": map_yaml,
                "prior_pcd_file": prior_pcd,
                "use_sim_time": use_sim_time,
                "params_file": merged_path,
                "autostart": autostart,
                "use_composition": use_composition,
                "use_respawn": use_respawn,
            }.items(),
        )

        actions = [converter, bringup]

    if LaunchConfiguration("rviz").perform(context).lower() in {"true", "1"}:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(sentry_share, "launch", "rviz_gazebo.launch.py")
                ),
                launch_arguments={"goal_follower": "false"}.items(),
            )
        )

    return actions


def generate_launch_description():
    default_map = _field_file(os.path.join("maps", "rmul_2027", "rmul_2027.yaml"))
    default_pcd = _field_file(os.path.join("maps", "rmul_2027", "rmul_2027.pcd"))
    sentry_share = get_package_share_directory("sentry_swurdf_description")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "slam",
                default_value="true",
                description=(
                    "LIO mode: true starts SLAM; false starts map_server + "
                    "small_gicp. Ignored in gazebo_truth mode, which always "
                    "uses the static field map_server."
                ),
            ),
            DeclareLaunchArgument(
                "truth_odom",
                default_value="false",
                description=(
                    "true: use Gazebo /odom directly, start exactly one "
                    "odom->base_footprint broadcaster, and do not start "
                    "Point-LIO, loam_interface or sensor_scan_generation."
                ),
            ),
            DeclareLaunchArgument(
                "map_odom_x",
                default_value="0.0",
                description="Launch-only map->odom x offset for Gazebo truth mode.",
            ),
            DeclareLaunchArgument(
                "map_odom_y",
                default_value="0.0",
                description="Launch-only map->odom y offset for Gazebo truth mode.",
            ),
            DeclareLaunchArgument(
                "map_odom_yaw",
                default_value="0.0",
                description="Launch-only map->odom yaw offset (radians) for Gazebo truth mode.",
            ),
            DeclareLaunchArgument(
                "map",
                default_value=default_map,
                description="2D map YAML used by SLAM/map_server.",
            ),
            DeclareLaunchArgument(
                "prior_pcd_file",
                default_value=default_pcd,
                description="Prior 3D PCD used by small_gicp localization.",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=_default_params_file(),
                description=(
                    "miniPC pb2025 simulation Nav2 parameter YAML.  The Gazebo "
                    "override file is merged on top of it."
                ),
            ),
            DeclareLaunchArgument(
                "sentry_overrides_file",
                default_value=os.path.join(
                    sentry_share,
                    "config",
                    "minipc_sentry_simulation_overrides.yaml",
                ),
                description="Small MID360/Gazebo-only parameter differences.",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("autostart", default_value="true"),
            DeclareLaunchArgument("use_composition", default_value="false"),
            DeclareLaunchArgument("use_respawn", default_value="false"),
            DeclareLaunchArgument(
                "spin_speed",
                default_value="0.0",
                description=(
                    "Chassis spin speed (rad/s) added by fake_vel_transform "
                    "for little-top mode; 0.0 (default) disables it."
                ),
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="false",
                description="Start the Gazebo RViz view with goal follower disabled.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
