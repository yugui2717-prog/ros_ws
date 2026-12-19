#!/usr/bin/env python3
"""Spawn the SW sentry in the RMUL 2027 field.

The field package uses the southwest inner-field corner as (0, 0), which is
also the convention of its PGM/PCD navigation maps.  The default spawn is on
the approximately 3 mm red supply surface, hence z = 0.003 + 0.077 = 0.080 m.

Ogre1 is the default GUI and lidar sensor renderer because Ogre2 can leave
the 3D viewport blank and, more importantly here, return all-inf GPU lidar
rays under VMware's SVGA/OpenGL driver.
"""

import os
import re
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def prepare_gazebo(context, *args, **kwargs):
    pkg_sentry = get_package_share_directory("sentry_swurdf_description")
    pkg_field = get_package_share_directory("foray_rmul_2027_field")
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")

    world_path = os.path.join(pkg_field, "worlds", "rmul_2027.sdf")
    gui_enabled = LaunchConfiguration("gui").perform(context).lower() not in {
        "false",
        "0",
    }
    follow_spawn = LaunchConfiguration("camera_follow_spawn").perform(
        context
    ).lower() not in {"false", "0"}
    render_engine = LaunchConfiguration("render_engine").perform(context)
    gui_config_path = LaunchConfiguration("gui_config_path").perform(context)

    gz_args = [world_path, " -r"]
    if gui_enabled:
        if follow_spawn:
            x = float(LaunchConfiguration("x").perform(context))
            y = float(LaunchConfiguration("y").perform(context))
            with open(gui_config_path, encoding="utf-8") as stream:
                gui_text = stream.read()
            camera_pose = f"{x:.3f} {y:.3f} 3.5 0.0 1.57 0.0"
            gui_text, replacements = re.subn(
                r"<camera_pose>.*?</camera_pose>",
                f"<camera_pose>{camera_pose}</camera_pose>",
                gui_text,
                count=1,
            )
            if replacements:
                gui_config_path = os.path.join(
                    tempfile.gettempdir(),
                    f"rmul2027_gui_config_{os.getpid()}.config",
                )
                with open(gui_config_path, "w", encoding="utf-8") as stream:
                    stream.write(gui_text)
        gz_args.extend(
            [
                " --gui-config ",
                gui_config_path,
                " --render-engine ",
                render_engine,
            ]
        )
    else:
        gz_args.append(" -s")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_version": "6",
            "on_exit_shutdown": "true",
            "gz_args": gz_args,
        }.items(),
    )
    return [gazebo]


def generate_launch_description():
    pkg_sentry = get_package_share_directory("sentry_swurdf_description")
    pkg_field = get_package_share_directory("foray_rmul_2027_field")
    field_models = os.path.join(pkg_field, "models")
    default_gui_config = os.path.join(
        pkg_sentry, "config", "rmul2027_gui.config"
    )

    declare_x = DeclareLaunchArgument("x", default_value="1.25")
    declare_y = DeclareLaunchArgument("y", default_value="6.75")
    declare_z = DeclareLaunchArgument(
        "z",
        default_value="0.080",
        description=(
            "Root height. The default supply-pad surface is z≈0.003 m and "
            "the wheel bottom is about 0.077 m below the root; use 0.077 "
            "when spawning on the ordinary z=0 floor."
        ),
    )
    declare_yaw = DeclareLaunchArgument("yaw", default_value="0.0")
    declare_gui = DeclareLaunchArgument(
        "gui", default_value="true", description="Set false for headless server only."
    )
    declare_camera = DeclareLaunchArgument(
        "camera_follow_spawn",
        default_value="true",
        description="Move the initial top-down GUI camera to x/y spawn coordinates.",
    )
    declare_render_engine = DeclareLaunchArgument(
        "render_engine",
        default_value="ogre",
        description=(
            "GUI render engine: ogre (Ogre1, reliable in VMware) or ogre2 "
            "(needed only when the graphics driver supports it)."
        ),
    )
    declare_gui_config = DeclareLaunchArgument(
        "gui_config_path",
        default_value=default_gui_config,
        description="Gazebo GUI layout config; relative camera pose is rewritten by default.",
    )
    declare_rviz = DeclareLaunchArgument(
        "rviz",
        default_value="false",
        description="Start RViz using the Gazebo odom TF tree and /livox/lidar.",
    )
    declare_goal_follower = DeclareLaunchArgument(
        "goal_follower",
        default_value="true",
        description=(
            "Let RViz 2D Goal Pose drive the chassis through the lightweight "
            "odom follower. Set false when using Nav2."
        ),
    )
    declare_odom_tf = DeclareLaunchArgument(
        "odom_tf_broadcast",
        default_value="true",
        description=(
            "Broadcast odom -> base_footprint from Gazebo /odom. Set false "
            "when miniPC sensor_scan_generation owns that TF."
        ),
    )

    spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_sentry, "launch", "spawn_sentry.launch.py")
        ),
        launch_arguments={
            "world_name": "rmul_2027",
            "x": LaunchConfiguration("x"),
            "y": LaunchConfiguration("y"),
            "z": LaunchConfiguration("z"),
            "yaw": LaunchConfiguration("yaw"),
            "bridge_clock": "true",
            "odom_tf_broadcast": LaunchConfiguration("odom_tf_broadcast"),
        }.items(),
    )

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_sentry, "launch", "rviz_gazebo.launch.py")
        ),
        condition=IfCondition(LaunchConfiguration("rviz")),
        launch_arguments={
            "goal_follower": LaunchConfiguration("goal_follower"),
        }.items(),
    )

    return LaunchDescription(
        [
            AppendEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", field_models),
            AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", field_models),
            declare_x,
            declare_y,
            declare_z,
            declare_yaw,
            declare_gui,
            declare_camera,
            declare_render_engine,
            declare_gui_config,
            declare_rviz,
            declare_goal_follower,
            declare_odom_tf,
            OpaqueFunction(function=prepare_gazebo),
            spawn,
            rviz,
        ]
    )
