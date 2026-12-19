#!/usr/bin/env python3
"""Open the miniPC RMUL field and spawn this sentry.

This deliberately does not include rmu_gazebo_simulator's robot spawner,
referee system, radar/camera bridges, or rmoss robot-base nodes.
"""

import os
import re
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def prepare_gazebo(context, *args, **kwargs):
    pkg_rmu = get_package_share_directory("rmu_gazebo_simulator")
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")

    world = LaunchConfiguration("world").perform(context)
    x = float(LaunchConfiguration("x").perform(context))
    y = float(LaunchConfiguration("y").perform(context))
    gui_enabled = LaunchConfiguration("gui").perform(context).lower() not in {
        "false",
        "0",
    }
    follow_spawn = LaunchConfiguration("camera_follow_spawn").perform(context).lower() not in {
        "false",
        "0",
    }
    gui_config_path = LaunchConfiguration("gui_config_path").perform(context)
    world_sdf_path = os.path.join(
        pkg_rmu, "resource", "worlds", f"{world}_world.sdf"
    )

    gz_args = [world_sdf_path, " -r"]
    if gui_enabled:
        if follow_spawn:
            # Use a temporary copy so the original rmu GUI config is untouched.
            # A top-down view at the spawn XY ensures the robot is visible even
            # when the selected field's default camera points elsewhere.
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
                resolved_gui_config = os.path.join(
                    tempfile.gettempdir(),
                    f"sentry_gui_config_{os.getpid()}.config",
                )
                with open(resolved_gui_config, "w", encoding="utf-8") as stream:
                    stream.write(gui_text)
                gui_config_path = resolved_gui_config
        gz_args.extend([" --gui-config ", gui_config_path, " --render-engine ogre"])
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
    pkg_rmu = get_package_share_directory("rmu_gazebo_simulator")
    default_gui_config = os.path.join(pkg_rmu, "resource", "ign", "gui.config")

    declare_world = DeclareLaunchArgument(
        "world",
        default_value="rmul_2025",
        description="One of rmu_gazebo_simulator's world prefixes, e.g. rmul_2025/rmuc_2025.",
    )
    declare_gui = DeclareLaunchArgument(
        "gui_config_path", default_value=default_gui_config
    )
    declare_gui_enabled = DeclareLaunchArgument(
        "gui",
        default_value="true",
        description="Set false to run Gazebo server only (headless).",
    )
    declare_camera = DeclareLaunchArgument(
        "camera_follow_spawn",
        default_value="true",
        description="Move the initial top-down GUI camera to x/y spawn coordinates.",
    )
    declare_x = DeclareLaunchArgument(
        "x",
        default_value="-4.3",
        description=(
            "Spawn x. -4.3 is flat floor; x=-4.8, y=3.5 straddles the "
            "approximately 2 mm high red_supply plate edge."
        ),
    )
    declare_y = DeclareLaunchArgument("y", default_value="3.5")
    declare_z = DeclareLaunchArgument(
        "z",
        default_value="0.277",
        description=(
            "Root height above world origin; RMU 2025 floor is at z=0.2 "
            "and the wheel bottom is about 0.077 m below the root."
        ),
    )
    declare_yaw = DeclareLaunchArgument("yaw", default_value="0.0")

    spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_sentry, "launch", "spawn_sentry.launch.py")
        ),
        launch_arguments={
            "x": LaunchConfiguration("x"),
            "y": LaunchConfiguration("y"),
            "z": LaunchConfiguration("z"),
            "yaw": LaunchConfiguration("yaw"),
            "bridge_clock": "true",
        }.items(),
    )

    return LaunchDescription(
        [
            declare_world,
            declare_gui,
            declare_gui_enabled,
            declare_camera,
            declare_x,
            declare_y,
            declare_z,
            declare_yaw,
            OpaqueFunction(function=prepare_gazebo),
            spawn,
        ]
    )
