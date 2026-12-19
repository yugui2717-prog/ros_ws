import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


LIMIT_ATTRIBUTES = {
    "lower": "-3.14159265359",
    "upper": "3.14159265359",
    "effort": "10",
    "velocity": "1.0",
}

GM6020_2_INPUT = "sentry_motor_GM6020_2_frame_joint"
M4310_INPUT = "sentry_motor_M4310_1_frame_joint"
PITCH_JOINT = "sentry_gimbal_to_pitch_joint"
CRANK_JOINT = "sentry_gimbal_to_crank_joint"
COUPLER_JOINT = "sentry_crank_to_coupler_joint"

# Near zero-position derivatives are only used by JSP's internal mimic
# publication.  pitch_linkage_publisher.py replaces them with exact values.
PITCH_MIMIC = "0.903087005821312"
COUPLER_MIMIC = "0.857821719235652"

# The four-bar linkage reaches a singular boundary beyond this demonstration
# range.  Keep the only visible GM6020_2 slider inside the safe CAD travel.
GM6020_2_LOWER = "-0.5"
GM6020_2_UPPER = "0.5"


def set_revolute(joint, axis_xyz):
    joint.set("type", "revolute")

    axis = joint.find("axis")
    if axis is None:
        axis = ET.SubElement(joint, "axis")
    axis.set("xyz", axis_xyz)

    limit = joint.find("limit")
    if limit is None:
        limit = ET.SubElement(joint, "limit")
    for name, value in LIMIT_ATTRIBUTES.items():
        limit.set(name, value)


def set_mimic(joint, parent_joint, multiplier="1", offset="0"):
    mimic = joint.find("mimic")
    if mimic is None:
        mimic = ET.SubElement(joint, "mimic")
    mimic.set("joint", parent_joint)
    mimic.set("multiplier", multiplier)
    mimic.set("offset", offset)


def set_fixed(joint):
    joint.set("type", "fixed")
    for tag in ("axis", "limit"):
        element = joint.find(tag)
        if element is not None:
            joint.remove(element)


def load_robot_description(urdf_path):
    root = ET.parse(urdf_path).getroot()

    for joint in root.findall("joint"):
        child_link = joint.find("child").get("link")

        # The world root and sensor assembly must not move in this demo.
        if child_link in {"sentry_base_link", "sentry_sensors_link"}:
            set_fixed(joint)
        elif child_link == "sentry_feed_link":
            set_revolute(joint, "0 1 0")
            # Equal-diameter open belt between M4310 and the feed axis.
            # Only the M4310 slider remains visible in JSP.
            set_mimic(joint, M4310_INPUT, multiplier="1")
        elif child_link == "sentry_gimbal_link":
            set_revolute(joint, "0 1 0")
            # GM6020_1 is the yaw motor.  The GUI treats the gimbal joint as
            # dependent, so there is only one visible slider for this motion.
            set_mimic(joint, "sentry_motor_GM6020_1_frame_joint")
        elif child_link == "sentry_pitch_link":
            set_revolute(joint, "0 0 1")
            # Rocker joint on the real pitch bearing axis O_p.
            set_mimic(joint, GM6020_2_INPUT, multiplier=PITCH_MIMIC)
        elif child_link == "sentry_pitch_crank_link":
            set_revolute(joint, "0 0 1")
            # GM6020_2 local +Z is opposite gimbal +Z.
            set_mimic(joint, GM6020_2_INPUT, multiplier="-1")
        elif child_link == "sentry_pitch_coupler_link":
            set_revolute(joint, "0 0 1")
            # Relative angle with respect to the rotating crank.
            set_mimic(joint, GM6020_2_INPUT, multiplier=COUPLER_MIMIC)
        elif child_link.startswith("sentry_motor_") and child_link.endswith("_frame"):
            # M3508 links contain their motor and chassis-wheel meshes;
            # M350800 links contain only their two upper-wheel parts.
            # Other motor frames are TF-only and remain revolute for inspection.
            set_revolute(joint, "0 0 1")

    gm6020_2 = root.find(f"joint[@name='{GM6020_2_INPUT}']")
    assert gm6020_2 is not None
    gm6020_2.find("limit").set("lower", GM6020_2_LOWER)
    gm6020_2.find("limit").set("upper", GM6020_2_UPPER)

    return ET.tostring(root, encoding="unicode")


def generate_launch_description():
    share = Path(get_package_share_directory("sentry_swurdf_description"))
    urdf = share / "urdf" / "sentry_movable.urdf"
    rviz_config = share / "rviz" / "sentry.rviz"
    robot_description = load_robot_description(urdf)

    gui = LaunchConfiguration("gui")
    use_rviz = LaunchConfiguration("rviz")

    raw_joint_states = [("joint_states", "joint_states_raw")]

    return LaunchDescription([
        DeclareLaunchArgument(
            "gui", default_value="true",
            description="true: joint_state_publisher_gui sliders; false: joint_state_publisher",
        ),
        DeclareLaunchArgument(
            "rviz", default_value="true",
            description="Start RViz2",
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            name="joint_state_publisher_gui",
            condition=IfCondition(gui),
            remappings=raw_joint_states,
        ),
        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            name="joint_state_publisher",
            condition=UnlessCondition(gui),
            remappings=raw_joint_states,
        ),
        Node(
            package="sentry_swurdf_description",
            executable="pitch_linkage_publisher.py",
            name="pitch_linkage_publisher",
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", str(rviz_config)],
            condition=IfCondition(use_rviz),
        ),
    ])
