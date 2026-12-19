#!/usr/bin/env python3
"""Create a Gazebo-friendly URDF/SDF from sentry_movable.urdf.

The RViz model intentionally has zero-mass CAD groups and thousands of exact
part collisions.  Gazebo drops zero-mass links and the full collision soup is
unnecessarily expensive.  This exporter:

* removes the artificial world root and recentres base_link at the four wheel
  joints' centre (x/y) and axle height (z);
* rotates base-frame visual/collision/inertial origins into Gazebo's Z-up
  coordinate system;
* adds plausible approximate inertias to massless moving groups;
* keeps the detailed base collision boxes, removes small moving-part
  collisions, and adds four simple wheel cylinders;
* makes the six wheel joints continuous;
* optionally converts the result to SDF and adds Fortress plugins.

The original sentry.urdf and sentry_movable.urdf are never modified.
"""

from __future__ import annotations

import argparse
import copy
import math
import struct
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

PKG = Path(__file__).resolve().parents[1]
SOURCE = PKG / "urdf" / "sentry_movable.urdf"
URDF_OUT = PKG / "urdf" / "sentry_gazebo.urdf"
SDF_OUT = PKG / "urdf" / "sentry_gazebo.sdf"

WHEEL_JOINTS = [f"sentry_motor_M3508_{i}_frame_joint" for i in range(1, 5)]
UPPER_WHEEL_JOINTS = [
    "sentry_motor_M350800_1_frame_joint",
    "sentry_motor_M350800_2_frame_joint",
]
ALL_WHEEL_JOINTS = WHEEL_JOINTS + UPPER_WHEEL_JOINTS

PITCH_LINKAGE_JOINTS = {
    "sentry_motor_GM6020_2_frame_joint",
    "sentry_gimbal_to_crank_joint",
    "sentry_crank_to_coupler_joint",
    "sentry_gimbal_to_pitch_joint",
}
PITCH_LINKAGE_LINKS = {
    "sentry_pitch_link",
    "sentry_pitch_crank_link",
    "sentry_pitch_coupler_link",
    "sentry_motor_GM6020_2_frame",
    # These two upper-wheel motor frames are children of sentry_pitch_link.
    # Leaving gravity enabled on them applied a constant pitch torque even
    # after the carriage itself was made gravity-neutral.
    "sentry_motor_M350800_1_frame",
    "sentry_motor_M350800_2_frame",
}

# ROS navigation frames.  The exporter bakes the original world joint's
# RPY into sentry_base_link, so base_link -> sentry_base_link is identity;
# applying the old SolidWorks rotation a second time would rotate the robot.
BASE_FOOTPRINT_HEIGHT = 0.077
LIDAR_LINK = "front_mid360"
LIDAR_PARENT_JOINT = "base_to_sensors_joint"
LIDAR_XYZ_IN_SENSORS = np.array(
    [0.32149286831793, 0.061486194453633, 0.50190463870734103]
)
# Start with the lidar frame aligned to base_link.  This is an installation
# initial value; change it after comparing the point cloud with the field.
LIDAR_RPY_IN_BASE = np.zeros(3)

MASS = {
    "sentry_pitch_link": 1.2,
    "sentry_pitch_crank_link": 0.15,
    "sentry_pitch_coupler_link": 0.05,
    "sentry_motor_M4310_1_frame": 0.35,
    "sentry_motor_GM6020_1_frame": 0.08,
    "sentry_motor_GM6020_2_frame": 0.08,
    "sentry_motor_M350800_1_frame": 0.25,
    "sentry_motor_M350800_2_frame": 0.25,
    "sentry_motor_M2006_1_frame": 0.25,
}
for i in range(1, 5):
    MASS[f"sentry_motor_M3508_{i}_frame"] = 0.65

# Visual CAD bounds give a conservative inertia for groups without SolidWorks
# mass properties.  These are simulation-first approximations, not identified
# robot dynamics.
MESH_BOUNDS_CACHE: dict[str, np.ndarray] = {}


def vec(text: str | None, default=(0.0, 0.0, 0.0)) -> np.ndarray:
    if not text:
        return np.array(default, dtype=float)
    values = [float(v) for v in text.split()]
    if len(values) != 3:
        raise ValueError(f"Expected 3 numbers, got: {text!r}")
    return np.array(values, dtype=float)


def rpy_matrix(text: str | np.ndarray | None) -> np.ndarray:
    angles = text if isinstance(text, np.ndarray) else vec(text)
    return Rotation.from_euler("xyz", angles, degrees=False).as_matrix()


def format_vec(values) -> str:
    return " ".join(f"{float(v):.17g}" for v in values)


def get_origin(element: ET.Element, create: bool = False) -> ET.Element | None:
    origin = element.find("origin")
    if origin is None and create:
        origin = ET.Element("origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
        element.insert(0, origin)
    return origin


def transform_origin(element: ET.Element, rotation: np.ndarray, translation: np.ndarray) -> None:
    origin = get_origin(element, create=True)
    old_xyz = vec(origin.get("xyz"))
    old_rpy = vec(origin.get("rpy"))
    new_xyz = rotation @ old_xyz + translation
    new_rpy = Rotation.from_matrix(rotation @ rpy_matrix(old_rpy)).as_euler("xyz")
    origin.set("xyz", format_vec(new_xyz))
    origin.set("rpy", format_vec(new_rpy))


def add_ros_navigation_frames(root: ET.Element) -> None:
    """Add base_footprint/base_link and the sensor TF without new meshes."""
    sensors_joint = root.find(f"joint[@name='{LIDAR_PARENT_JOINT}']")
    if sensors_joint is None:
        raise ValueError("Expected base_to_sensors_joint")
    sensors_origin = get_origin(sensors_joint)
    sensors_rotation_in_gimbal = rpy_matrix(sensors_origin.get("rpy"))
    gimbal_joint_for_orientation = root.find("joint[@name='base_to_gimbal_joint']")
    if gimbal_joint_for_orientation is None:
        raise ValueError("Expected base_to_gimbal_joint")
    gimbal_rotation_in_base = rpy_matrix(
        get_origin(gimbal_joint_for_orientation).get("rpy")
    )
    sensors_rotation_in_base = gimbal_rotation_in_base @ sensors_rotation_in_gimbal

    # Desired sensor orientation in base_link -> orientation relative to the
    # existing sentry_sensors_link frame at big-yaw zero.
    lidar_rotation_in_sensors = (
        sensors_rotation_in_base.T @ rpy_matrix(LIDAR_RPY_IN_BASE)
    )
    lidar_rpy_in_sensors = Rotation.from_matrix(
        lidar_rotation_in_sensors
    ).as_euler("xyz")

    ET.SubElement(root, "link", {"name": "base_footprint"})
    ET.SubElement(root, "link", {"name": "base_link"})
    ET.SubElement(root, "link", {"name": LIDAR_LINK})

    footprint_joint = ET.SubElement(
        root, "joint", {"name": "base_footprint_to_base_link", "type": "fixed"}
    )
    ET.SubElement(footprint_joint, "parent", {"link": "base_footprint"})
    ET.SubElement(footprint_joint, "child", {"link": "base_link"})
    ET.SubElement(
        footprint_joint,
        "origin",
        {"xyz": f"0 0 {BASE_FOOTPRINT_HEIGHT}", "rpy": "0 0 0"},
    )

    base_joint = ET.SubElement(
        root,
        "joint",
        {"name": "base_link_to_sentry_base", "type": "fixed"},
    )
    ET.SubElement(base_joint, "parent", {"link": "base_link"})
    ET.SubElement(base_joint, "child", {"link": "sentry_base_link"})
    ET.SubElement(base_joint, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})

    # miniPC navigation addresses the robot as gimbal_yaw.  The CAD yaw link
    # is not z-up, so expose a rigid alias whose q=0 frame coincides with
    # base_link.  It still rotates with the real big-yaw joint.
    gimbal_joint = root.find("joint[@name='base_to_gimbal_joint']")
    if gimbal_joint is None:
        raise ValueError("Expected base_to_gimbal_joint")
    gimbal_origin = get_origin(gimbal_joint)
    gimbal_rotation = rpy_matrix(gimbal_origin.get("rpy"))
    alias_rpy = Rotation.from_matrix(gimbal_rotation.T).as_euler("xyz")
    ET.SubElement(root, "link", {"name": "gimbal_yaw"})
    alias_joint = ET.SubElement(
        root, "joint", {"name": "gimbal_yaw_alias_joint", "type": "fixed"}
    )
    ET.SubElement(alias_joint, "parent", {"link": "sentry_gimbal_link"})
    ET.SubElement(alias_joint, "child", {"link": "gimbal_yaw"})
    ET.SubElement(
        alias_joint,
        "origin",
        {"xyz": "0 0 0", "rpy": format_vec(alias_rpy)},
    )

    lidar_joint = ET.SubElement(
        root, "joint", {"name": "front_mid360_joint", "type": "fixed"}
    )
    ET.SubElement(lidar_joint, "parent", {"link": "sentry_sensors_link"})
    ET.SubElement(lidar_joint, "child", {"link": LIDAR_LINK})
    ET.SubElement(
        lidar_joint,
        "origin",
        {
            "xyz": format_vec(LIDAR_XYZ_IN_SENSORS),
            "rpy": format_vec(lidar_rpy_in_sensors),
        },
    )


def load_stl_bounds(filename: str) -> np.ndarray:
    if filename in MESH_BOUNDS_CACHE:
        return MESH_BOUNDS_CACHE[filename]
    prefix = "package://sentry_swurdf_description/"
    if not filename.startswith(prefix):
        raise ValueError(f"Only package-local meshes are supported: {filename}")
    path = PKG / filename[len(prefix):]
    data = path.read_bytes()
    if len(data) >= 84:
        triangle_count = struct.unpack_from("<I", data, 80)[0]
        expected = 84 + 50 * triangle_count
    else:
        triangle_count = -1
        expected = -1
    if expected == len(data):
        dtype = np.dtype(
            [("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)), ("attr", "<u2")]
        )
        triangles = np.frombuffer(data, dtype=dtype, count=triangle_count, offset=84)
        vertices = triangles["vertices"].reshape(-1, 3).astype(float)
    else:
        vertices = []
        for line in data.decode("utf-8", "ignore").splitlines():
            fields = line.strip().split()
            if fields and fields[0] == "vertex":
                vertices.append([float(v) for v in fields[1:4]])
        vertices = np.asarray(vertices, dtype=float)
    if vertices.size == 0:
        bounds = np.zeros((2, 3))
    else:
        bounds = np.vstack((vertices.min(axis=0), vertices.max(axis=0)))
    MESH_BOUNDS_CACHE[filename] = bounds
    return bounds


def corners(bounds: np.ndarray) -> np.ndarray:
    lo, hi = bounds
    return np.array(
        [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
    )


def link_visual_bounds(link: ET.Element) -> tuple[np.ndarray, np.ndarray]:
    points = []
    for visual in link.findall("visual"):
        mesh = visual.find("geometry/mesh")
        if mesh is None:
            continue
        bounds = load_stl_bounds(mesh.get("filename", ""))
        scale = vec(mesh.get("scale"), default=(1.0, 1.0, 1.0))
        origin = get_origin(visual)
        xyz = vec(origin.get("xyz")) if origin is not None else np.zeros(3)
        rpy = origin.get("rpy") if origin is not None else None
        rotation = rpy_matrix(rpy)
        points.append(corners(bounds * scale) @ rotation.T + xyz)
    if not points:
        return np.zeros(3), np.full(3, 0.04)
    vertices = np.vstack(points)
    lo = vertices.min(axis=0)
    hi = vertices.max(axis=0)
    center = (lo + hi) / 2.0
    size = np.maximum(hi - lo, 0.01)
    return center, size


def add_box_inertial(link: ET.Element, mass: float, center: np.ndarray, size: np.ndarray) -> None:
    old = link.find("inertial")
    if old is not None:
        link.remove(old)
    inertial = ET.Element("inertial")
    ET.SubElement(
        inertial,
        "origin",
        {"xyz": format_vec(center), "rpy": "0 0 0"},
    )
    ET.SubElement(inertial, "mass", {"value": f"{mass:.9g}"})
    ixx = mass * (size[1] ** 2 + size[2] ** 2) / 12.0
    iyy = mass * (size[0] ** 2 + size[2] ** 2) / 12.0
    izz = mass * (size[0] ** 2 + size[1] ** 2) / 12.0
    ET.SubElement(
        inertial,
        "inertia",
        {
            "ixx": f"{max(ixx, 1e-6):.9g}",
            "ixy": "0",
            "ixz": "0",
            "iyy": f"{max(iyy, 1e-6):.9g}",
            "iyz": "0",
            "izz": f"{max(izz, 1e-6):.9g}",
        },
    )
    link.insert(0, inertial)


def world_joint_positions(root: ET.Element) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    joints = {
        joint.find("child").get("link"): joint
        for joint in root.findall("joint")
        if joint.find("child") is not None
    }

    def pose(link_name: str) -> tuple[np.ndarray, np.ndarray]:
        if link_name == "world":
            return np.zeros(3), np.eye(3)
        joint = joints[link_name]
        parent = joint.find("parent").get("link")
        parent_xyz, parent_rotation = pose(parent)
        origin = get_origin(joint)
        xyz = vec(origin.get("xyz")) if origin is not None else np.zeros(3)
        rpy = origin.get("rpy") if origin is not None else None
        rotation = rpy_matrix(rpy)
        return parent_xyz + parent_rotation @ xyz, parent_rotation @ rotation

    result = {}
    for link in joints:
        result[link] = pose(link)
    return result


def export_urdf() -> tuple[Path, np.ndarray]:
    tree = ET.parse(SOURCE)
    root = tree.getroot()
    if root.tag != "robot":
        raise ValueError("Source is not a URDF robot")

    poses = world_joint_positions(root)
    wheel_link_names = [f"sentry_motor_M3508_{i}_frame" for i in range(1, 5)]
    center = np.mean([poses[name][0] for name in wheel_link_names], axis=0)

    root_joint = root.find("joint[@name='world_to_sentry_base_fixed']")
    if root_joint is None:
        raise ValueError("Expected world_to_sentry_base_fixed in sentry_movable.urdf")
    root_origin = get_origin(root_joint)
    root_rotation = rpy_matrix(root_origin.get("rpy"))
    root_translation = vec(root_origin.get("xyz"))

    # Remove the artificial world root and its fixed joint.
    root.remove(root_joint)
    world_link = root.find("link[@name='world']")
    if world_link is not None:
        root.remove(world_link)

    # New base coordinates: p_new = R * p_old + root_xyz - center.
    # R is the old world->base rotation, and center is the desired new origin
    # expressed in old world coordinates.
    translation = root_translation - center
    base_link = root.find("link[@name='sentry_base_link']")
    for tag in ("visual", "collision", "inertial"):
        for element in base_link.findall(tag):
            transform_origin(element, root_rotation, translation)

    # Every joint directly attached to base must receive the same left
    # transform.  Joint axes stay in their child joint frames.
    for joint in root.findall("joint"):
        parent = joint.find("parent").get("link")
        if parent == "sentry_base_link":
            transform_origin(joint, root_rotation, translation)

    # Add missing mass properties before conversion.  Existing positive CAD
    # inertials (base/feed/gimbal/sensors) are retained.
    for link in root.findall("link"):
        name = link.get("name")
        inertial = link.find("inertial")
        mass_element = inertial.find("mass") if inertial is not None else None
        mass = float(mass_element.get("value")) if mass_element is not None else 0.0
        if mass > 0.0:
            continue
        approximate_mass = MASS.get(name, 0.05)
        center_local, size = link_visual_bounds(link)
        add_box_inertial(link, approximate_mass, center_local, size)

    # Replace the hundreds of tiny CAD collision boxes with one upper-body
    # box.  Moving-part collisions are dropped; four wheel cylinders below
    # provide ground contact.  Visual meshes are untouched.
    for link in root.findall("link"):
        for collision in list(link.findall("collision")):
            link.remove(collision)

    base_link = root.find("link[@name='sentry_base_link']")
    base_collision = ET.SubElement(
        base_link, "collision", {"name": "base_simplified_collision"}
    )
    ET.SubElement(
        base_collision,
        "origin",
        {"xyz": "0 0 0.16", "rpy": "0 0 0"},
    )
    base_geometry = ET.SubElement(base_collision, "geometry")
    ET.SubElement(base_geometry, "box", {"size": "0.54 0.54 0.12"})

    for index in range(1, 5):
        name = f"sentry_motor_M3508_{index}_frame"
        link = root.find(f"link[@name='{name}']")
        collision = ET.SubElement(link, "collision", {"name": f"wheel_{index}_collision"})
        ET.SubElement(
            collision,
            "origin",
            {
                # The wheel is offset along the motor/wheel axle (local Z).
                "xyz": "0 0 -0.11308673873",
                "rpy": "0 0 0",
            },
        )
        geometry = ET.SubElement(collision, "geometry")
        # The 231 wheel visuals per M3508 group have a measured outer radius
        # of 0.07697 m and axial width of 0.039 m.  The previous 0.1005 m
        # cylinder made the collision wheel touch before the visible tire.
        ET.SubElement(geometry, "cylinder", {"radius": "0.077", "length": "0.040"})
        surface = ET.SubElement(collision, "surface")
        friction = ET.SubElement(surface, "friction")
        ode = ET.SubElement(friction, "ode")
        ET.SubElement(ode, "mu").text = "1.2"
        ET.SubElement(ode, "mu2").text = "1.0"

    # Upper M350800 wheels are visual rotating parts and do not support the
    # robot, but continuous joints make their position commands natural.
    for name in ALL_WHEEL_JOINTS:
        joint = root.find(f"joint[@name='{name}']")
        if joint is None:
            raise ValueError(f"Missing wheel joint {name}")
        joint.set("type", "continuous")
        limit = joint.find("limit")
        if limit is not None:
            joint.remove(limit)
        axis = joint.find("axis")
        if axis is None:
            ET.SubElement(joint, "axis", {"xyz": "0 0 1"})
        # The wheels have no motor controller in this basic Gazebo model.
        # Small viscous damping prevents residual contact motion from making
        # the unsupported continuous axles spin forever at zero cmd_vel.
        dynamics = joint.find("dynamics")
        if dynamics is None:
            dynamics = ET.SubElement(joint, "dynamics")
        dynamics.set("damping", "0.05")
        dynamics.set("friction", "0.0")

    add_ros_navigation_frames(root)

    ET.indent(tree, space="  ")
    tree.write(URDF_OUT, encoding="utf-8", xml_declaration=True)
    return URDF_OUT, center


def add_mid360_sensors(model: ET.Element, urdf_root: ET.Element) -> None:
    """Attach lidar/IMU to the big-yaw link with the correct relative pose."""
    gimbal_joint = urdf_root.find("joint[@name='base_to_gimbal_joint']")
    sensors_joint = urdf_root.find("joint[@name='base_to_sensors_joint']")
    lidar_joint = urdf_root.find("joint[@name='front_mid360_joint']")
    if gimbal_joint is None or sensors_joint is None or lidar_joint is None:
        raise ValueError("Missing gimbal/sensor TF joints")
    if sensors_joint.find("parent").get("link") != "sentry_gimbal_link":
        raise ValueError("The MID360 assembly must be parented to sentry_gimbal_link")

    gimbal_origin = gimbal_joint.find("origin")
    sensors_origin = sensors_joint.find("origin")
    lidar_origin = lidar_joint.find("origin")
    gimbal_xyz = vec(gimbal_origin.get("xyz"))
    gimbal_rotation = rpy_matrix(gimbal_origin.get("rpy"))
    sensors_xyz = vec(sensors_origin.get("xyz"))
    sensors_rotation = rpy_matrix(sensors_origin.get("rpy"))
    lidar_xyz = vec(lidar_origin.get("xyz"))
    lidar_rotation = rpy_matrix(lidar_origin.get("rpy"))

    gimbal_sensor_xyz = sensors_xyz + sensors_rotation @ lidar_xyz
    gimbal_sensor_rotation = sensors_rotation @ lidar_rotation
    gimbal_sensor_rpy = Rotation.from_matrix(gimbal_sensor_rotation).as_euler("xyz")
    sensor_pose = (
        f"{format_vec(gimbal_sensor_xyz)} {format_vec(gimbal_sensor_rpy)}"
    )

    gimbal_link = model.find("link[@name='sentry_gimbal_link']")
    if gimbal_link is None:
        raise RuntimeError("Gazebo model has no sentry_gimbal_link")

    lidar = ET.SubElement(
        gimbal_link, "sensor", {"name": "front_mid360_lidar", "type": "gpu_lidar"}
    )
    ET.SubElement(lidar, "ignition_frame_id").text = LIDAR_LINK
    ET.SubElement(lidar, "always_on").text = "1"
    ET.SubElement(lidar, "update_rate").text = "10"
    ET.SubElement(lidar, "visualize").text = "false"
    # Fortress publishes LaserScan on the configured topic and the packed
    # point cloud on <topic>/points.  Keeping the base topic at /sentry/lidar
    # therefore gives PointCloudPacked at /sentry/lidar/points.
    ET.SubElement(lidar, "topic").text = "/sentry/lidar"
    ET.SubElement(lidar, "pose").text = sensor_pose
    scan = ET.SubElement(lidar, "lidar")
    scan_tree = ET.SubElement(scan, "scan")
    horizontal = ET.SubElement(scan_tree, "horizontal")
    # 32 x 800 = 25,600 points/frame, close to one 10 Hz Mid-360 scan's
    # roughly 20k points.  1875 horizontal samples tripled the point load
    # and dropped to about 5-6 Hz under VMware's software rendering.
    ET.SubElement(horizontal, "samples").text = "800"
    ET.SubElement(horizontal, "resolution").text = "1"
    ET.SubElement(horizontal, "min_angle").text = "-3.141592653589793"
    ET.SubElement(horizontal, "max_angle").text = "3.141592653589793"
    vertical = ET.SubElement(scan_tree, "vertical")
    ET.SubElement(vertical, "samples").text = "32"
    ET.SubElement(vertical, "min_angle").text = "-0.12217304764"
    ET.SubElement(vertical, "max_angle").text = "0.90757121104"
    scan_range = ET.SubElement(scan, "range")
    ET.SubElement(scan_range, "min").text = "0.1"
    ET.SubElement(scan_range, "max").text = "40.0"
    ET.SubElement(scan_range, "resolution").text = "0.01"
    noise = ET.SubElement(scan, "noise")
    ET.SubElement(noise, "type").text = "gaussian"
    ET.SubElement(noise, "mean").text = "0.0"
    ET.SubElement(noise, "stddev").text = "0.01"

    imu = ET.SubElement(
        gimbal_link, "sensor", {"name": "front_mid360_imu", "type": "imu"}
    )
    ET.SubElement(imu, "ignition_frame_id").text = LIDAR_LINK
    ET.SubElement(imu, "always_on").text = "1"
    ET.SubElement(imu, "update_rate").text = "200"
    ET.SubElement(imu, "visualize").text = "false"
    ET.SubElement(imu, "topic").text = "/sentry/imu"
    ET.SubElement(imu, "pose").text = sensor_pose
    imu_data = ET.SubElement(imu, "imu")
    for axis in ("angular_velocity", "linear_acceleration"):
        axis_element = ET.SubElement(imu_data, axis)
        stddev = "2e-4" if axis == "angular_velocity" else "1.7e-2"
        for component in ("x", "y", "z"):
            component_element = ET.SubElement(axis_element, component)
            component_noise = ET.SubElement(
                component_element, "noise", {"type": "gaussian"}
            )
            ET.SubElement(component_noise, "mean").text = "0.0"
            ET.SubElement(component_noise, "stddev").text = stddev


def add_plugin(model: ET.Element, filename: str, name: str, values: dict[str, str]) -> None:
    plugin = ET.SubElement(model, "plugin", {"filename": filename, "name": name})
    for key, value in values.items():
        ET.SubElement(plugin, key).text = value


def export_sdf(urdf_path: Path) -> Path:
    urdf_root = ET.parse(urdf_path).getroot()

    # Keep sentry_base_link as the Gazebo model root so existing spawn heights
    # and VelocityControl behavior stay unchanged.  The base_footprint/base_link
    # chain is for ROS TF/Nav2 and is intentionally omitted from conversion.
    conversion_root = copy.deepcopy(urdf_root)
    for joint_name in ("base_footprint_to_base_link", "base_link_to_sentry_base"):
        joint = conversion_root.find(f"joint[@name='{joint_name}']")
        if joint is not None:
            conversion_root.remove(joint)
    for link_name in ("base_footprint", "base_link"):
        link = conversion_root.find(f"link[@name='{link_name}']")
        if link is not None:
            conversion_root.remove(link)

    with tempfile.TemporaryDirectory(prefix="sentry_sdf_conversion_") as temp_dir:
        conversion_path = Path(temp_dir) / "sentry_core.urdf"
        ET.ElementTree(conversion_root).write(
            conversion_path, encoding="utf-8", xml_declaration=True
        )
        result = subprocess.run(
            ["gz", "sdf", "-p", str(conversion_path)],
            check=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
    SDF_OUT.write_text(result.stdout, encoding="utf-8")
    tree = ET.parse(SDF_OUT)
    root = tree.getroot()
    model = root.find("model")
    if model is None:
        raise RuntimeError("gz sdf output has no model")
    model.set("name", "sentry")

    # Navigation/SLAM lock: MID360 and IMU are mounted on sentry_gimbal_link.
    # In Gazebo the passive yaw joint can swing tens of degrees during chassis
    # turns even with a zero target, which makes Point-LIO see gimbal motion as
    # base motion and diverge.  Keep the gimbal rigidly fixed to the chassis
    # for the planar navigation simulation.  Real gimbal motion belongs in the
    # hardware/URDF path (or needs a dedicated stabilizer/compensation).
    gimbal_joint = model.find("joint[@name='base_to_gimbal_joint']")
    if gimbal_joint is not None:
        gimbal_joint.set("type", "fixed")
        gimbal_axis = gimbal_joint.find("axis")
        if gimbal_axis is not None:
            gimbal_joint.remove(gimbal_axis)

    # Check that zero-mass link pruning did not happen.
    expected_links = {link.get("name") for link in conversion_root.findall("link")}
    fixed_children = {
        joint.find("child").get("link")
        for joint in urdf_root.findall("joint")
        if joint.get("type") == "fixed"
    }
    required_links = expected_links - fixed_children
    actual_links = {link.get("name") for link in model.findall("link")}
    missing = required_links - actual_links
    if missing:
        raise RuntimeError(f"Gazebo dropped moving/root links: {sorted(missing)}")

    add_mid360_sensors(model, urdf_root)

    add_plugin(
        model,
        "ignition-gazebo-joint-state-publisher-system",
        "ignition::gazebo::systems::JointStatePublisher",
        {"topic": "/sentry/joint_state"},
    )
    add_plugin(
        model,
        "ignition-gazebo-odometry-publisher-system",
        "ignition::gazebo::systems::OdometryPublisher",
        {
            "dimensions": "2",
            "odom_frame": "odom",
            "robot_base_frame": "base_footprint",
            "odom_topic": "/model/sentry/odometry",
            "odom_publish_frequency": "50",
        },
    )
    # The CAD wheel axes are arranged around the chassis and do not match the
    # standard differential/mecanum plugin assumptions.  VelocityControl is a
    # stable kinematic-first interface for field import and navigation tests;
    # it moves the base directly and does not claim wheel-ground dynamics.
    add_plugin(
        model,
        "ignition-gazebo-velocity-control-system",
        "ignition::gazebo::systems::VelocityControl",
        {"topic": "/model/sentry/cmd_vel"},
    )

    # The URDF mimic relations and the RViz four-bar solver are not physics
    # constraints in Gazebo.  Hold every non-drive axis at its CAD zero pose
    # until the external command relay is started.  Each explicit command
    # topic can later be bridged to ROS 2.
    wheel_joint_names = set(WHEEL_JOINTS)
    sdf_links = {link.get("name"): link for link in model.findall("link")}
    for joint in model.findall("joint"):
        name = joint.get("name")
        if name in wheel_joint_names or name == "base_to_gimbal_joint":
            # base_to_gimbal_joint is fixed for navigation/SLAM (see above).
            continue
        child_name = joint.find("child").text
        inertia = sdf_links[child_name].find("inertial/inertia")
        izz = max(float(inertia.findtext("izz", default="0.001")), 1e-6)
        # Scale the PID to the tiny motor inertias.  A uniform p=100 made
        # the small M350800/GM6020 axes oscillate at the physics step.
        p_gain = min(20.0, max(0.2, 400.0 * izz))
        d_gain = min(2.0, max(0.005, 1.6 * math.sqrt(p_gain * izz)))
        i_gain = min(0.5, max(0.01, 0.05 * p_gain))
        if name in PITCH_LINKAGE_JOINTS:
            if name == "sentry_gimbal_to_pitch_joint":
                # The main pitch carriage has much larger inertia and is
                # stable with the CAD-scaled gain.  Disable integral action:
                # it stored gravity torque and caused slow limit cycles.
                p_gain = max(p_gain, 5.0)
                d_gain = max(d_gain, 0.35)
            else:
                # These links have I ~ 2e-5..6e-5 kg m^2.  p=5 put their
                # discrete closed-loop bandwidth close to the 500 Hz physics
                # Nyquist limit and produced visible high-frequency chatter.
                p_gain = 0.5
                d_gain = 0.02
            i_gain = 0.0
        add_plugin(
            model,
            "ignition-gazebo-joint-position-controller-system",
            "ignition::gazebo::systems::JointPositionController",
            {
                "joint_name": name,
                "topic": f"/sentry/joint/{name}/cmd_pos",
                "initial_position": "0",
                "p_gain": f"{p_gain:.6g}",
                "i_gain": f"{i_gain:.6g}",
                "d_gain": f"{d_gain:.6g}",
                "i_min": "-2",
                "i_max": "2",
                "cmd_min": "-3" if name in PITCH_LINKAGE_JOINTS else "-10",
                "cmd_max": "3" if name in PITCH_LINKAGE_JOINTS else "10",
            },
        )

    # These visual/contact-free linkage parts are carried by the gimbal and
    # position controlled.  Gravity on their tiny approximated masses causes
    # steady droop and integral/limit-cycle oscillation; disabling gravity
    # for only this subassembly makes the coordinated targets repeatable.
    for link in model.findall("link"):
        if link.get("name") in PITCH_LINKAGE_LINKS:
            gravity = ET.Element("gravity")
            gravity.text = "false"
            # SDF expects <gravity> before <pose>/<inertial>/<visual>.
            link.insert(0, gravity)

    ET.indent(tree, space="  ")
    tree.write(SDF_OUT, encoding="utf-8", xml_declaration=True)
    return SDF_OUT


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--no-sdf", action="store_true", help="Only write sentry_gazebo.urdf")
    args = parser.parse_args()
    urdf_path, center = export_urdf()
    print(f"Wrote {urdf_path}")
    print(f"Recentred root at old-world wheel centre {format_vec(center)}")
    if not args.no_sdf:
        sdf_path = export_sdf(urdf_path)
        print(f"Wrote {sdf_path}")


if __name__ == "__main__":
    main()
