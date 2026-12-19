#!/usr/bin/env python3
"""Validate package-local meshes, demo linkages, and Gazebo export integrity."""

from pathlib import Path
import xml.etree.ElementTree as ET

PKG = Path(__file__).resolve().parents[1]
RVIZ_URDFS = [PKG / "urdf" / "sentry.urdf", PKG / "urdf" / "sentry_movable.urdf"]
GAZEBO_URDF = PKG / "urdf" / "sentry_gazebo.urdf"
GAZEBO_SDF = PKG / "urdf" / "sentry_gazebo.sdf"
PACKAGE_PREFIX = "package://sentry_swurdf_description/"
MODEL_PREFIX = "model://sentry_swurdf_description/"


def check_mesh_file(filename: str) -> str | None:
    """Return a local filesystem path for a package mesh, or None if external."""
    if filename.startswith(PACKAGE_PREFIX):
        relative = filename[len(PACKAGE_PREFIX):]
    elif filename.startswith(MODEL_PREFIX):
        relative = filename[len(MODEL_PREFIX):]
    else:
        return None
    return str(PKG / relative)


def validate_urdf(path: Path, *, equal_visual_collision: bool) -> dict[str, int]:
    root = ET.parse(path).getroot()
    missing = []
    other_package = []
    mesh_count = 0
    for mesh in root.findall(".//mesh"):
        mesh_count += 1
        filename = mesh.get("filename", "")
        local_path = check_mesh_file(filename)
        if local_path is None:
            other_package.append(filename)
        elif not Path(local_path).is_file():
            missing.append(filename)

    visuals = len(root.findall(".//visual"))
    collisions = len(root.findall(".//collision"))
    if equal_visual_collision:
        assert visuals == collisions, (path, visuals, collisions)
    assert not missing, f"{path}: missing meshes: {missing[:5]}"
    assert not other_package, f"{path}: non-local mesh references: {other_package[:5]}"
    return {
        "links": len(root.findall("link")),
        "joints": len(root.findall("joint")),
        "visuals": visuals,
        "collisions": collisions,
        "mesh_references": mesh_count,
    }


def validate_gazebo_sdf(path: Path) -> dict[str, int]:
    root = ET.parse(path).getroot()
    models = root.findall("model")
    assert len(models) == 1 and models[0].get("name") == "sentry", (
        "Expected one model named 'sentry'"
    )
    model = models[0]

    missing = []
    external = []
    for mesh in model.findall(".//mesh"):
        uri = mesh.findtext("uri", default="")
        local_path = check_mesh_file(uri)
        if local_path is None:
            external.append(uri)
        elif not Path(local_path).is_file():
            missing.append(uri)
    assert not missing, f"{path}: missing SDF meshes: {missing[:5]}"
    assert not external, f"{path}: external SDF meshes: {external[:5]}"

    stats = {
        "links": len(model.findall("link")),
        "joints": len(model.findall("joint")),
        "visuals": len(model.findall(".//visual")),
        "collisions": len(model.findall(".//collision")),
        "mesh_references": len(model.findall(".//mesh")),
        "plugins": len(model.findall("plugin")),
    }
    assert stats["links"] == 16, stats
    assert stats["joints"] == 15, stats
    assert stats["collisions"] == 5, stats
    assert stats["plugins"] == 14, stats

    sensors = {sensor.get("name"): sensor for sensor in model.findall("link/sensor")}
    assert "front_mid360_lidar" in sensors
    assert "front_mid360_imu" in sensors
    sensor_parent = {
        sensor.get("name"): link.get("name")
        for link in model.findall("link")
        for sensor in link.findall("sensor")
    }
    assert sensor_parent["front_mid360_lidar"] == "sentry_gimbal_link", sensor_parent
    assert sensor_parent["front_mid360_imu"] == "sentry_gimbal_link", sensor_parent
    lidar = sensors["front_mid360_lidar"]
    imu = sensors["front_mid360_imu"]
    assert lidar.get("type") == "gpu_lidar"
    assert lidar.findtext("topic") == "/sentry/lidar"
    assert lidar.findtext("update_rate") == "10"
    assert lidar.findtext("ignition_frame_id") == "front_mid360"
    assert lidar.findtext("lidar/scan/vertical/samples") == "32"
    assert imu.get("type") == "imu"
    assert imu.findtext("topic") == "/sentry/imu"
    assert imu.findtext("update_rate") == "200"
    assert imu.findtext("ignition_frame_id") == "front_mid360"

    plugin_names = {plugin.get("name") for plugin in model.findall("plugin")}
    assert "ignition::gazebo::systems::OdometryPublisher" in plugin_names
    gravity_neutral = {
        "sentry_pitch_link",
        "sentry_pitch_crank_link",
        "sentry_pitch_coupler_link",
        "sentry_motor_GM6020_2_frame",
        "sentry_motor_M350800_1_frame",
        "sentry_motor_M350800_2_frame",
    }
    for name in gravity_neutral:
        gravity = model.find(f"link[@name='{name}']/gravity")
        assert gravity is not None and gravity.text == "false", name
    return stats


def main() -> None:
    required = [
        "launch/move_demo.launch.py",
        "launch/display.launch.py",
        "launch/spawn_sentry.launch.py",
        "launch/rviz_gazebo.launch.py",
        "launch/rmul2027_sentry.launch.py",
        "launch/rmul2027_minipc_nav.launch.py",
        "launch/minipc_navigation.launch.py",
        "launch/empty_gazebo_sentry.launch.py",
        "launch/rmul_2025_sentry.launch.py",
        "config/sentry_ros_gz_bridge.yaml",
        "config/minipc_sentry_simulation_overrides.yaml",
        "rviz/gazebo_sentry.rviz",
        "worlds/empty.sdf",
        "package.xml",
    ]
    # The source tree additionally contains the build file and runtime script;
    # the installed share directory does not need copies of those two files.
    if (PKG / "scripts").is_dir():
        required.extend(
            [
                "CMakeLists.txt",
                "scripts/pitch_linkage_publisher.py",
                "scripts/gazebo_pitch_controller.py",
                "scripts/odom_tf_broadcaster.py",
                "scripts/goal_pose_follower.py",
            ]
        )
    for relative in required:
        assert (PKG / relative).is_file(), f"missing {relative}"

    rviz_launch = (PKG / "launch/rviz_gazebo.launch.py").read_text(encoding="utf-8")
    assert "goal_pose_follower.py" in rviz_launch
    assert 'declare_goal_follower = DeclareLaunchArgument' in rviz_launch
    assert '"goal_follower"' in rviz_launch
    rviz_config = (PKG / "rviz/gazebo_sentry.rviz").read_text(encoding="utf-8")
    assert "rviz_default_plugins/SetGoal" in rviz_config
    assert "Value: /goal_pose" in rviz_config
    rmul2027_launch = (PKG / "launch/rmul2027_sentry.launch.py").read_text(
        encoding="utf-8"
    )
    assert 'declare_goal_follower = DeclareLaunchArgument' in rmul2027_launch
    assert '"goal_follower": LaunchConfiguration("goal_follower")' in rmul2027_launch
    assert 'declare_odom_tf = DeclareLaunchArgument' in rmul2027_launch

    minipc_launch = (PKG / "launch/minipc_navigation.launch.py").read_text(
        encoding="utf-8"
    )
    assert "bringup_launch.py" in minipc_launch
    assert "_deep_merge(params, overrides)" in minipc_launch
    integrated_launch = (
        PKG / "launch/rmul2027_minipc_nav.launch.py"
    ).read_text(encoding="utf-8")
    assert '"goal_follower": "false"' in integrated_launch
    assert '"odom_tf_broadcast": "false"' in integrated_launch
    assert "OpaqueFunction(function=launch_setup)" in integrated_launch
    assert '"rviz": rviz' in integrated_launch
    assert '"use_composition": value("use_composition")' in integrated_launch

    overrides = (
        PKG / "config/minipc_sentry_simulation_overrides.yaml"
    ).read_text(encoding="utf-8")
    point_lio_block = overrides.split("point_lio:", 1)[1].split(
        "fake_vel_transform:", 1
    )[0]
    assert "use_sim_time: true" in point_lio_block
    small_gicp_block = overrides.split("small_gicp_relocalization:", 1)[1]
    assert "base_frame: front_mid360" in small_gicp_block
    assert "lidar_frame: front_mid360" in small_gicp_block
    assert "robot_base_frame: base_footprint" in small_gicp_block
    assert "init_pose: [1.25, 6.75, 0.0, 0.0, 0.0, 0.0]" in small_gicp_block

    for path in RVIZ_URDFS:
        result = validate_urdf(path, equal_visual_collision=True)
        print(path.name, result)

    gazebo_stats = validate_urdf(GAZEBO_URDF, equal_visual_collision=False)
    assert gazebo_stats["collisions"] == 5, gazebo_stats
    assert gazebo_stats["mesh_references"] == 1886, gazebo_stats
    assert gazebo_stats["links"] == 21, gazebo_stats
    assert gazebo_stats["joints"] == 20, gazebo_stats
    print(GAZEBO_URDF.name, gazebo_stats)

    movable = ET.parse(RVIZ_URDFS[1]).getroot()
    joints = {j.get("name"): j for j in movable.findall("joint")}
    required_mimics = {
        "base_to_feed_joint": "sentry_motor_M4310_1_frame_joint",
        "base_to_gimbal_joint": "sentry_motor_GM6020_1_frame_joint",
        "sentry_gimbal_to_pitch_joint": "sentry_motor_GM6020_2_frame_joint",
    }
    for name, input_joint in required_mimics.items():
        joint = joints[name]
        mimic = joint.find("mimic")
        assert mimic is not None, f"{name} has no mimic"
        assert mimic.get("joint") == input_joint
    assert joints["base_to_sensors_joint"].get("type") == "fixed"
    assert joints["world_to_sentry_base_fixed"].get("type") == "fixed"

    gazebo_root = ET.parse(GAZEBO_URDF).getroot()
    gazebo_joints = {j.get("name"): j for j in gazebo_root.findall("joint")}
    assert gazebo_root.find("link[@name='world']") is None
    for frame in ("base_footprint", "base_link", "gimbal_yaw", "front_mid360"):
        assert gazebo_root.find(f"link[@name='{frame}']") is not None, frame
    footprint_joint = gazebo_joints["base_footprint_to_base_link"]
    assert footprint_joint.get("type") == "fixed"
    footprint_xyz = footprint_joint.find("origin").get("xyz").split()
    assert abs(float(footprint_xyz[2]) - 0.077) < 1e-9, footprint_xyz
    base_joint = gazebo_joints["base_link_to_sentry_base"]
    assert base_joint.get("type") == "fixed"
    assert base_joint.find("parent").get("link") == "base_link"
    assert base_joint.find("child").get("link") == "sentry_base_link"
    sensors_joint = gazebo_joints["base_to_sensors_joint"]
    assert sensors_joint.find("parent").get("link") == "sentry_gimbal_link"
    alias_joint = gazebo_joints["gimbal_yaw_alias_joint"]
    assert alias_joint.get("type") == "fixed"
    assert alias_joint.find("parent").get("link") == "sentry_gimbal_link"
    assert alias_joint.find("child").get("link") == "gimbal_yaw"
    lidar_joint = gazebo_joints["front_mid360_joint"]
    assert lidar_joint.find("parent").get("link") == "sentry_sensors_link"
    assert lidar_joint.find("child").get("link") == "front_mid360"
    yaw_joint = gazebo_joints["base_to_gimbal_joint"]
    assert yaw_joint.find("child").get("link") == "sentry_gimbal_link"
    assert yaw_joint.get("type") != "fixed"

    # Walk the actual URDF parent chain: the lidar must be carried by the
    # rotating big-yaw link, not directly by the chassis.
    parent_by_child = {
        joint.find("child").get("link"): joint.find("parent").get("link")
        for joint in gazebo_root.findall("joint")
    }
    chain = []
    frame = "front_mid360"
    while frame in parent_by_child:
        frame = parent_by_child[frame]
        chain.append(frame)
    assert "sentry_sensors_link" in chain, chain
    assert "sentry_gimbal_link" in chain, chain
    assert "base_link" in chain, chain
    assert chain.index("sentry_gimbal_link") < chain.index("base_link"), chain
    for index in range(1, 5):
        name = f"sentry_motor_M3508_{index}_frame_joint"
        joint = gazebo_joints[name]
        assert joint.get("type") == "continuous", name
        dynamics = joint.find("dynamics")
        damping = dynamics.get("damping") if dynamics is not None else None
        assert damping is not None and float(damping) > 0, (name, damping)
        collision = gazebo_root.find(
            f"link[@name='sentry_motor_M3508_{index}_frame']/"
            f"collision[@name='wheel_{index}_collision']"
        )
        assert collision is not None, name
        cylinder = collision.find("geometry/cylinder")
        assert cylinder is not None, name
        assert abs(float(cylinder.get("radius")) - 0.077) < 1e-9, (name, cylinder.attrib)
        assert abs(float(cylinder.get("length")) - 0.040) < 1e-9, (name, cylinder.attrib)

    sdf_stats = validate_gazebo_sdf(GAZEBO_SDF)
    print(GAZEBO_SDF.name, sdf_stats)
    print(
        "PASS: local meshes present; RViz mimic/fixed joints OK; "
        "Gazebo URDF/SDF, sensors, odometry, collisions and plugins OK"
    )


if __name__ == "__main__":
    main()
