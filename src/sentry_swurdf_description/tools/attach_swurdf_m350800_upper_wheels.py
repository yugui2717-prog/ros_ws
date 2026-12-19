"""Attach the two upper wheel pairs to their M350800 output frames.

Each upper wheel consists of two exported parts: 50A00_4 (outer ring) and
0110_3 (hub).  They are moved out of sentry_gimbal_link without changing their
zero-pose location.  The motor frame joints then rotate only those two parts.
"""

from pathlib import Path
import json
import os
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

PKG = Path(__file__).resolve().parents[1]
URDF = PKG / 'urdf' / 'sentry_movable.urdf'
REPORT = PKG / 'reference' / 'm350800_upper_wheels.json'
PART_MARKERS = ('50a00_4', '0110_3')


def origin_matrix(element):
    origin = element.find('origin')
    xyz = np.zeros(3)
    rpy = np.zeros(3)
    if origin is not None:
        if origin.get('xyz'):
            xyz = np.fromstring(origin.get('xyz'), sep=' ')
        if origin.get('rpy'):
            rpy = np.fromstring(origin.get('rpy'), sep=' ')
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
    transform[:3, 3] = xyz
    return transform


def set_origin(element, transform):
    origin = element.find('origin')
    if origin is None:
        origin = ET.Element('origin')
        element.insert(0, origin)
    origin.set('xyz', ' '.join(f'{float(v):.15g}' for v in transform[:3, 3]))
    rpy = Rotation.from_matrix(transform[:3, :3]).as_euler('xyz')
    origin.set('rpy', ' '.join(f'{float(v):.15g}' for v in rpy))


def mesh_name(visual):
    mesh = visual.find('geometry/mesh')
    return os.path.basename(mesh.get('filename')).lower() if mesh is not None else ''


def make_revolute(joint):
    joint.set('type', 'revolute')
    axis = joint.find('axis')
    if axis is None:
        axis = ET.SubElement(joint, 'axis')
    axis.set('xyz', '0 0 1')
    limit = joint.find('limit')
    if limit is None:
        limit = ET.SubElement(joint, 'limit')
    limit.attrib.update({
        'lower': '-3.14159265359',
        'upper': '3.14159265359',
        'effort': '10',
        'velocity': '1.0',
    })


root = ET.parse(URDF).getroot()
links = {link.get('name'): link for link in root.findall('link')}
joints = {joint.get('name'): joint for joint in root.findall('joint')}
gimbal = links['sentry_gimbal_link']
gimbal_joint = joints['base_to_gimbal_joint']
T_gimbal_base = origin_matrix(gimbal_joint)

report = []
for number in (1, 2):
    motor = f'M350800_{number}'
    motor_joint_name = f'sentry_motor_{motor}_frame_joint'
    motor_link_name = f'sentry_motor_{motor}_frame'
    motor_joint = joints[motor_joint_name]
    motor_link = links[motor_link_name]
    make_revolute(motor_joint)
    T_motor_gimbal = origin_matrix(motor_joint)
    T_motor_base = T_gimbal_base @ T_motor_gimbal
    motor_position = T_motor_base[:3, 3]

    existing = [v for v in motor_link.findall('visual') if any(k in mesh_name(v) for k in PART_MARKERS)]
    if existing:
        assert len(existing) == 2, (motor, len(existing))
        print(motor, 'already consolidated')
        report.append({'motor': motor, 'already_consolidated': True, 'visual_count': len(existing)})
        continue

    visuals = gimbal.findall('visual')
    collisions = gimbal.findall('collision')
    assert len(visuals) == len(collisions)
    selected = []
    for index, visual in enumerate(visuals):
        name = mesh_name(visual)
        if not any(marker in name for marker in PART_MARKERS):
            continue
        world_position = (T_gimbal_base @ origin_matrix(visual))[:3, 3]
        if np.linalg.norm(world_position - motor_position) < 0.01:
            selected.append(index)

    assert len(selected) == 2, (motor, selected)
    entries = []
    for index in selected:
        mesh = mesh_name(visuals[index])
        for elements in (visuals, collisions):
            element = elements[index]
            relative = np.linalg.inv(T_motor_gimbal) @ origin_matrix(element)
            set_origin(element, relative)
            gimbal.remove(element)
            motor_link.append(element)

        entries.append({
            'mesh': mesh,
            'source_gimbal_visual_index': index,
        })

    print(motor, 'moved visual/collision pairs', selected)
    report.append({
        'motor': motor,
        'joint': motor_joint_name,
        'link': motor_link_name,
        'already_consolidated': False,
        'visual_count': len(selected),
        'collision_count': len(selected),
        'parts': entries,
    })

ET.indent(root, space='  ')
ET.ElementTree(root).write(URDF, encoding='utf-8', xml_declaration=True)
REPORT.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
print('wrote', URDF)
print('wrote', REPORT)
