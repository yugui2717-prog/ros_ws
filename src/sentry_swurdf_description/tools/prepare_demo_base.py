#!/usr/bin/env python3
"""Create the initial movable URDF from the untouched static export.

This is the first rebuilding step.  It only renames the three base attachment
joints and establishes joint axes/limits.  It does not move any visual or
collision geometry.  The wheel, pitch, feed-rotor and belt scripts then apply
the component-specific changes.
"""
from pathlib import Path
import json
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

PKG = Path(__file__).resolve().parents[1]
STATIC = PKG / 'urdf' / 'sentry.urdf'
TARGET = PKG / 'urdf' / 'sentry_movable.urdf'
REPORT = PKG / 'reference' / 'base_joint_setup.json'

LIMIT = {
    'lower': '-3.14159265359',
    'upper': '3.14159265359',
    'effort': '10',
    'velocity': '1.0',
}
RENAMES = {
    'base_to_feed_fixed': 'base_to_feed_joint',
    'base_to_gimbal_fixed': 'base_to_gimbal_joint',
    'base_to_sensors_fixed': 'base_to_sensors_joint',
}


def set_revolute(joint, axis='0 0 1'):
    joint.set('type', 'revolute')
    axis_element = joint.find('axis')
    if axis_element is None:
        axis_element = ET.SubElement(joint, 'axis')
    axis_element.set('xyz', axis)
    limit = joint.find('limit')
    if limit is None:
        limit = ET.SubElement(joint, 'limit')
    limit.attrib.update(LIMIT)


def set_mimic(joint, parent, multiplier='1'):
    mimic = joint.find('mimic')
    if mimic is None:
        mimic = ET.SubElement(joint, 'mimic')
    mimic.attrib.update({
        'joint': parent,
        'multiplier': multiplier,
        'offset': '0',
    })


root = ET.parse(STATIC).getroot()
renamed = []
for joint in root.findall('joint'):
    old_name = joint.get('name')
    if old_name in RENAMES:
        new_name = RENAMES[old_name]
        joint.set('name', new_name)
        renamed.append({'from': old_name, 'to': new_name})

    name = joint.get('name')
    child = joint.find('child').get('link')
    if child == 'sentry_sensors_link':
        # The MID360/mount assembly is fixed to the big-yaw side.  Its parent
        # and origin are resolved after the loop so the CAD-zero pose stays
        # exactly where the original static export placed it.
        joint.set('type', 'fixed')
        for tag in ('axis', 'limit', 'mimic'):
            element = joint.find(tag)
            if element is not None:
                joint.remove(element)
    elif child == 'sentry_feed_link':
        set_revolute(joint, '0 1 0')
        set_mimic(joint, 'sentry_motor_M4310_1_frame_joint')
    elif child == 'sentry_gimbal_link':
        set_revolute(joint, '0 1 0')
        set_mimic(joint, 'sentry_motor_GM6020_1_frame_joint')
    elif name.startswith('sentry_motor_') and name.endswith('_frame_joint'):
        set_revolute(joint, '0 0 1')

# Reparent the MID360 assembly from sentry_base_link to sentry_gimbal_link.
# If B/G/S denote base/gimbal/sensor poses at CAD zero, preserve
# T_BS = T_BG * T_GS by setting T_GS = inverse(T_BG) * T_BS.
gimbal_joint = root.find("joint[@name='base_to_gimbal_joint']")
sensors_joint = root.find("joint[@name='base_to_sensors_joint']")
if gimbal_joint is None or sensors_joint is None:
    raise RuntimeError('Expected base_to_gimbal_joint and base_to_sensors_joint')


def joint_matrix(joint):
    origin = joint.find('origin')
    xyz = [0.0, 0.0, 0.0]
    rpy = [0.0, 0.0, 0.0]
    if origin is not None:
        if origin.get('xyz'):
            xyz = [float(v) for v in origin.get('xyz').split()]
        if origin.get('rpy'):
            rpy = [float(v) for v in origin.get('rpy').split()]
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
    transform[:3, 3] = xyz
    return transform


sensor_in_gimbal = np.linalg.inv(joint_matrix(gimbal_joint)) @ joint_matrix(sensors_joint)
sensor_origin = sensors_joint.find('origin')
if sensor_origin is None:
    sensor_origin = ET.Element('origin')
    sensors_joint.insert(0, sensor_origin)
sensor_origin.set('xyz', ' '.join(f'{v:.17g}' for v in sensor_in_gimbal[:3, 3]))
sensor_origin.set(
    'rpy',
    ' '.join(
        f'{v:.17g}'
        for v in Rotation.from_matrix(sensor_in_gimbal[:3, :3]).as_euler('xyz')
    ),
)
sensors_joint.find('parent').set('link', 'sentry_gimbal_link')

ET.indent(root, space='  ')
ET.ElementTree(root).write(TARGET, encoding='utf-8', xml_declaration=True)
REPORT.write_text(json.dumps({
    'source': 'urdf/sentry.urdf',
    'target': 'urdf/sentry_movable.urdf',
    'renamed_joints': renamed,
    'sensors': 'fixed to sentry_gimbal_link (big yaw); CAD-zero base pose preserved',
    'gimbal_input': 'sentry_motor_GM6020_1_frame_joint',
    'feed_input': 'sentry_motor_M4310_1_frame_joint',
    'geometry_moved': False,
}, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
print('prepared', TARGET)
print('renamed', len(renamed), 'base joints; sensors follow big yaw')
