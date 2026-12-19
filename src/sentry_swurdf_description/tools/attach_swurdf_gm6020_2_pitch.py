"""Split the GM6020_2-driven pitch cradle out of sentry_gimbal_link.

The original swURDF export put the complete yaw/pitch upper assembly in one
link.  The CAD comments in sentry.urdf identify each visual's component path.
This script keeps YAW0 and the GM6020_2 motor stationary relative to yaw, moves
PITCH_ASM plus the directly-exported parts fastened to it onto a new pitch
link, and reparents the two M350800 wheel joints to that pitch link.

The pitch axis is the bearing axis measured from the CAD geometry:
base point (0.132544191919, 0.179091953591, 0.5), with its axis line parallel
to base X.  In the gimbal frame the joint origin is
xyz=(0.004746271919, 0.149495038839, -0.005411445399), axis +Z (base -X).

All visual/collision origins are recomputed so q=0 is unchanged.
"""

from collections import defaultdict
from pathlib import Path
import base64
import json
import os
import re
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

PKG = Path(__file__).resolve().parents[1]
STATIC_URDF = PKG / 'urdf' / 'sentry.urdf'
URDF = PKG / 'urdf' / 'sentry_movable.urdf'
REPORT = PKG / 'reference' / 'gm6020_2_pitch.json'

PITCH_LINK = 'sentry_pitch_link'
PITCH_JOINT = 'sentry_gimbal_to_pitch_joint'
PITCH_SOURCE = 'sentry_motor_GM6020_2_frame_joint'
GIMBAL_LINK = 'sentry_gimbal_link'
GIMBAL_JOINT = 'base_to_gimbal_joint'
ROOT_MARKER = '008_ASM_512_ASM.STEP-1/'
PIVOT_XYZ = np.array([
    0.004746271918730019,
    0.14949503883876999,
    -0.005411445398569999,
])

# Original visual indices that are direct children of 008_ASM (not inside
# PITCH_ASM) but are structurally attached to the moving cradle.  This includes
# the two outer pitch side plates, upper-wheel brackets, pivot spacers and the
# front linkage/fasteners that would otherwise be left behind.
DIRECT_PITCH = {
    5, 7, 10, 12, 13, 15, 16, 20, 21, 22, 23, 25, 26, 39,
    233, 234, 235, 236, 237, 243, 244, 246, 247,
    251, 254, 255, 256, 257, 258, 259, 260, 261,
    263, 264, 265, 266,
}

LIMIT = {
    'lower': '-3.14159265359',
    'upper': '3.14159265359',
    'effort': '10',
    'velocity': '1.0',
}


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


def visual_key(visual):
    origin = visual.find('origin')
    xyz = np.zeros(3)
    rpy = np.zeros(3)
    if origin is not None:
        if origin.get('xyz'):
            xyz = np.fromstring(origin.get('xyz'), sep=' ')
        if origin.get('rpy'):
            rpy = np.fromstring(origin.get('rpy'), sep=' ')
    mesh = os.path.basename(visual.find('geometry/mesh').get('filename'))
    return mesh, tuple(np.round(xyz, 9)), tuple(np.round(rpy, 9))


def read_source_rows():
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    root = ET.parse(STATIC_URDF, parser=parser).getroot()
    link = root.find(f"link[@name='{GIMBAL_LINK}']")
    rows = []
    path = None
    for child in link:
        if child.tag is ET.Comment:
            match = re.search(r'swurdf-component-v1 id=([^ ]+)', child.text or '')
            if match:
                path = base64.b64decode(match.group(1) + '===').decode()
        elif child.tag == 'visual':
            rows.append({'index': len(rows), 'path': path, 'key': visual_key(child)})
    return rows


def make_revolute(joint):
    joint.set('type', 'revolute')
    axis = joint.find('axis')
    if axis is None:
        axis = ET.SubElement(joint, 'axis')
    axis.set('xyz', '0 0 1')
    limit = joint.find('limit')
    if limit is None:
        limit = ET.SubElement(joint, 'limit')
    limit.attrib.update(LIMIT)


root = ET.parse(URDF).getroot()
links = {link.get('name'): link for link in root.findall('link')}
joints = {joint.get('name'): joint for joint in root.findall('joint')}

if PITCH_LINK in links or PITCH_JOINT in joints:
    raise SystemExit('pitch link/joint already exists; refusing to run twice')

source_rows = read_source_rows()
by_key = defaultdict(list)
for row in source_rows:
    by_key[row['key']].append(row)

gimbal = links[GIMBAL_LINK]
gimbal_visuals = gimbal.findall('visual')
gimbal_collisions = gimbal.findall('collision')
assert len(gimbal_visuals) == len(gimbal_collisions)

selected = []
for visual, collision in zip(gimbal_visuals, gimbal_collisions):
    candidates = by_key.get(visual_key(visual), [])
    assert len(candidates) == 1, ('ambiguous/missing source visual', len(candidates))
    row = candidates[0]
    path = row['path']
    rel = path.split(ROOT_MARKER, 1)[1] if ROOT_MARKER in path else ''
    in_pitch_subtree = rel.startswith('PITCH_ASM_295_ASM.STEP-1/')
    if in_pitch_subtree or row['index'] in DIRECT_PITCH:
        selected.append((row, visual, collision))

assert selected, 'no pitch visuals selected'
selected_indices = {row['index'] for row, _, _ in selected}
print('selected visuals:', len(selected))
print('PITCH_ASM subtree:', sum(
    'PITCH_ASM_295_ASM.STEP-1/' in row['path'] for row, _, _ in selected))
print('direct children:', sum(row['index'] in DIRECT_PITCH for row, _, _ in selected))

pitch_link = ET.Element('link', {'name': PITCH_LINK})
gimbal_index = list(root).index(gimbal)
root.insert(gimbal_index + 1, pitch_link)

T_gimbal_pitch = np.eye(4)
T_gimbal_pitch[:3, 3] = PIVOT_XYZ

moved_records = []
for row, visual, collision in selected:
    for element in (visual, collision):
        T_gimbal_element = origin_matrix(element)
        T_pitch_element = np.linalg.inv(T_gimbal_pitch) @ T_gimbal_element
        set_origin(element, T_pitch_element)
        gimbal.remove(element)
        pitch_link.append(element)
    moved_records.append({
        'source_visual_index': row['index'],
        'cad_path': row['path'],
    })

# The two upper wheel links are carried by the pitch cradle, but their own
# revolute joints still spin only the wheel around the M350800 shaft.
for number in (1, 2):
    joint_name = f'sentry_motor_M350800_{number}_frame_joint'
    joint = joints[joint_name]
    assert joint.find('parent').get('link') == GIMBAL_LINK
    T_gimbal_motor = origin_matrix(joint)
    T_pitch_motor = np.linalg.inv(T_gimbal_pitch) @ T_gimbal_motor
    set_origin(joint, T_pitch_motor)
    joint.find('parent').set('link', PITCH_LINK)

# GM6020_2 remains on the yaw side.  Its slider is the visible input; the
# geometric pitch joint is a hidden mimic at the actual bearing axis.
gm6020_2 = joints[PITCH_SOURCE]
make_revolute(gm6020_2)

pitch_joint = ET.Element('joint', {'name': PITCH_JOINT, 'type': 'revolute'})
ET.SubElement(pitch_joint, 'parent', {'link': GIMBAL_LINK})
ET.SubElement(pitch_joint, 'child', {'link': PITCH_LINK})
origin = ET.SubElement(pitch_joint, 'origin')
origin.set('xyz', ' '.join(f'{v:.15g}' for v in PIVOT_XYZ))
origin.set('rpy', '0 0 0')
ET.SubElement(pitch_joint, 'axis', {'xyz': '0 0 1'})
ET.SubElement(pitch_joint, 'limit', LIMIT)
mimic = ET.SubElement(pitch_joint, 'mimic')
mimic.set('joint', PITCH_SOURCE)
# GM6020_2's local +Z points along -gimbal Z, while the pitch joint uses
# +gimbal Z (base +X).  -1 makes both positive commands physically same-handed.
mimic.set('multiplier', '-1')
mimic.set('offset', '0')
base_gimbal_joint = joints[GIMBAL_JOINT]
root.insert(list(root).index(base_gimbal_joint) + 1, pitch_joint)

ET.indent(root, space='  ')
ET.ElementTree(root).write(URDF, encoding='utf-8', xml_declaration=True)

report = {
    'pitch_link': PITCH_LINK,
    'pitch_joint': PITCH_JOINT,
    'input_joint': PITCH_SOURCE,
    'mimic_multiplier': '-1',
    'pivot_xyz_in_gimbal_m': PIVOT_XYZ.tolist(),
    'pivot_rpy_in_gimbal_rad': [0.0, 0.0, 0.0],
    'axis_in_gimbal': [0.0, 0.0, 1.0],
    'pivot_xyz_in_base_m': [0.132544191919192, 0.179091953591269, 0.5],
    'visual_count': len(selected),
    'collision_count': len(selected),
    'direct_pitch_source_indices': sorted(DIRECT_PITCH),
    'moved': moved_records,
    'upper_wheel_joints_reparented': [
        f'sentry_motor_M350800_{n}_frame_joint' for n in (1, 2)
    ],
}
REPORT.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
print('wrote', URDF)
print('wrote', REPORT)
