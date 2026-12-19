#!/usr/bin/env python3
"""Split the GM6020_2 crank and connecting rod out of the pitch cradle.

Run after attach_swurdf_gm6020_2_pitch.py.  The resulting URDF is a tree:

  gimbal -> crank -> coupler
  gimbal -> pitch cradle

The closed four-bar loop is completed mathematically by
scripts/pitch_linkage_publisher.py, which solves the coupler and pitch angles
from the GM6020_2 input.  At q=0 every visual/collision keeps its original
world transform.
"""

from pathlib import Path
import base64
import json
import re
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

PKG = Path(__file__).resolve().parents[1]
STATIC_URDF = PKG / 'urdf' / 'sentry.urdf'
URDF = PKG / 'urdf' / 'sentry_movable.urdf'
PITCH_REPORT = PKG / 'reference' / 'gm6020_2_pitch.json'
WHEEL_REPORT = PKG / 'reference' / 'm350800_upper_wheels.json'
REPORT = PKG / 'reference' / 'gm6020_2_linkage.json'

GIMBAL = 'sentry_gimbal_link'
PITCH = 'sentry_pitch_link'
CRANK = 'sentry_pitch_crank_link'
COUPLER = 'sentry_pitch_coupler_link'
PITCH_JOINT = 'sentry_gimbal_to_pitch_joint'
CRANK_JOINT = 'sentry_gimbal_to_crank_joint'
COUPLER_JOINT = 'sentry_crank_to_coupler_joint'
INPUT_JOINT = 'sentry_motor_GM6020_2_frame_joint'

# 230: GM6020 rotor/output shaft; 231: 011_22 crank.  The other entries are
# the coaxial pin/bearing/fastener stack at crank pin A.  They follow the
# crank; the cylindrical parts are visually insensitive to which side of the
# revolute pair owns them.
CRANK_SOURCE_INDICES = {
    230, 231, 232, 238, 239, 242, 245, 249, 250, 252, 253, 262,
}
# 251 is 011_16, the 80 mm connecting rod from crank pin A to rocker pin B.
COUPLER_SOURCE_INDICES = {251}

PITCH_MIMIC = 0.9030870058213124
COUPLER_MIMIC = 0.8578217192356518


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
    return Path(visual.find('geometry/mesh').get('filename')).name


def read_original_rows():
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    root = ET.parse(STATIC_URDF, parser=parser).getroot()
    link = root.find(f"link[@name='{GIMBAL}']")
    visuals = link.findall('visual')
    collisions = link.findall('collision')
    assert len(visuals) == len(collisions)

    paths = []
    path = None
    visual_index = 0
    for child in link:
        if child.tag is ET.Comment:
            match = re.search(r'swurdf-component-v1 id=([^ ]+)', child.text or '')
            if match:
                path = base64.b64decode(match.group(1) + '===').decode()
        elif child.tag == 'visual':
            paths.append(path)
            visual_index += 1
    assert len(paths) == len(visuals)

    rows = []
    for index, (visual, collision, path) in enumerate(zip(visuals, collisions, paths)):
        rows.append({
            'index': index,
            'path': path,
            'mesh': mesh_name(visual),
            'visual_T': origin_matrix(visual),
            'collision_T': origin_matrix(collision),
        })
    return rows


def close_transform(actual, expected, label):
    error = np.max(np.abs(actual - expected))
    if error > 2e-8:
        raise AssertionError(f'{label}: q=0 mapping error {error}')


root = ET.parse(URDF).getroot()
links = {link.get('name'): link for link in root.findall('link')}
joints = {joint.get('name'): joint for joint in root.findall('joint')}
if CRANK in links or COUPLER in links or CRANK_JOINT in joints or COUPLER_JOINT in joints:
    raise SystemExit('linkage links/joints already exist; refusing to run twice')
for name in (PITCH, PITCH_JOINT, INPUT_JOINT):
    if name not in links and name not in joints:
        raise SystemExit(f'missing prerequisite: {name}')

rows = read_original_rows()
pitch_report = json.loads(PITCH_REPORT.read_text(encoding='utf-8'))
moved_records = pitch_report['moved']
moved_indices = [record['source_visual_index'] for record in moved_records]
moved_set = set(moved_indices)
assert len(moved_indices) == len(moved_set) == pitch_report['visual_count']
# Four upper-wheel visuals were already moved into the two M350800 links.
wheel_records = json.loads(WHEEL_REPORT.read_text(encoding='utf-8'))
previously_reparented = {
    part['source_gimbal_visual_index']
    for record in wheel_records
    for part in record['parts']
}
assert previously_reparented.isdisjoint(moved_set)
remaining_indices = [
    i for i in range(len(rows))
    if i not in moved_set and i not in previously_reparented
]

gimbal = links[GIMBAL]
pitch = links[PITCH]
g_visuals = gimbal.findall('visual')
g_collisions = gimbal.findall('collision')
p_visuals = pitch.findall('visual')
p_collisions = pitch.findall('collision')
assert len(g_visuals) == len(g_collisions) == len(remaining_indices)
assert len(p_visuals) == len(p_collisions) == len(moved_indices)

# source index -> current parent and elements
current = {}
for index, visual, collision in zip(remaining_indices, g_visuals, g_collisions):
    current[index] = (GIMBAL, visual, collision)
for index, visual, collision in zip(moved_indices, p_visuals, p_collisions):
    current[index] = (PITCH, visual, collision)

T_gimbal_pitch = origin_matrix(joints[PITCH_JOINT])
for index, (parent_name, visual, collision) in current.items():
    row = rows[index]
    assert mesh_name(visual) == row['mesh'], (index, mesh_name(visual), row['mesh'])
    T_parent_gimbal = T_gimbal_pitch if parent_name == PITCH else np.eye(4)
    close_transform(T_parent_gimbal @ origin_matrix(visual), row['visual_T'], f'visual {index}')
    close_transform(T_parent_gimbal @ origin_matrix(collision), row['collision_T'], f'collision {index}')

# Joint C is at the GM6020_2 output centre, with identity rpy in gimbal.
# Joint A is placed at the connecting rod's CAD origin (pin A).
gm2_T = origin_matrix(joints[INPUT_JOINT])
A_T = rows[251]['visual_T']
O_m = gm2_T[:3, 3]
A = A_T[:3, 3]
assert np.linalg.norm(O_m[:2] - np.array([-0.0666983102875, 0.07247629289352])) < 1e-9
assert np.linalg.norm(A[:2] - np.array([-0.02732441435973, 0.06542673124269])) < 1e-9
T_gimbal_crank = np.eye(4)
T_gimbal_crank[:3, 3] = O_m
T_gimbal_coupler = np.eye(4)
T_gimbal_coupler[:3, 3] = A
T_crank_coupler = np.linalg.inv(T_gimbal_crank) @ T_gimbal_coupler

crank = ET.Element('link', {'name': CRANK})
coupler = ET.Element('link', {'name': COUPLER})

move_records = []
for index in sorted(CRANK_SOURCE_INDICES | COUPLER_SOURCE_INDICES):
    target_name = CRANK if index in CRANK_SOURCE_INDICES else COUPLER
    target_link = crank if target_name == CRANK else coupler
    T_gimbal_target = T_gimbal_crank if target_name == CRANK else T_gimbal_coupler
    old_parent, visual, collision = current[index]
    assert old_parent == (GIMBAL if target_name == CRANK else PITCH)

    for element, kind in ((visual, 'visual'), (collision, 'collision')):
        T_parent_element = origin_matrix(element)
        T_gimbal_element = (
            T_gimbal_pitch @ T_parent_element if old_parent == PITCH else T_parent_element
        )
        expected = rows[index][f'{kind}_T']
        close_transform(T_gimbal_element, expected, f'pre-move {kind} {index}')
        set_origin(element, np.linalg.inv(T_gimbal_target) @ T_gimbal_element)
        links[old_parent].remove(element)
        target_link.append(element)

    move_records.append({
        'source_visual_index': index,
        'target_link': target_name,
        'cad_path': rows[index]['path'],
    })

# Insert links next to the existing pitch link.
pitch_index = list(root).index(pitch)
root.insert(pitch_index + 1, crank)
root.insert(pitch_index + 2, coupler)


def add_revolute_joint(name, parent, child, T_parent_joint, mimic_joint, multiplier):
    joint = ET.Element('joint', {'name': name, 'type': 'revolute'})
    ET.SubElement(joint, 'parent', {'link': parent})
    ET.SubElement(joint, 'child', {'link': child})
    origin = ET.SubElement(joint, 'origin')
    xyz = T_parent_joint[:3, 3]
    origin.set('xyz', ' '.join(f'{float(v):.15g}' for v in xyz))
    rpy = Rotation.from_matrix(T_parent_joint[:3, :3]).as_euler('xyz')
    origin.set('rpy', ' '.join(f'{float(v):.15g}' for v in rpy))
    ET.SubElement(joint, 'axis', {'xyz': '0 0 1'})
    ET.SubElement(joint, 'limit', {
        'lower': '-3.14159265359', 'upper': '3.14159265359',
        'effort': '10', 'velocity': '1.0',
    })
    ET.SubElement(joint, 'mimic', {
        'joint': mimic_joint,
        'multiplier': f'{multiplier:.15g}',
        'offset': '0',
    })
    root.insert(list(root).index(joints[PITCH_JOINT]) + 1, joint)
    joints[name] = joint


add_revolute_joint(
    CRANK_JOINT, GIMBAL, CRANK, T_gimbal_crank, INPUT_JOINT, -1.0,
)
add_revolute_joint(
    COUPLER_JOINT, CRANK, COUPLER, T_crank_coupler, INPUT_JOINT, COUPLER_MIMIC,
)

# Keep the URDF's fallback mimic approximately correct.  The ROS node replaces
# this linear approximation with the exact four-bar solution at runtime.
pitch_mimic = joints[PITCH_JOINT].find('mimic')
assert pitch_mimic is not None
pitch_mimic.set('multiplier', f'{PITCH_MIMIC:.15g}')

ET.indent(root, space='  ')
ET.ElementTree(root).write(URDF, encoding='utf-8', xml_declaration=True)

report = {
    'input_joint': INPUT_JOINT,
    'pitch_joint': PITCH_JOINT,
    'crank_link': CRANK,
    'crank_joint': CRANK_JOINT,
    'coupler_link': COUPLER,
    'coupler_joint': COUPLER_JOINT,
    'coordinates': 'x-y plane of sentry_gimbal_link; all axes +Z',
    'O_motor_in_gimbal_m': O_m.tolist(),
    'A_initial_in_gimbal_m': A.tolist(),
    'O_pitch_in_gimbal_m': T_gimbal_pitch[:3, 3].tolist(),
    'B_initial_in_gimbal_m': [
        -0.03728482920874998, 0.1448042432529, A[2],
    ],
    'crank_length_m': 0.04,
    'coupler_length_m': 0.07999999548059746,
    'rocker_length_m': 0.042292044467214726,
    'fixed_centre_distance_m': 0.10505339382238787,
    'theta_relation': 'theta_crank_about_gimbal_+Z = -q_GM6020_2',
    'approximate_mimic': {
        PITCH_JOINT: PITCH_MIMIC,
        CRANK_JOINT: -1.0,
        COUPLER_JOINT: COUPLER_MIMIC,
    },
    'moved_to_crank': sorted(CRANK_SOURCE_INDICES),
    'moved_to_coupler': sorted(COUPLER_SOURCE_INDICES),
    'moved': move_records,
}
REPORT.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
print('wrote', URDF)
print('wrote', REPORT)
print('crank visuals/collisions:', len(CRANK_SOURCE_INDICES))
print('coupler visuals/collisions:', len(COUPLER_SOURCE_INDICES))
