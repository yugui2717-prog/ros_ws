"""Put each M3508 motor and its wheel on one controlled URDF link.

The source assembly is static.  This one-off migration operates on
sentry_movable.urdf after split_swurdf_wheels.py and
couple_swurdf_wheels_to_motors.py have run.
"""

from pathlib import Path
import json
import re
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

PKG = Path(__file__).resolve().parents[1]
URDF = PKG / 'urdf' / 'sentry_movable.urdf'
REPORT = PKG / 'reference' / 'wheel_split.json'
MOTOR_RE = re.compile(r'sentry_motor_(M3508_\d)_frame_joint')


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
    xyz = transform[:3, 3]
    rpy = Rotation.from_matrix(transform[:3, :3]).as_euler('xyz')
    origin.set('xyz', ' '.join(f'{float(v):.15g}' for v in xyz))
    origin.set('rpy', ' '.join(f'{float(v):.15g}' for v in rpy))


def mesh_filename(visual):
    mesh = visual.find('geometry/mesh')
    return mesh.get('filename') if mesh is not None else ''


root = ET.parse(URDF).getroot()
links = {link.get('name'): link for link in root.findall('link')}
joints = {joint.get('name'): joint for joint in root.findall('joint')}

motor_joints = {}
for name, joint in joints.items():
    match = MOTOR_RE.fullmatch(name)
    if match:
        assert joint.find('parent').get('link') == 'sentry_base_link'
        motor_joints[match.group(1)] = joint
assert set(motor_joints) == {f'M3508_{i}' for i in range(1, 5)}

base = links['sentry_base_link']
base_visuals = base.findall('visual')
base_collisions = base.findall('collision')
assert len(base_visuals) == len(base_collisions)

# The 84 exported M3508 motor parts are still in base.  Every part of one
# motor has the same assembly-root xyz, so nearest-frame assignment is exact.
motor_positions = {
    motor: origin_matrix(joint)[:3, 3]
    for motor, joint in motor_joints.items()
}
selected = {motor: [] for motor in motor_joints}
for index, visual in enumerate(base_visuals):
    filename = mesh_filename(visual)
    if 'ROBOMASTER_M3508_X2_76F' not in filename:
        continue
    position = origin_matrix(visual)[:3, 3]
    motor = min(motor_positions, key=lambda key: np.linalg.norm(position - motor_positions[key]))
    distance = np.linalg.norm(position - motor_positions[motor])
    assert distance < 0.04, (index, motor, distance)
    selected[motor].append(index)

for motor, indices in selected.items():
    assert len(indices) == 21, (motor, len(indices))

# Merge each wheel link into its motor frame first.
for motor in sorted(motor_joints):
    motor_link_name = f'sentry_motor_{motor}_frame'
    wheel_link_name = f'sentry_wheel_{motor}_link'
    fixed_name = f'motor_{motor}_to_wheel_fixed'
    fixed = joints.get(fixed_name)
    if fixed is None:
        raise RuntimeError(f'missing {fixed_name}; URDF already consolidated?')
    assert fixed.get('type') == 'fixed'
    assert fixed.find('parent').get('link') == motor_link_name
    assert fixed.find('child').get('link') == wheel_link_name

    motor_link = links[motor_link_name]
    wheel_link = links[wheel_link_name]
    fixed_transform = origin_matrix(fixed)

    for tag in ('visual', 'collision'):
        for element in wheel_link.findall(tag):
            relative = fixed_transform @ origin_matrix(element)
            set_origin(element, relative)
            wheel_link.remove(element)
            motor_link.append(element)

    root.remove(wheel_link)
    root.remove(fixed)
    joints.pop(fixed_name)
    links.pop(wheel_link_name)

# Move the physical motor parts from base into the same rotating link.
for motor, indices in selected.items():
    motor_link = links[f'sentry_motor_{motor}_frame']
    motor_joint = motor_joints[motor]
    motor_inverse = np.linalg.inv(origin_matrix(motor_joint))

    for index in indices:
        for tag, elements in (('visual', base_visuals), ('collision', base_collisions)):
            element = elements[index]
            relative = motor_inverse @ origin_matrix(element)
            set_origin(element, relative)
            base.remove(element)
            motor_link.append(element)

    print(motor, 'motor parts', len(indices),
          'total visuals', len(motor_link.findall('visual')),
          'total collisions', len(motor_link.findall('collision')))

assert len(base.findall('visual')) == 383, len(base.findall('visual'))
assert len(base.findall('collision')) == 383
assert len(root.findall('link')) == 15
assert len(root.findall('joint')) == 14

ET.indent(root, space='  ')
ET.ElementTree(root).write(URDF, encoding='utf-8', xml_declaration=True)

report = json.loads(REPORT.read_text(encoding='utf-8'))
for item in report:
    motor = item['motor']
    item['consolidated_into'] = f'sentry_motor_{motor}_frame'
    item['separate_wheel_link_removed'] = True
    item['motor_visual_count'] = 21
    item['total_visual_count_per_motor_group'] = 252
    item['total_collision_count_per_motor_group'] = 252
REPORT.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
print('wrote', URDF)
print('wrote', REPORT)
