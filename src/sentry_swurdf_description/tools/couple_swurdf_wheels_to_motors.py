import json
import math
from pathlib import Path

import numpy as np
import xml.etree.ElementTree as ET

PKG = Path(__file__).resolve().parents[1]
URDF = PKG / 'urdf' / 'sentry_movable.urdf'
REPORT = PKG / 'reference' / 'wheel_split.json'


def rpy_matrix(rpy):
    if isinstance(rpy, np.ndarray):
        r, p, y = map(float, rpy)
    else:
        r, p, y = map(float, (rpy or '0 0 0').split())
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def matrix_rpy(R):
    pitch = math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0]))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    values = np.array([roll, pitch, yaw])
    assert np.max(np.abs(rpy_matrix(values) - R)) < 1e-9
    return values


def xyz(joint_or_origin):
    origin = joint_or_origin.find('origin')
    if origin is None:
        return np.zeros(3)
    return np.array(list(map(float, origin.get('xyz', '0 0 0').split())))


def rpy(joint):
    origin = joint.find('origin')
    return (origin.get('rpy', '0 0 0') if origin is not None else '0 0 0')


def fmt(values):
    return ' '.join(f'{float(v):.12f}'.rstrip('0').rstrip('.') for v in values)


root = ET.parse(URDF).getroot()
report = json.loads(REPORT.read_text(encoding='utf-8'))
joints = {joint.get('name'): joint for joint in root.findall('joint')}

for item in report:
    motor = item['motor']
    motor_joint_name = f'sentry_motor_{motor}_frame_joint'
    wheel_joint_name = f'base_to_wheel_{motor}_joint'
    fixed_joint_name = f'motor_{motor}_to_wheel_fixed'

    motor_joint = joints[motor_joint_name]
    wheel_joint = joints[wheel_joint_name]
    assert motor_joint.find('child').get('link') == f'sentry_motor_{motor}_frame'
    assert wheel_joint.find('child').get('link') == f'sentry_wheel_{motor}_link'
    assert wheel_joint.get('type') == 'revolute'

    p_motor = xyz(motor_joint)
    R_motor = rpy_matrix(rpy(motor_joint))
    p_wheel = xyz(wheel_joint)
    R_wheel = rpy_matrix(rpy(wheel_joint))

    p_relative = R_motor.T @ (p_wheel - p_motor)
    R_relative = R_motor.T @ R_wheel
    rpy_relative = matrix_rpy(R_relative)

    # The wheel center should lie on the motor output axis. Any tiny
    # perpendicular residual would appear as wobble when the motor rotates.
    perpendicular = float(np.linalg.norm(p_relative[:2]))
    axial = float(p_relative[2])

    motor_joint.set('type', 'revolute')
    axis = motor_joint.find('axis')
    if axis is None:
        axis = ET.SubElement(motor_joint, 'axis')
    axis.set('xyz', '0 0 1')
    limit = motor_joint.find('limit')
    if limit is None:
        limit = ET.SubElement(motor_joint, 'limit')
    limit.attrib.update({
        'lower': '-3.14159265359',
        'upper': '3.14159265359',
        'effort': '10',
        'velocity': '1.0',
    })

    fixed = ET.Element('joint', {'name': fixed_joint_name, 'type': 'fixed'})
    ET.SubElement(fixed, 'parent', {'link': f'sentry_motor_{motor}_frame'})
    ET.SubElement(fixed, 'child', {'link': f'sentry_wheel_{motor}_link'})
    ET.SubElement(fixed, 'origin', {
        'xyz': fmt(p_relative),
        'rpy': fmt(rpy_relative),
    })

    root.remove(wheel_joint)
    root.append(fixed)
    joints.pop(wheel_joint_name)
    joints[fixed_joint_name] = fixed

    item['actuated_by_joint'] = motor_joint_name
    item['coupling_joint'] = fixed_joint_name
    item['fixed_origin_xyz_in_motor_frame_m'] = [round(float(v), 12) for v in p_relative]
    item['fixed_origin_rpy_in_motor_frame_rad'] = [round(float(v), 12) for v in rpy_relative]
    item['wheel_center_perpendicular_residual_m'] = perpendicular
    item['wheel_center_axial_offset_in_motor_frame_m'] = axial

    print(motor, 'relative xyz', np.round(p_relative, 9),
          'perp residual', f'{perpendicular:.3e}', 'axial', f'{axial:.6f}')

ET.indent(root, space='  ')
ET.ElementTree(root).write(URDF, encoding='utf-8', xml_declaration=True)
REPORT.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
print('wrote', URDF)
