import json
import re
import struct
from pathlib import Path

import numpy as np
import xml.etree.ElementTree as ET

PKG = Path(__file__).resolve().parents[1]
ORIGINAL = PKG / 'urdf' / 'sentry.urdf'
TARGET = PKG / 'urdf' / 'sentry_movable.urdf'
COMPONENTS = Path(__file__).resolve().parent / 'data' / 'sentry_components.json'
REPORT = PKG / 'reference' / 'wheel_split.json'
MESHES = PKG / 'meshes'


def rpy_matrix(rpy):
    r, p, y = map(float, (rpy or '0 0 0').split())
    cr, sr = np.cos(r), np.sin(r)
    cp, sp = np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def origin_xyz(element):
    origin = element.find('origin')
    if origin is None:
        return np.zeros(3)
    return np.array(list(map(float, origin.get('xyz', '0 0 0').split())))


def xyz_key(element):
    return tuple(round(float(v), 7) for v in origin_xyz(element))


def normalized_component_name(name):
    stem = name.split('.STEP')[0]
    return re.sub(r'[^0-9A-Za-z\u4e00-\u9fff]+', '_', stem).strip('_').lower()


def read_stl_vertices(filename):
    path = MESHES / filename
    data = path.read_bytes()
    count = struct.unpack('<I', data[80:84])[0]
    if 84 + 50 * count == len(data):
        dtype = np.dtype([
            ('normal', '<f4', (3,)),
            ('vertices', '<f4', (3, 3)),
            ('attribute', '<u2'),
        ])
        triangles = np.frombuffer(data, dtype=dtype, count=count, offset=84)
        return triangles['vertices'].reshape(-1, 3).astype(np.float64)

    vertices = []
    for line in data.decode('utf-8', 'ignore').splitlines():
        stripped = line.strip()
        if stripped.startswith('vertex'):
            vertices.append([float(v) for v in stripped.split()[1:4]])
    return np.asarray(vertices, dtype=np.float64)


components = json.loads(COMPONENTS.read_text(encoding='utf-8'))
original_root = ET.parse(ORIGINAL).getroot()
original_base = original_root.find("link[@name='sentry_base_link']")
original_visuals = original_base.findall('visual')

by_xyz = {}
for index, visual in enumerate(original_visuals):
    mesh = visual.find('geometry/mesh').get('filename')
    filename = mesh.split('/')[-1].lower()
    by_xyz.setdefault(xyz_key(visual), []).append((index, visual, filename))

motor_joints = {}
for joint in original_root.findall('joint'):
    match = re.search(r'sentry_motor_(M3508_\d)_frame_joint', joint.get('name', ''))
    if match:
        origin = joint.find('origin')
        motor_joints[match.group(1)] = {
            'position': origin_xyz(joint),
            'axis': rpy_matrix(origin.get('rpy')) @ np.array([0.0, 0.0, 1.0]),
        }

wheel_roots = [
    row for row in components
    if row['name'].split('/')[-1].startswith('NANJING_UNIVERSITY_OF_SCIENCE_A_ASM')
]
assert len(wheel_roots) == 4, len(wheel_roots)

mesh_cache = {}
wheel_data = []
used_visual_indices = set()

for root in wheel_roots:
    root_position = np.asarray(root['transform'][9:12], dtype=np.float64)
    motor_name = min(
        motor_joints,
        key=lambda name: np.linalg.norm(motor_joints[name]['position'] - root_position),
    )
    motor = motor_joints[motor_name]
    assert np.linalg.norm(motor['position'] - root_position) < 0.13

    leaves = [
        row for row in components
        if row.get('name', '').startswith(root['name'] + '/')
        and str(row.get('path', '')).lower().endswith('.sldprt')
    ]
    selected = []
    for component in leaves:
        key = tuple(round(float(v), 7) for v in component['transform'][9:12])
        component_norm = normalized_component_name(component['name'].split('/')[-1])
        candidates = by_xyz.get(key, [])
        hits = [item for item in candidates if component_norm in item[2]]
        assert len(hits) == 1, (component['index'], component_norm, len(hits))
        index, visual, filename = hits[0]
        assert index not in used_visual_indices
        used_visual_indices.add(index)
        selected.append((index, visual, filename))

    assert len(selected) == 231, (root['index'], len(selected))

    minimum = np.full(3, np.inf)
    maximum = np.full(3, -np.inf)
    for _, visual, filename_lower in selected:
        filename = visual.find('geometry/mesh').get('filename').split('/')[-1]
        if filename not in mesh_cache:
            mesh_cache[filename] = read_stl_vertices(filename)
        vertices = mesh_cache[filename]
        rotation = rpy_matrix(visual.find('origin').get('rpy'))
        translation = origin_xyz(visual)
        for start in range(0, len(vertices), 20000):
            world = vertices[start:start + 20000] @ rotation.T + translation
            minimum = np.minimum(minimum, world.min(axis=0))
            maximum = np.maximum(maximum, world.max(axis=0))

    center = (minimum + maximum) / 2.0
    axis = motor['axis'] / np.linalg.norm(motor['axis'])
    delta = center - root_position
    axial = float(delta @ axis)
    perpendicular = float(np.linalg.norm(delta - axial * axis))
    assert abs(axial) > 0.005 and perpendicular < 0.002, (
        motor_name, axial, perpendicular
    )

    wheel_data.append({
        'motor': motor_name,
        'component_root_index': root['index'],
        'selected': selected,
        'center': center,
        'axis': axis,
        'axial_offset_from_component_origin_m': axial,
        'perpendicular_offset_m': perpendicular,
        'bbox_min': minimum,
        'bbox_max': maximum,
    })

# Apply the exact same visual indices to the generated demo URDF. Both files
# must have identical base visual ordering.
tree = ET.parse(TARGET)
robot = tree.getroot()
base = robot.find("link[@name='sentry_base_link']")
visuals = base.findall('visual')
collisions = base.findall('collision')
assert len(visuals) == len(original_visuals) == len(collisions) == 1391
for index, visual in enumerate(visuals):
    original_mesh = original_visuals[index].find('geometry/mesh').get('filename')
    mesh = visual.find('geometry/mesh').get('filename')
    assert original_mesh == mesh, index


def fmt(values):
    return ' '.join(f'{float(v):.12f}'.rstrip('0').rstrip('.') for v in values)


report = []
first_joint = robot.find('joint')
link_insert_index = list(robot).index(first_joint)

for wheel_number, data in enumerate(wheel_data):
    motor = data['motor']
    center = data['center']
    axis = data['axis']
    name = f'sentry_wheel_{motor}_link'
    joint_name = f'base_to_wheel_{motor}_joint'

    wheel_link = ET.Element('link', {'name': name})
    robot.insert(link_insert_index + wheel_number, wheel_link)

    for index, _, _ in sorted(data['selected'], key=lambda item: item[0]):
        visual = visuals[index]
        collision = collisions[index]

        for element in (visual, collision):
            origin = element.find('origin')
            assert origin is not None
            shifted = origin_xyz(element) - center
            origin.set('xyz', fmt(shifted))
            base.remove(element)
            wheel_link.append(element)

    joint = ET.Element('joint', {'name': joint_name, 'type': 'revolute'})
    ET.SubElement(joint, 'parent', {'link': 'sentry_base_link'})
    ET.SubElement(joint, 'child', {'link': name})
    ET.SubElement(joint, 'origin', {'xyz': fmt(center), 'rpy': '0 0 0'})
    ET.SubElement(joint, 'axis', {'xyz': fmt(axis)})
    ET.SubElement(joint, 'limit', {
        'lower': '-3.14159265359',
        'upper': '3.14159265359',
        'effort': '10',
        'velocity': '1.0',
    })
    robot.append(joint)

    report.append({
        'motor': motor,
        'link': name,
        'joint': joint_name,
        'visual_count': len(data['selected']),
        'collision_count': len(data['selected']),
        'center_in_base_m': [round(float(v), 12) for v in center],
        'axis_in_base': [round(float(v), 12) for v in axis],
        'component_root_index': data['component_root_index'],
        'axial_offset_from_component_origin_m': data['axial_offset_from_component_origin_m'],
        'perpendicular_offset_m': data['perpendicular_offset_m'],
        'bbox_min_in_base_m': [round(float(v), 9) for v in data['bbox_min']],
        'bbox_max_in_base_m': [round(float(v), 9) for v in data['bbox_max']],
    })

ET.indent(tree, space='  ')
tree.write(TARGET, encoding='utf-8', xml_declaration=True)
REPORT.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')

print('wheels:', len(wheel_data))
for item in report:
    print(item['motor'], 'visuals', item['visual_count'], 'center', item['center_in_base_m'],
          'axis', item['axis_in_base'])
print('base visuals remaining', len(base.findall('visual')))
print('wrote', TARGET)
print('wrote', REPORT)
