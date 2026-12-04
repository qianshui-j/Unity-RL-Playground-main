"""Check the shipped Unity collision snapshot without requiring a ROS node."""

import hashlib
import importlib.util
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

TOOLS = Path(__file__).resolve().parents[1]
MODEL = TOOLS.parents[2] / 'example/ros2_ws/src/x2_grasp/urdf/simulation'
spec = importlib.util.spec_from_file_location(
    'physical_mesh_snapshot', TOOLS / 'physical_mesh_snapshot.py'
)
snapshot = importlib.util.module_from_spec(spec)
spec.loader.exec_module(snapshot)
build_snapshot = snapshot.build_snapshot
BOUNDS_PATH = MODEL / 'unity_robot_geometry.json'
MESH_PATH = MODEL / 'physical_convex_meshes.json'


def normalized_link(name):
    return (
        name.replace('L_hand_', 'left_hand_')
        .replace('R_hand_', 'right_hand_')
        .replace('L_omnipicker_', 'left_omnipicker_')
        .replace('R_omnipicker_', 'right_omnipicker_')
    )


def test_physical_mesh_snapshot_matches_bounds_version():
    meshes = json.loads(MESH_PATH.read_bytes())
    assert meshes['bounds_sha256'] == hashlib.sha256(BOUNDS_PATH.read_bytes()).hexdigest()


@pytest.mark.parametrize(
    'filename',
    [
        'full_body.urdf.xacro',
        'measured_grippers.urdf.xacro',
    ],
)
def test_measured_model_records_current_bounds_version(filename):
    version = hashlib.sha256(BOUNDS_PATH.read_bytes()).hexdigest()
    assert version in (MODEL / filename).read_text()


def test_every_physical_mesh_has_matching_model_collision_and_bounds():
    meshes = json.loads(MESH_PATH.read_bytes())['shapes']
    bounds = json.loads(BOUNDS_PATH.read_bytes())['boxes']
    model_collisions = {}
    for filename in ('full_body.urdf.xacro', 'measured_grippers.urdf.xacro'):
        document = ET.parse(MODEL / filename)
        for collision in document.findall('.//collision'):
            model_collisions.setdefault(collision.attrib['name'], []).append(collision)

    indexes = {}
    expected_meshes = {}
    for box in bounds:
        if box['geometry_source'] != 'enabled_physical_collider':
            continue
        link = normalized_link(box['link'])
        index = indexes.get(link, 0)
        indexes[link] = index + 1
        if not box['mesh'].startswith('Assets/'):
            continue
        expected_meshes[f'{link}_{index}'] = box

    assert meshes.keys() == expected_meshes.keys(), 'A physical mesh was omitted or renumbered'
    for key, box in expected_meshes.items():
        shape = meshes[key]
        assert shape['link'] == normalized_link(box['link'])
        assert shape['collider'] == box['collider']
        assert shape['collider_path'] == box['collider_path']
        assert shape['mesh'] == box['mesh']
        assert len(shape['vertices']) >= 4
        local = (
            Rotation.from_quat(box['rotation_xyzw'])
            .inv()
            .apply(np.array(shape['vertices']) - np.array(box['center']))
        )
        assert np.all(np.abs(local) <= np.array(box['size']) / 2 + 0.000002), key
        name = key.rsplit('_', 1)
        collision_name = f'{name[0]}_measured_{name[1]}'
        assert collision_name in model_collisions
        for collision in model_collisions[collision_name]:
            center = [float(value) for value in collision.find('origin').attrib['xyz'].split()]
            size = [float(value) for value in collision.find('geometry/box').attrib['size'].split()]
            assert center == pytest.approx(box['center'], abs=1e-9, rel=0)
            assert size == pytest.approx(box['size'], abs=1e-9, rel=0)
            angles = [float(value) for value in collision.find('origin').attrib['rpy'].split()]
            assert Rotation.from_euler('xyz', angles).as_matrix() == pytest.approx(
                Rotation.from_quat(box['rotation_xyzw']).as_matrix(), abs=1e-9, rel=0
            )


@pytest.fixture
def duplicate_names_export():
    shapes = []
    boxes = []
    for index, offset in enumerate((0, 3)):
        points = [
            {'x': x + offset, 'y': y, 'z': z}
            for x, y, z in ((0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1))
        ]
        path = f'Collision/Cylinder[{index}]/MeshCollider[0]'
        metadata = {
            'link': 'left_hip_yaw_link',
            'collider': 'Cylinder',
            'collider_path': path,
            'mesh': 'Assets/Cylinder.asset',
        }
        shapes.append({**metadata, 'convex': True, 'vertices': points})
        boxes.append({**metadata, 'geometry_source': 'enabled_physical_collider'})
    # Bounds and raw discovery order need not agree.
    return {'shapes': list(reversed(shapes))}, {'boxes': boxes}


def test_same_name_colliders_retain_their_distinct_coordinates(duplicate_names_export):
    raw, bounds = duplicate_names_export
    snapshot = build_snapshot(raw, json.dumps(bounds).encode())
    first = snapshot['shapes']['left_hip_yaw_link_0']
    second = snapshot['shapes']['left_hip_yaw_link_1']
    assert max(point[0] for point in first['vertices']) == 1
    assert min(point[0] for point in second['vertices']) == 3


def test_missing_collider_is_rejected_instead_of_silently_omitted(duplicate_names_export):
    raw, bounds = duplicate_names_export
    raw['shapes'].pop()
    with pytest.raises(ValueError, match='Missing convex mesh'):
        build_snapshot(raw, json.dumps(bounds).encode())


def test_duplicate_collider_path_is_rejected(duplicate_names_export):
    raw, bounds = duplicate_names_export
    raw['shapes'].append(raw['shapes'][0])
    with pytest.raises(ValueError, match='Duplicate collider path'):
        build_snapshot(raw, json.dumps(bounds).encode())


def test_unmatched_exported_collider_is_rejected(duplicate_names_export):
    raw, bounds = duplicate_names_export
    bounds['boxes'].pop()
    with pytest.raises(ValueError, match='without matching bounds'):
        build_snapshot(raw, json.dumps(bounds).encode())


def test_updating_measured_bounds_preserves_pinned_joints(tmp_path):
    script = TOOLS / 'update_collision_bounds.py'
    spec = importlib.util.spec_from_file_location('update_bounds', script)
    updater = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(updater)
    before_joints = {}
    before_collisions = {}
    for filename in ('full_body.urdf.xacro', 'measured_grippers.urdf.xacro'):
        source = MODEL / filename
        (tmp_path / filename).write_bytes(source.read_bytes())
        document = ET.parse(source)
        before_joints[filename] = [ET.tostring(joint) for joint in document.findall('.//joint')]
        before_collisions[filename] = [
            ET.tostring(collision) for collision in document.findall('.//collision')
        ]
    bounds = json.loads(BOUNDS_PATH.read_bytes())
    bounds['boxes'][0]['center'][0] += 0.001
    updated_bounds = tmp_path / 'bounds.json'
    updated_bounds.write_bytes(json.dumps(bounds).encode())
    updater.synchronize_models(updated_bounds, tmp_path)
    changed = False
    for filename in before_joints:
        document = ET.parse(tmp_path / filename)
        assert [ET.tostring(joint) for joint in document.findall('.//joint')] == before_joints[
            filename
        ]
        changed |= [
            ET.tostring(collision) for collision in document.findall('.//collision')
        ] != before_collisions[filename]
        assert (
            hashlib.sha256(updated_bounds.read_bytes()).hexdigest()
            in (tmp_path / filename).read_text()
        )
    assert changed, 'The changed source bounds must reach the measured collision model'
