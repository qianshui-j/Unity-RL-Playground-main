"""SDK integrity and direct access to the Unity AimDK endpoints."""

import hashlib
import importlib.util
import json
from pathlib import Path

import pytest

from aimdk_msgs.msg import UpperBodyCommandArray

PACKAGE = Path(__file__).resolve().parents[1]
WORKSPACE = PACKAGE.parents[1]


def test_grasp_source_matches_robot_snapshot():
    root = WORKSPACE
    manifest = json.loads((root / 'ROBOT_SOURCE_SHA256.json').read_text())
    for name, expected in manifest.items():
        assert hashlib.sha256((root / 'src' / name).read_bytes()).hexdigest() == expected


def test_sdk_launch_uses_native_unity_services_and_unremapped_hand_topic():
    launch = (PACKAGE / 'launch/grasp_nodes.launch.py').read_text()
    assert "executable='robot_hal'" not in launch
    assert '/x2_sim/robot/hand_command' not in launch
    assert 'SetRemap' not in launch
    assert "executable='local_vision'" in launch
    assert "executable='x2_command_publisher'" in launch
    assert "SetParameter(name='use_sim_time', value=True)" in launch
    assert not (PACKAGE.parent / 'x2_sim_adapter').exists()


def test_official_upper_body_arrays_preserve_robot_joint_positions_without_a_shim():
    message = UpperBodyCommandArray()
    message.head_pos = [0.1, -0.1]
    message.arm_pos = [i * 0.01 for i in range(14)]
    message.hand_sub_mode = 1
    message.hand_pos = [1.0, 0.1]
    assert list(message.arm_pos) == [i * 0.01 for i in range(14)]
    assert list(message.head_pos) == [0.1, -0.1]
    assert list(message.hand_pos) == [1.0, 0.1]


@pytest.fixture
def source_verifier(tmp_path):
    spec = importlib.util.spec_from_file_location('verify_source', WORKSPACE / 'verify_source.py')
    verifier = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(verifier)
    source = tmp_path / 'src/x2_grasp/grasp.py'
    source.parent.mkdir(parents=True)
    source.write_bytes(b'baseline\n')
    manifest = {'x2_grasp/grasp.py': hashlib.sha256(source.read_bytes()).hexdigest()}
    (tmp_path / 'ROBOT_SOURCE_SHA256.json').write_text(json.dumps(manifest))
    return verifier, tmp_path, source


def test_source_verifier_accepts_baseline_and_ignores_python_bytecode(source_verifier):
    verifier, workspace, source = source_verifier
    cache = source.parent / '__pycache__'
    cache.mkdir()
    (cache / 'grasp.cpython-310.pyc').write_bytes(b'generated')
    source.with_suffix('.pyc').write_bytes(b'generated')
    assert verifier.verify_source(workspace) == 0


@pytest.mark.parametrize('difference', ['missing', 'added', 'changed'])
def test_source_verifier_rejects_and_identifies_each_difference(
    source_verifier, capsys, difference
):
    verifier, workspace, source = source_verifier
    expected_path = 'x2_grasp/grasp.py'
    if difference == 'missing':
        source.unlink()
    elif difference == 'added':
        source.with_name('extra.py').write_bytes(b'untracked source')
        expected_path = 'x2_grasp/extra.py'
    else:
        source.write_bytes(b'modified source')
    assert verifier.verify_source(workspace) == 1
    assert f'{difference}: {expected_path}' in capsys.readouterr().err


def test_simulation_manifest_verifies_additions_without_replacing_sdk_hashes(source_verifier):
    verifier, workspace, source = source_verifier
    model = source.parent / 'urdf/simulation/robot.xacro'
    model.parent.mkdir(parents=True)
    model.write_bytes(b'<robot name="snapshot"/>\n')
    models = {
        'x2_grasp/urdf/simulation/robot.xacro': hashlib.sha256(model.read_bytes()).hexdigest()
    }
    (workspace / 'SIMULATION_SOURCE_SHA256.json').write_text(json.dumps(models))
    assert verifier.verify_source(workspace) == 0
    source.write_bytes(b'changed SDK')
    assert verifier.verify_source(workspace) == 1
    source.write_bytes(b'baseline\n')
    model.write_bytes(b'changed snapshot')
    assert verifier.verify_source(workspace) == 1


def test_simulation_manifest_cannot_override_original_sdk_entries(source_verifier):
    verifier, workspace, source = source_verifier
    models = {'x2_grasp/grasp.py': hashlib.sha256(source.read_bytes()).hexdigest()}
    (workspace / 'SIMULATION_SOURCE_SHA256.json').write_text(json.dumps(models))
    with pytest.raises(ValueError, match='must not replace SDK'):
        verifier.verify_source(workspace)


def test_simulation_manifest_cannot_whitelist_unrelated_sdk_files(source_verifier):
    verifier, workspace, source = source_verifier
    extra = source.with_name('unreviewed.py')
    extra.write_bytes(b'unreviewed code')
    models = {'x2_grasp/unreviewed.py': hashlib.sha256(extra.read_bytes()).hexdigest()}
    (workspace / 'SIMULATION_SOURCE_SHA256.json').write_text(json.dumps(models))
    with pytest.raises(ValueError, match='must belong to urdf/simulation'):
        verifier.verify_source(workspace)
