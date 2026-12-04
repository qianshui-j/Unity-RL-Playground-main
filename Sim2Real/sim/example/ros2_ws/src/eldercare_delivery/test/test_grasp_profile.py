"""Target offsets must agree at SDK execution and parking admission."""

import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml
from x2_arm.config import ArmSide
from x2_grasp import grasp_planner
from x2_grasp.target_catalog import build_target_catalog

from eldercare_delivery.runtime.paths import config_directory
from eldercare_delivery.workflow import grasp_adapter
from eldercare_delivery.workflow.grasp_profile import parameters_for_target


@pytest.fixture
def profile():
    directory = config_directory() / 'grasp'
    parameters = {}
    for filename in ('baseline.yaml', 'override.yaml'):
        parameters.update(
            yaml.safe_load((directory / filename).read_text())['/**']['ros__parameters']
        )
    catalog = build_target_catalog(
        parameters['target_names'], parameters['target_descriptions'], parameters['target_aliases']
    )
    args = SimpleNamespace(
        target_catalog=catalog,
        grasp_x_offset=parameters['grasp_x_offset'],
        grasp_plane_z=parameters['grasp_plane_z'],
        gripper_reach=parameters['gripper_reach'],
    )
    return args, json.loads((directory / 'handoff.json').read_text())


@pytest.mark.parametrize('target', ['medicinebottle', 'bottle', 'medicine_bottle'])
def test_bottle_aliases_apply_the_same_default_offset_without_changing_shared_args(profile, target):
    args, settings = profile
    adapted = parameters_for_target(args, target, settings)
    assert adapted.grasp_x_offset == pytest.approx(args.grasp_x_offset + 0.02)
    assert adapted.grasp_plane_z == pytest.approx(args.grasp_plane_z - 0.01)
    repeated = parameters_for_target(args, target, settings)
    assert repeated.grasp_x_offset == adapted.grasp_x_offset
    assert repeated.grasp_plane_z == adapted.grasp_plane_z
    assert args.grasp_x_offset == 0.0
    assert args.grasp_plane_z == 0.14523001108115546


@pytest.mark.parametrize('target', ['cup', 'medicinebox', 'bread', 'milk'])
def test_other_targets_keep_the_original_sdk_parameters_after_a_bottle_goal(profile, target):
    args, settings = profile
    parameters_for_target(args, 'medicinebottle', settings)
    adapted = parameters_for_target(args, target, settings)
    assert adapted is not args
    assert vars(adapted) == vars(args)


def test_original_sdk_uses_the_offset_in_its_actual_grasp_coordinates(profile, monkeypatch):
    args, settings = profile
    adapted = parameters_for_target(args, 'medicinebottle', settings)
    captured = []

    class CoordinatesObserved(Exception):
        pass

    def observe(grasp_xyz, *_args):
        captured.append(grasp_xyz)
        raise CoordinatesObserved()

    monkeypatch.setattr(grasp_planner, 'check_reachable', observe)
    with pytest.raises(CoordinatesObserved):
        grasp_planner._plan_grasp_for_side(
            None, [0.0] * 14, [0.42, -0.18, 0.15], adapted, 'grounding', ArmSide.RIGHT
        )
    assert captured == [
        pytest.approx([0.42 - args.gripper_reach + 0.02, -0.18, args.grasp_plane_z - 0.01])
    ]


@pytest.mark.parametrize('value', [float('nan'), float('inf'), True])
def test_invalid_offsets_are_rejected_before_sdk_execution(profile, value):
    args, settings = profile
    settings['target_ik_offsets_m']['medicinebottle']['forward'] = value
    with pytest.raises(ValueError, match='finite'):
        parameters_for_target(args, 'medicinebottle', settings)


@pytest.mark.parametrize('raises', [False, True])
def test_adapter_delegates_the_sdk_lifecycle_and_restores_its_compatibility_hook(
    profile, monkeypatch, raises
):
    args, _settings = profile
    process = Mock(return_value=True)
    monkeypatch.setattr(grasp_adapter.sdk, '_process_goal', process)

    def run_sdk(argv):
        assert argv == ['--ros-args']
        grasp_adapter.sdk._process_goal(
            SimpleNamespace(target='medicinebottle'), *([None] * 8), args, False
        )
        passed_args = process.call_args.args[-2]
        assert passed_args.grasp_x_offset == pytest.approx(args.grasp_x_offset + 0.02)
        assert passed_args.grasp_plane_z == pytest.approx(args.grasp_plane_z - 0.01)
        if raises:
            raise RuntimeError('SDK shutdown')
        return 0

    monkeypatch.setattr(grasp_adapter.sdk, 'main', run_sdk)
    if raises:
        with pytest.raises(RuntimeError, match='SDK shutdown'):
            grasp_adapter.main(['--ros-args'])
    else:
        assert grasp_adapter.main(['--ros-args']) == 0
    assert grasp_adapter.sdk._process_goal is process
    assert args.grasp_x_offset == 0.0
