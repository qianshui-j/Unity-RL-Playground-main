"""Admission geometry and lifecycle faults must reject before hardware I/O."""

import copy
import json
import math
import threading
import time
from queue import SimpleQueue
from io import StringIO
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pinocchio as pin
import pytest
import yaml
from x2_arm.config import ArmSide
from x2_grasp.grasp_planner import check_reachable
from x2_grasp.target_catalog import build_target_catalog

ROOT = Path(__file__).resolve().parents[4]
import eldercare_delivery.workflow.handoff as module


def test_handoff_uses_sdk_solver_without_loading_simulation_models(monkeypatch):
    import rclpy

    original_read = Path.read_text
    reads = []

    def read_resource(path, *args, **kwargs):
        reads.append(path)
        assert 'simulation' not in path.parts
        assert path.name not in (
            'hal_contract.json',
            'unity_robot_geometry.json',
            'physical_convex_meshes.json',
            'target_geometry.json',
        )
        return original_read(path, *args, **kwargs)

    monkeypatch.setattr(Path, 'read_text', read_resource)
    rclpy.init()
    node = rclpy.create_node('handoff_input_fixture')
    handoff = None
    try:
        handoff = module.GraspHandoff(node, [0.0] * 14)
        assert handoff.solver is not None
        assert not hasattr(handoff, 'checker')
        assert not hasattr(handoff, 'body')
        assert {path.name for path in reads} >= {'handoff.json', 'baseline.yaml', 'override.yaml'}
    finally:
        if handoff is not None:
            handoff.logger.destroy_node()
        node.destroy_node()
        rclpy.shutdown()


def helper():
    h = object.__new__(module.GraspHandoff)
    h.main_thread = threading.get_ident()
    h.pending_records = SimpleQueue()
    h.settings = json.loads((module.PROFILE / 'handoff.json').read_text())
    profile = yaml.safe_load((module.PROFILE / 'override.yaml').read_text())['/**'][
        'ros__parameters'
    ]
    catalog = build_target_catalog(
        profile['target_names'], profile['target_descriptions'], profile['target_aliases']
    )
    h.args = SimpleNamespace(
        gripper_reach=0.11,
        grasp_x_offset=0.0,
        grasp_plane_z=0.14523001108115546,
        target_catalog=catalog,
    )
    h.base_args = h.args
    h.reference_pose = np.zeros(3)
    h.reference_root_z = 0.0
    h.map_base = pin.SE3.Identity()
    h.map_torso = pin.SE3.Identity()
    h.world_target = np.array([0.42, -0.24, 0.14])
    h.node = SimpleNamespace(
        stop_requested=False,
        healthy=lambda: True,
        evidence=StringIO(),
        physical_time=lambda: 0.0,
        received={'control': 100.0, 'odom': 100.0},
        latest={
            'control': {
                'episode_id': 7,
                'session_id': 's',
                'standing': True,
                'owner': '',
                'root_speed_mps': 0.0,
                'root_angular_speed_radps': 0.0,
            },
            'odom': SimpleNamespace(
                pose=SimpleNamespace(
                    pose=SimpleNamespace(
                        position=SimpleNamespace(x=0.0, y=0.0),
                        orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                    )
                )
            ),
            'competition': {'elapsed_sec': 20.0},
        },
    )
    h.episode = 7
    h.session = 's'
    h.handoff_started = 10.0
    return h


def test_standoff_region_moves_a_centerline_target_to_the_right_arm_workspace():
    h = helper()
    h.world_target = np.array([0.42, -0.04, 0.14])
    h.guard = lambda: None
    h.record = Mock()
    vectors = []

    def check(pose):
        vector = h.base_at(pose).inverse() * h.world_target
        vectors.append(vector)
        if vector[1] > -0.10:
            raise RuntimeError('SDK rejects a target outside the right arm workspace')
        return {'side': 'right'}

    h.check_pose = check
    region, entry = h.select_entry_region('medicinebox', (0.0, 0.0, 0.0))
    assert len(vectors) >= 9
    assert all(vector[1] <= -0.10 for vector in vectors[-8:])
    assert region['center'][1] == pytest.approx(0.10)
    assert entry[0] == pytest.approx(region['center'][0] - 0.55)
    assert entry[1:] == pytest.approx(region['center'][1:])


def test_standoff_region_rejects_a_reachable_center_with_no_reachable_corners():
    h = helper()
    h.guard = lambda: None
    h.record = Mock()

    def check(pose):
        if abs(pose[2]) > 0.001:
            raise RuntimeError('SDK corner trajectory is unreachable')
        return {'side': 'right'}

    h.check_pose = check
    with pytest.raises(RuntimeError, match='停车余量'):
        h.select_entry_region('cup', (0.0, 0.0, 0.0))
    assert not any(c.args[0] == 'entry_region_validated' for c in h.record.call_args_list)


@pytest.mark.parametrize('target', ['cup', 'milk', 'medicinebottle', 'medicinebox'])
def test_standoff_region_corners_pass_the_unchanged_native_sdk(target):
    import rclpy
    from eldercare_delivery.workflow.delivery import INITIAL

    rclpy.init()
    node = rclpy.create_node('native_entry_region_fixture')
    node.healthy = lambda: True
    h = module.GraspHandoff(node, INITIAL)
    try:
        h.spin = h.guard = lambda: None
        h.record = Mock()
        h.reference_pose = np.array([-0.5, 0.0, 0.0])
        h.reference_root_z = 0.645
        h.map_base = pin.SE3(np.eye(3), np.array([-0.5, 0.0, 0.645]))
        h.world_target = np.array([0.42, -0.22, 0.815])
        h.args = module.parameters_for_target(h.base_args, target, h.settings)
        region, entry = h.select_entry_region(target, (0.0, 0.0, 0.0))
        assert min(region['half_width'][:2]) >= 0.015
        assert entry[0] < region['center'][0] - 0.5
        assert h.record.call_args.kwargs['sdk_corners_checked'] == 8
    finally:
        h.logger.destroy_node()
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize(
    ('requested', 'expected'),
    [
        ('cup', 'cup'),
        ('medicinebottle', 'medicinebottle'),
        ('medicinebox', 'medicinebox'),
        ('milk', 'milk'),
        ('bottle', 'medicinebottle'),
        ('bread', 'medicinebox'),
    ],
)
def test_perception_uses_sdk_catalog_identity_without_collapsing_milk(
    monkeypatch, requested, expected
):
    h = helper()
    h.spin = h.stopped = h.guard = lambda: None
    h.publisher = h.target_listener = h.result_listener = h.localizer_listener = None
    received = []

    class RequestObserved(Exception):
        pass

    def observe(_node, target, *_args, **_kwargs):
        received.append(target)
        raise RequestObserved()

    monkeypatch.setattr(module, 'acquire_grounding_target_with_retry', observe)
    with pytest.raises(RequestObserved):
        h.acquire_frame(requested)
    assert received == [expected]


@pytest.mark.parametrize('held_tail,expect_held', [(0.055, True), (0.10, False)])
def test_lateral_model_prefers_heading_hold_only_when_the_calibrated_drift_fits(
    held_tail, expect_held
):
    h = helper()
    legacy = dict(
        speed=0.3,
        tail=[0.05, 0.01, 0.0],
        validated_support_phases=[0],
        drift_forward_per_lateral=0.2,
    )
    held = dict(legacy, tail=[held_tail, 0.01, -0.025], angular_bias=0.04, yaw_gain=1.2)
    h.settings['stop_models']['left'] = legacy
    h.settings['left_motion_models'] = [held]
    selected = h.navigation_model(np.zeros(3), np.array([0.07, 0.11, 0.0]))
    assert selected is (held if expect_held else legacy)


def test_complete_heading_region_preserves_sdk_reach_margin():
    h = helper()
    half, corners = h.region_corners(np.zeros(3))
    assert half[0] >= 0.015 and half[0] < 0.034
    assert len(corners) == 8
    assert all(0.23 <= reach <= 0.35 for _, reach in corners)


def test_large_lateral_target_cannot_get_an_unqualified_narrow_region():
    h = helper()
    h.world_target[1] = -0.7
    with pytest.raises(RuntimeError, match='余量不足'):
        h.region_corners(np.zeros(3))


@pytest.mark.parametrize(
    'fault',
    [
        'stale',
        'episode',
        'session',
        'operator_stop',
        'judge_stop',
        'local_budget',
    ],
)
def test_admission_stops_on_identity_freshness_and_budget_faults(monkeypatch, fault):
    h = helper()
    monkeypatch.setattr(module.time, 'monotonic', lambda: 100.0)
    if fault == 'stale':
        h.node.received['control'] = 99.49
    elif fault == 'episode':
        h.node.latest['control']['episode_id'] = 8
    elif fault == 'session':
        h.node.latest['control']['session_id'] = 'previous'
    elif fault == 'operator_stop':
        h.node.stop_requested = True
    elif fault == 'judge_stop':
        h.node.healthy = lambda: False
    elif fault == 'local_budget':
        h.node.latest['competition']['elapsed_sec'] = 71.0
    with pytest.raises((RuntimeError, InterruptedError)):
        h.guard()


def test_valid_admission_does_not_mutate_feedback(monkeypatch):
    h = helper()
    before = copy.deepcopy(h.node.latest)
    monkeypatch.setattr(module.time, 'monotonic', lambda: 100.0)
    h.guard()
    assert h.node.latest == before


def test_handoff_needs_no_round_limit_readback_late_in_a_unity_round(monkeypatch):
    h = helper()
    h.handoff_started = 290.0
    h.node.latest['competition']['elapsed_sec'] = 291.0
    monkeypatch.setattr(module.time, 'monotonic', lambda: 100.0)
    h.guard()
    assert set(h.node.latest['competition']) == {'elapsed_sec'}
    h.node.healthy = lambda: False
    with pytest.raises(RuntimeError, match='不再允许运动'):
        h.guard()


def test_new_localization_generation_cannot_reuse_the_previous_image_world_target(monkeypatch):
    h = helper()
    monkeypatch.setattr(module.time, 'monotonic', lambda: 100.0)
    h.node.localization_epoch = ('s', 1)
    h.perception_epoch = ('s', 1)
    h.guard()
    h.node.localization_epoch = ('s', 2)
    with pytest.raises(RuntimeError, match='localization epoch changed'):
        h.guard()


def test_late_image_from_before_localization_cannot_be_transformed_with_new_map(monkeypatch):
    h = helper()
    monkeypatch.setattr(module.time, 'monotonic', lambda: 100.0)
    h.spin = lambda: None
    h.stopped = lambda: None
    h.publisher = h.target_listener = h.result_listener = h.localizer_listener = None
    h.node.localization_epoch = ('s', 2)
    h.node.joint_feedback = SimpleNamespace(minimum_stamp=2_000_000_000)
    h.node.get_clock = lambda: SimpleNamespace(now=lambda: module.Time(seconds=3))
    monkeypatch.setattr(
        module,
        'acquire_grounding_target_with_retry',
        lambda *_args, **_kwargs: ('grounding', [0.42, -0.24, 0.14], 'base_link', '1.000000000'),
    )
    with pytest.raises(RuntimeError, match='predates localization epoch'):
        h.acquire('cup')


def test_missing_exact_visual_frame_requests_another_observation_before_planning():
    h = helper()
    h.acquire_frame = Mock(side_effect=[RuntimeError('timeout: 视觉图像时刻TF'), None])
    h.record = Mock()
    h.spin = Mock()
    h.acquire('cup')
    assert h.acquire_frame.call_count == 2
    h.spin.assert_called_once()


def test_exact_visual_frame_retry_is_bounded():
    h = helper()
    h.acquire_frame = Mock(side_effect=RuntimeError('timeout: 视觉图像时刻TF'))
    h.record = Mock()
    h.spin = Mock()
    with pytest.raises(RuntimeError, match='视觉图像时刻TF'):
        h.acquire('cup')
    assert h.acquire_frame.call_count == 3


@pytest.mark.parametrize(
    'error', [RuntimeError('localization epoch changed'), InterruptedError('operator stop')]
)
def test_visual_frame_retry_does_not_hide_localization_changes_or_operator_stop(error):
    h = helper()
    h.acquire_frame = Mock(side_effect=error)
    h.record = Mock()
    h.spin = Mock()
    with pytest.raises(type(error), match=str(error)):
        h.acquire('cup')
    h.acquire_frame.assert_called_once()
    h.spin.assert_not_called()


@pytest.mark.parametrize(
    'fault, reason',
    [
        ('stale', 'control_stale'),
        ('episode', 'episode_changed'),
        ('session', 'session_changed'),
    ],
)
def test_rejected_feedback_records_the_specific_fault_and_original_sample_age(
    monkeypatch, fault, reason
):
    h = helper()
    monkeypatch.setattr(module.time, 'monotonic', lambda: 100.0)
    if fault == 'stale':
        h.node.received['control'] = 98.4
    elif fault == 'episode':
        h.node.latest['control']['episode_id'] = 8
    else:
        h.node.latest['control']['session_id'] = 'previous'
    before = copy.deepcopy(h.node.received)
    with pytest.raises(RuntimeError, match=reason):
        h.guard()
    record = json.loads(h.node.evidence.getvalue())['value']
    assert record['kind'] == 'feedback_rejected' and record['reason'] == reason
    assert record['control_age_seconds'] == pytest.approx(100.0 - before['control'])
    assert record['odom_age_seconds'] == 0.0
    assert record['expected_episode_id'] == 7 and record['expected_session_id'] == 's'
    assert record['control_episode_id'] == h.node.latest['control']['episode_id']
    assert record['control_session_id'] == h.node.latest['control']['session_id']
    assert h.node.received == before


@pytest.mark.parametrize('queued_callbacks', [1, 64, 200])
def test_acquire_consumes_queued_feedback_before_freshness_admission(monkeypatch, queued_callbacks):
    h = helper()
    h.node.received['control'] = 99.4
    monkeypatch.setattr(module.time, 'monotonic', lambda: 100.0)
    received = [0]

    def receive_queued_control(*_args, **_kwargs):
        received[0] += 1
        if received[0] >= queued_callbacks:
            h.node.received['control'] = 100.0

    monkeypatch.setattr(module.rclpy, 'spin_once', receive_queued_control)

    class ReachedPhysicalStop(Exception):
        pass

    def physical_stop():
        raise ReachedPhysicalStop()

    h.stopped = physical_stop
    with pytest.raises(ReachedPhysicalStop):
        h.acquire('cup')


def test_acquire_still_rejects_stale_feedback_after_draining_callbacks(monkeypatch):
    h = helper()
    h.node.received['control'] = 99.4
    hardware = []
    now = [100.0]
    monkeypatch.setattr(module.time, 'monotonic', lambda: now[0])

    def no_fresh_data(*_args, **_kwargs):
        now[0] += 0.01

    monkeypatch.setattr(module.rclpy, 'spin_once', no_fresh_data)
    h.stopped = lambda: hardware.append('physical_stop')
    with pytest.raises(RuntimeError, match='反馈过期'):
        h.acquire('cup')
    assert hardware == []


def test_feedback_drain_has_a_time_budget_and_keeps_stale_feedback_rejected(monkeypatch):
    h = helper()
    h.node.received['control'] = 99.4
    now = [100.0]
    calls = []
    monkeypatch.setattr(module.time, 'monotonic', lambda: now[0])

    def slow_callback(*_args, **_kwargs):
        calls.append(True)
        now[0] += 0.001

    monkeypatch.setattr(module.rclpy, 'spin_once', slow_callback)
    h.pump_feedback()
    with pytest.raises(RuntimeError, match='反馈过期'):
        h.guard()
    assert 1 <= len(calls) <= 21


def test_stop_observation_consumes_queued_control_before_guard(monkeypatch):
    h = helper()
    h.node.received['control'] = 99.4
    monkeypatch.setattr(module.time, 'monotonic', lambda: 100.0)
    monkeypatch.setattr(
        module.rclpy, 'spin_once', lambda *_args, **_kwargs: h.node.received.update(control=100.0)
    )
    observed = []
    h.node.wait = lambda predicate, *_args: observed.append(predicate())
    h.stopped()
    assert h.node.received['control'] == 100.0
    assert observed == [False]  # One fresh sample does not prove a physical stop.


def test_visual_wait_drains_telemetry_after_an_unrelated_callback(monkeypatch):
    h = helper()
    now = [100.0]
    queued = []
    monkeypatch.setattr(module.time, 'monotonic', lambda: now[0])

    def receive(*_args, **_kwargs):
        if queued and queued.pop(0) == 'control':
            h.node.received['control'] = now[0]

    monkeypatch.setattr(module.rclpy, 'spin_once', receive)
    h.stopped = lambda: None
    h.publisher = h.target_listener = h.result_listener = h.localizer_listener = None

    class ReceivedFreshFeedback(Exception):
        pass

    def visual_request(*args, **_kwargs):
        now[0] = 100.1
        h.node.received['control'] = 99.4
        queued.extend(['other', 'control'])
        args[6].spin_once(h.node, timeout_sec=0.0)
        raise ReceivedFreshFeedback()

    monkeypatch.setattr(module, 'acquire_grounding_target_with_retry', visual_request)
    with pytest.raises(ReceivedFreshFeedback):
        h.acquire('cup')
    assert h.node.received['control'] == 100.1


def test_visual_wait_can_receive_fresh_feedback_after_a_short_delivery_gap(monkeypatch):
    h = helper()
    now = [100.0]
    h.node.received.update(control=99.49, odom=99.49)
    h.last_spin = 99.995
    monkeypatch.setattr(module.time, 'monotonic', lambda: now[0])

    def delayed_feedback(*_args, **_kwargs):
        now[0] += 0.005
        if now[0] >= 100.03:
            h.node.received.update(control=now[0], odom=now[0])

    monkeypatch.setattr(module.rclpy, 'spin_once', delayed_feedback)
    h.spin()
    assert h.node.received['control'] >= 100.03
    assert h.node.received['odom'] >= 100.03


@pytest.mark.parametrize('fresh_callback', [True, False])
@pytest.mark.parametrize('base_age', [0.1, 0.6])
def test_perception_consumes_pending_feedback_before_measured_state_admission(
    monkeypatch, fresh_callback, base_age
):
    h = helper()
    now, queued = [100.0], []
    monkeypatch.setattr(module.time, 'monotonic', lambda: now[0])

    def receive(*_args, **_kwargs):
        now[0] += 0.001
        if queued and queued.pop(0) == 'feedback':
            h.node.received.update(control=now[0], odom=now[0])

    monkeypatch.setattr(module.rclpy, 'spin_once', receive)
    h.stopped = lambda: None
    h.publisher = h.target_listener = h.result_listener = h.localizer_listener = None

    def perceive(*_args, **_kwargs):
        now[0] += 0.6
        queued.extend(['other', 'feedback'] if fresh_callback else ['other'])
        return 'grounding', [0.42, -0.24, 0.14], 'base_link', '1.000000000'

    monkeypatch.setattr(module, 'acquire_grounding_target_with_retry', perceive)
    body_time = module.Time(seconds=2.0 - base_age)
    transform_times = []

    def measured_transform(parent, child, stamp):
        transform_times.append((parent, child, stamp.nanoseconds))
        if stamp.nanoseconds == body_time.nanoseconds:
            return pin.SE3(pin.rpy.rpyToMatrix(0.0, 0.0, 0.25), np.array([0.1, 0.2, 0.7]))
        return pin.SE3.Identity()

    h.transform = measured_transform
    h.node.get_clock = lambda: SimpleNamespace(now=lambda: module.Time(seconds=2))
    h.node.tf = SimpleNamespace(can_transform=lambda *_args: True)
    h.node.latest['odom'].header = SimpleNamespace(stamp=body_time.to_msg())
    h.node.wait_for_measured_configuration = Mock(
        side_effect=AssertionError('perception must not wait for unrelated joint/hand groups')
    )

    def wait(predicate, description, *_args):
        if not predicate():
            raise RuntimeError('timeout: ' + description)

    h.node.wait = wait
    h.record = Mock()
    if fresh_callback and base_age < 0.5:
        h.acquire('cup')
        assert now[0] - h.node.received['control'] <= 0.5
        assert h.reference_pose == pytest.approx([0.1, 0.2, 0.25])
        assert h.reference_root_z == pytest.approx(0.7)
        assert h.world_target == pytest.approx([0.42, -0.24, 0.14])
        assert ('map', 'base_link', body_time.nanoseconds) in transform_times
        assert not any(child == 'torso_link' for _, child, _ in transform_times)
        assert not hasattr(h, 'checker')
        h.node.wait_for_measured_configuration.assert_not_called()
        assert not hasattr(h.args, 'grounding_retry_attempts')
    elif fresh_callback:
        with pytest.raises(RuntimeError, match='fresh matched base TF'):
            h.acquire('cup')
    else:
        with pytest.raises(RuntimeError, match='反馈过期'):
            h.acquire('cup')


def test_feedback_wait_honors_operator_stop_without_using_the_stale_snapshot(monkeypatch):
    h = helper()
    h.node.received.update(control=99.4, odom=99.4)
    monkeypatch.setattr(module.time, 'monotonic', lambda: 100.0)

    def stop_requested(*_args, **_kwargs):
        h.node.stop_requested = True

    monkeypatch.setattr(module.rclpy, 'spin_once', stop_requested)
    with pytest.raises(InterruptedError, match='终止'):
        h.wait_for_feedback()
    assert h.node.received == {'control': 99.4, 'odom': 99.4}


def test_planning_obeys_an_operator_pause_at_a_physical_boundary(monkeypatch):
    h = helper()
    h.node.pause_requested = True
    paused = []
    h.node.pause_at_boundary = lambda: paused.append(True)
    monkeypatch.setattr(module.time, 'monotonic', lambda: 100.0)
    monkeypatch.setattr(module.rclpy, 'spin_once', lambda *_args, **_kwargs: None)
    h.spin()
    assert paused == [True]


def test_readonly_worker_keeps_ros_and_event_io_on_main_thread():
    h = helper()
    main = threading.get_ident()
    workers = []
    h.pump_feedback = lambda: None
    h.node.received.update(control=time.monotonic(), odom=time.monotonic())

    class MainEvidence(StringIO):
        def write(self, value):
            assert threading.get_ident() == main
            return super().write(value)

    h.node.evidence = MainEvidence()
    h.node.physical_time = lambda: 0.0

    def wait(predicate, *_args):
        assert threading.get_ident() == main
        deadline = time.monotonic() + 2.0
        while not predicate():
            assert time.monotonic() < deadline
            time.sleep(0.001)

    h.node.wait = wait

    def work():
        workers.append(threading.get_ident())
        h.record('readonly_proof')
        return 'proof'

    assert h.readonly(work) == 'proof'
    assert workers and workers[0] != main
    assert 'readonly_proof' in h.node.evidence.getvalue()


@pytest.mark.parametrize(
    'fault, reason',
    [
        ('stale', 'control_stale'),
        ('episode', 'episode_changed'),
        ('session', 'session_changed'),
    ],
)
def test_worker_feedback_failure_reaches_main_thread_and_flushes_its_evidence(
    monkeypatch, fault, reason
):
    h = helper()
    main = threading.get_ident()
    monkeypatch.setattr(module.time, 'monotonic', lambda: 100.0)
    h.pump_feedback = lambda: None

    class MainEvidence(StringIO):
        def write(self, value):
            assert threading.get_ident() == main
            return super().write(value)

    h.node.evidence = MainEvidence()

    def wait(predicate, *_args):
        for _ in range(1000):
            if predicate():
                return
            time.sleep(0.001)
        raise AssertionError('readonly worker did not finish')

    h.node.wait = wait

    def work():
        assert threading.get_ident() != main
        if fault == 'stale':
            h.node.received['control'] = 98.4
        elif fault == 'episode':
            h.node.latest['control']['episode_id'] = 8
        else:
            h.node.latest['control']['session_id'] = 'previous'
        h.guard()

    with pytest.raises(RuntimeError, match=reason):
        h.readonly(work)
    record = json.loads(h.node.evidence.getvalue())['value']
    assert record['kind'] == 'feedback_rejected' and record['reason'] == reason
    assert record['control_age_seconds'] == pytest.approx(1.6 if fault == 'stale' else 0.0)
    assert h.pending_records.empty()


def test_readonly_consumes_queued_snapshot_feedback_before_starting_worker(monkeypatch):
    h = helper()
    h.node.received.update(control=99.4, odom=99.4)
    monkeypatch.setattr(module.time, 'monotonic', lambda: 100.0)
    pumped = []

    def receive(*_args, **_kwargs):
        assert threading.get_ident() == h.main_thread
        pumped.append(True)
        h.node.received.update(control=100.0, odom=100.0)

    monkeypatch.setattr(module.rclpy, 'spin_once', receive)

    def wait(predicate, *_args):
        for _ in range(100):
            if predicate():
                return
            time.sleep(0.001)
        pytest.fail('worker did not finish')

    h.node.wait = wait

    def work():
        h.spin()
        return 'fresh proof'

    assert h.readonly(work) == 'fresh proof'
    assert pumped


def test_readonly_rejects_a_stale_snapshot_before_numerical_work(monkeypatch):
    h = helper()
    h.node.received.update(control=99.4, odom=99.4)
    entered = []
    now = [100.0]
    monkeypatch.setattr(module.time, 'monotonic', lambda: now[0])

    def no_fresh_data(*_args, **_kwargs):
        now[0] += 0.01

    monkeypatch.setattr(module.rclpy, 'spin_once', no_fresh_data)
    with pytest.raises(RuntimeError, match='反馈过期'):
        h.readonly(lambda: entered.append(True))
    assert entered == []


def test_pause_after_numerical_planning_requires_a_fresh_snapshot():
    h = helper()
    paused = []
    h.pump_feedback = lambda: None
    h.node.received.update(control=time.monotonic(), odom=time.monotonic())
    h.node.wait = lambda predicate, *_args: None
    h.node.pause_requested = True
    h.node.pause_at_boundary = lambda: paused.append(True)
    with pytest.raises(module.PlanningPaused):
        h.readonly(lambda: True, pause_boundary=True)
    assert paused == [True]


def test_operator_stop_interrupts_the_worker_before_any_handoff():
    h = helper()
    started = threading.Event()
    h.pump_feedback = lambda: None
    h.node.received['control'] = h.node.received['odom'] = time.monotonic()

    def work():
        started.set()
        while True:
            h.spin()

    def wait(predicate, *_args):
        assert started.wait(1.0)
        h.node.stop_requested = True
        deadline = time.monotonic() + 1.0
        while not predicate():
            assert time.monotonic() < deadline
            time.sleep(0.001)

    h.node.wait = wait
    with pytest.raises(InterruptedError, match='终止'):
        h.readonly(work)


def test_handoff_reuses_only_a_current_continuous_physical_stop(monkeypatch):
    h = helper()
    observation = module.PhysicalStopObservation()
    for stamp in np.arange(98.4, 100.05, 0.1):
        observation.observe(float(stamp), h.node.latest['control'])
    h.node.idle_stop_observation = observation
    h.node.wait = lambda predicate, *_args: predicate() or pytest.fail(
        'original stop was not confirmed'
    )
    monkeypatch.setattr(module.time, 'monotonic', lambda: 100.0)
    monkeypatch.setattr(module.rclpy, 'spin_once', lambda *_args, **_kwargs: None)
    began = observation.started_at
    h.stopped()
    assert observation.started_at == began


def test_pure_lateral_navigation_rejects_fore_drift_mismatch_before_ik():
    h = helper()
    with pytest.raises(RuntimeError, match='纯侧移路径'):
        h.navigation_model(np.zeros(3), np.array([0.30, 0.4, 0.0]))
    fore = 0.435 * (0.4 - 0.0012) + 0.074
    assert h.navigation_model(np.zeros(3), np.array([fore, 0.4, 0.0]))['speed'] == 0.3


def test_uncalibrated_candidates_do_not_invoke_original_ik():
    h = helper()
    h.record = lambda *_args, **_kwargs: None
    h.guard = lambda: None
    h.settings['grip_candidates'] = {'cup': [0.31]}
    h.navigation_model = lambda *_args: (_ for _ in ()).throw(RuntimeError('uncalibrated'))
    h.check_pose = lambda *_args: pytest.fail('IK must follow calibrated path admission')
    with pytest.raises(RuntimeError, match='无可抓取'):
        h.select_region('cup', [0.0, 0.0, 0.0])


def test_left_plan_is_not_handed_to_the_existing_right_arm_delivery(monkeypatch):
    h = helper()
    h.spin = lambda: None
    h.initial = np.zeros(14)
    h.planner = SimpleNamespace()
    monkeypatch.setattr(
        module,
        'plan_grasp',
        lambda *_args, **_kwargs: SimpleNamespace(side=SimpleNamespace(value='left')),
    )
    with pytest.raises(RuntimeError, match='右臂'):
        h.check_pose(np.zeros(3))


@pytest.mark.parametrize('grip_x', [0.229, 0.351187, 0.359, 0.361])
def test_measured_grasp_admission_uses_sdk_reachability_instead_of_a_second_margin(
    monkeypatch, grip_x
):
    h = helper()
    h.spin = lambda: None
    h.initial = np.zeros(14)
    h.planner = SimpleNamespace()
    h.world_target = np.array([grip_x + h.args.gripper_reach, -0.18, 0.15])

    def sdk_reachability(_planner, _initial, target, args, _source, **_options):
        grasp = [target[0] - args.gripper_reach, target[1], target[2]]
        check_reachable(grasp, target, args, 'SDK admission', ArmSide.RIGHT)
        return SimpleNamespace(side=ArmSide.RIGHT)

    monkeypatch.setattr(module, 'plan_grasp', sdk_reachability)
    if grip_x == 0.361:
        with pytest.raises(RuntimeError, match='前伸极限'):
            h.check_pose(np.zeros(3))
    else:
        assert h.check_pose(np.zeros(3))['grip_x'] == pytest.approx(grip_x)


def test_parking_candidate_solves_center_ik_once_and_bounds_region_reach():
    h = helper()
    h.settings['grip_candidates'] = {'cup': [0.31]}
    h.settings['lateral_candidates_m'] = {'cup': [0.0]}
    h.settings['heading_offsets_rad'] = {'cup': [0.0]}
    h.check_pose = Mock(return_value={'side': 'right'})
    h.record = Mock()
    region = h.select_region('cup', np.zeros(3))
    h.check_pose.assert_called_once()
    assert h.check_pose.call_args.args[0] == pytest.approx(region['center'])
    assert region['approach_angular_bias'] == h.settings['stop_models']['forward']['angular_bias']
    assert region['approach_yaw_gain'] == h.settings['stop_models']['forward']['yaw_gain']
    _, corners = h.region_corners(np.asarray(region['center']))
    assert len(corners) == 8
    assert all(0.23 <= reach <= 0.35 for _, reach in corners)


def heading_selection_helper(heading):
    h = helper()
    h.reference_pose[2] = heading
    h.map_base = pin.SE3(pin.rpy.rpyToMatrix(0.0, 0.0, heading), np.zeros(3))
    h.settings['grip_candidates'] = {'cup': [0.31]}
    h.settings['lateral_candidates_m'] = {'cup': [0.0]}
    h.settings['heading_offsets_rad'] = {'cup': [0.0]}
    h.record = Mock()
    h.guard = lambda: None
    return h


def test_stationary_heading_is_checked_before_turning_for_a_parking_candidate():
    h = heading_selection_helper(-0.04)
    h.check_pose = Mock(return_value={'side': 'right'})
    region = h.select_region('cup', np.zeros(3))
    assert region['center'][2] == pytest.approx(-0.04)
    h.check_pose.assert_called_once()
    assert h.check_pose.call_args.args[0] == pytest.approx(region['center'])
    _, corners = h.region_corners(np.asarray(region['center']))
    assert all(0.23 <= reach <= 0.35 for _, reach in corners)


def test_stationary_heading_rejected_by_sdk_falls_back_to_validated_nominal_candidate():
    h = heading_selection_helper(-0.04)
    headings = []

    def check(pose):
        headings.append(pose[2])
        if abs(pose[2] + 0.04) < 1e-6:
            raise RuntimeError('SDK rejected measured heading')
        return {'side': 'right'}

    h.check_pose = check
    region = h.select_region('cup', np.zeros(3))
    assert headings == pytest.approx([-0.04, 0.0])
    assert region['center'][2] == pytest.approx(0.0)


def test_nominal_heading_outside_current_approach_envelope_does_not_exclude_stationary_heading():
    h = heading_selection_helper(0.21)
    h.world_target = pin.rpy.rpyToMatrix(0.0, 0.0, 0.21) @ np.array([0.47, -0.24, 0.14])
    h.check_pose = Mock(return_value={'side': 'right'})
    region = h.select_region('cup', np.zeros(3))
    assert region['center'][2] == pytest.approx(0.21)
    h.check_pose.assert_called_once()
    assert abs(region['center'][2] - h.reference_pose[2]) <= module.PARKING_HEADING_LIMIT


def test_sdk_rejection_cannot_fall_back_to_a_heading_outside_the_current_approach_envelope():
    h = heading_selection_helper(0.21)
    h.world_target = pin.rpy.rpyToMatrix(0.0, 0.0, 0.21) @ np.array([0.47, -0.24, 0.14])
    h.check_pose = Mock(side_effect=RuntimeError('SDK rejected measured pose'))
    with pytest.raises(RuntimeError, match='无可抓取'):
        h.select_region('cup', np.zeros(3))
    assert all(
        abs(call.args[0][2] - h.reference_pose[2]) <= module.PARKING_HEADING_LIMIT
        for call in h.check_pose.call_args_list
    )


def test_lateral_candidates_fit_the_held_heading_model_before_open_loop_seeds():
    h = helper()
    h.reference_pose = np.array([0.10607111475, -1.62805128095, -3.07521958405])
    rotation = pin.rpy.rpyToMatrix(0.0, 0.0, h.reference_pose[2])
    h.reference_root_z = 0.66
    h.map_base = pin.SE3(rotation, np.array([*h.reference_pose[:2], h.reference_root_z]))
    h.world_target = h.map_base * np.array([0.50884343052, 0.18534325027, 0.14661146443])
    h.spin = h.guard = lambda: None
    h.record = Mock()
    h.check_pose = Mock(return_value={'side': 'right'})
    region = h.select_region('medicinebox', np.array([0.04, -2.01, math.pi + 0.16]))
    assert region['calibration_source'].endswith('lateral_heading_hold.json')
    assert region['approach_forward_speed'] == -0.02
    assert region['center'][2] == pytest.approx(h.reference_pose[2])
    h.check_pose.assert_called_once()


@pytest.mark.parametrize('initially_reachable', [True, False])
def test_initial_sdk_admission_avoids_navigation_when_the_measured_pose_is_already_reachable(
    initially_reachable,
):
    h = helper()
    h.node.latest['competition']['episode_id'] = h.episode
    h.guard = lambda: None
    h.acquire = Mock()
    h.readonly = lambda operation, *args, **_options: operation(*args)
    proof = {'side': 'right'}
    h.check_pose = Mock(
        side_effect=[proof]
        if initially_reachable
        else [RuntimeError('SDK requires adjustment'), proof]
    )
    h.select_region = Mock(return_value={'center': [0.05, 0.0, 0.0], 'timeout_seconds': 30.0})
    h.record = Mock()
    h.node.nav = Mock()
    h.approach('cup', (0.0, 0.0, 0.0))
    assert h.node.parking_pose == tuple(h.reference_pose)
    assert h.node.nav.call_count == (0 if initially_reachable else 1)
    assert h.select_region.call_count == (0 if initially_reachable else 1)
    assert h.check_pose.call_count == (1 if initially_reachable else 2)


def test_parking_admission_uses_the_same_bottle_offsets_and_restores_other_target_defaults():
    h = helper()
    h.node.latest['competition']['episode_id'] = h.episode
    h.guard = lambda: None
    h.acquire = Mock()
    h.record = Mock()
    h.readonly = lambda operation, *args, **_options: operation(*args)
    observations = []

    def check(_pose):
        observations.append((h.args.grasp_x_offset, h.args.grasp_plane_z))
        return {'side': 'right'}

    h.check_pose = check
    for target in ('medicinebottle', 'cup', 'medicinebottle'):
        h.approach(target, (0.0, 0.0, 0.0))
    baseline_z = h.base_args.grasp_plane_z
    assert observations == [
        pytest.approx((0.02, baseline_z - 0.01)),
        pytest.approx((0.0, baseline_z)),
        pytest.approx((0.02, baseline_z - 0.01)),
    ]
    assert h.base_args.grasp_x_offset == 0.0


def test_stationary_heading_uses_shortest_angle_across_pi():
    measured, nominal = -math.pi + 0.02, math.pi - 0.02
    h = heading_selection_helper(measured)
    h.world_target = pin.rpy.rpyToMatrix(0.0, 0.0, nominal) @ np.array([0.45, -0.24, 0.14])
    h.check_pose = Mock(return_value={'side': 'right'})
    region = h.select_region('cup', np.array([0.0, 0.0, nominal]))
    assert region['center'][2] == pytest.approx(measured)
    h.check_pose.assert_called_once()


def test_measured_heading_rejection_still_consumes_the_existing_sdk_candidate_budget():
    h = heading_selection_helper(-0.04)
    h.settings['max_planning_candidates'] = 1
    h.check_pose = Mock(side_effect=RuntimeError('SDK rejected measured heading'))
    with pytest.raises(RuntimeError, match='无可抓取'):
        h.select_region('cup', np.zeros(3))
    h.check_pose.assert_called_once()


@pytest.mark.parametrize('sdk_checks_cancel', [True, False])
@pytest.mark.parametrize(
    'fault', ['stop', 'epoch', 'session', 'moving', 'pose', 'control_stale', 'odom_stale']
)
def test_sdk_ik_rejects_snapshot_changes_before_returning_a_grasp_proof(
    monkeypatch, sdk_checks_cancel, fault
):
    h = helper()
    h.main_thread = -1
    h.wait_for_feedback = lambda: None
    h.initial = np.zeros(14)
    h.planner = SimpleNamespace()
    h.perception_epoch = h.node.localization_epoch = ('s', 1)
    monkeypatch.setattr(module.time, 'monotonic', lambda: 100.0)

    def solve(*_args, cancel_requested):
        if fault == 'stop':
            h.node.stop_requested = True
        elif fault == 'epoch':
            h.node.localization_epoch = ('s', 2)
        elif fault == 'session':
            h.node.latest['control']['session_id'] = 'different'
        elif fault == 'moving':
            h.node.latest['control']['root_speed_mps'] = 0.02
        elif fault == 'pose':
            h.node.latest['odom'].pose.pose.position.x = 0.01
        elif fault == 'control_stale':
            h.node.received['control'] = 99.0
        else:
            h.node.received['odom'] = 99.0
        if sdk_checks_cancel:
            cancel_requested()
        return SimpleNamespace(side=SimpleNamespace(value='right'))

    monkeypatch.setattr(module, 'plan_grasp', solve)
    with pytest.raises((RuntimeError, InterruptedError)):
        h.check_pose(np.zeros(3))


def test_main_thread_rechecks_stationary_feedback_after_the_worker_finishes(monkeypatch):
    h = helper()
    monkeypatch.setattr(module.time, 'monotonic', lambda: 100.0)
    pumps = []

    def pump():
        pumps.append(True)
        if len(pumps) == 2:
            h.node.latest['control']['root_speed_mps'] = 0.02

    h.pump_feedback = pump
    h.node.wait = lambda *_args: None
    with pytest.raises(RuntimeError, match='未保持原物理停稳'):
        h.readonly(lambda: 'SDK IK proof')
    assert len(pumps) == 2


@pytest.mark.parametrize('target', list(module.TABLE_HEADINGS))
@pytest.mark.parametrize('offset', [-0.087, 0.087, -2 * math.pi, 2 * math.pi])
def test_grasp_table_facing_accepts_only_the_table_normal_and_wrapped_equivalents(target, offset):
    module.require_table_facing(target, module.TABLE_HEADINGS[target] + offset)


@pytest.mark.parametrize('target', list(module.TABLE_HEADINGS))
@pytest.mark.parametrize('offset', [-0.088, 0.088, math.pi / 4, math.nan, math.inf])
def test_oblique_or_invalid_grasp_orientation_is_rejected_even_when_sdk_could_reach(target, offset):
    with pytest.raises(RuntimeError, match='禁止抓取'):
        module.require_table_facing(target, module.TABLE_HEADINGS[target] + offset)


@pytest.mark.parametrize('target', list(module.TABLE_CENTERS))
def test_detector_table_admission_uses_visual_point_and_rejects_other_tables(target):
    center = module.TABLE_CENTERS[target]
    module.require_detection_on_table(target, [center[0] + 0.30, center[1], 0.8])
    others = [c for c in module.TABLE_CENTERS.values() if c != center]
    for other in others:
        with pytest.raises(RuntimeError, match='视觉目标不在所选桌面'):
            module.require_detection_on_table(target, [*other, 0.8])
    with pytest.raises(RuntimeError, match='视觉目标不在所选桌面'):
        module.require_detection_on_table(target, [math.nan, center[1], 0.8])


def test_medicine_bottle_cannot_use_the_observed_milk_false_detection():
    with pytest.raises(RuntimeError, match='视觉目标不在所选桌面'):
        module.require_detection_on_table('medicinebottle', [1.31855, -1.74198, 0.81097])


@pytest.mark.parametrize('target', list(module.TABLE_HEADINGS))
@pytest.mark.parametrize('failure', [None, 'heading', 'sdk', 'vision', 'stale'])
def test_direct_table_admission_never_adds_another_navigation_or_arm_stage(target, failure):
    h = helper()
    h.node.latest['competition']['episode_id'] = h.episode
    heading = module.TABLE_HEADINGS[target] + (0.20 if failure == 'heading' else 0.0)
    pose = h.node.latest['odom'].pose.pose
    pose.orientation.z, pose.orientation.w = math.sin(heading / 2), math.cos(heading / 2)
    h.reference_pose = np.array([pose.position.x, pose.position.y, heading])
    h.node.nav = Mock(side_effect=AssertionError('no post-navigation aiming or translation'))
    h.node.arm = Mock(side_effect=AssertionError('no arms before admission'))
    h.pump_feedback = Mock()
    h.wait_for_feedback = Mock()
    h.guard = Mock(side_effect=RuntimeError('stale feedback') if failure == 'stale' else None)
    h.acquire = Mock(side_effect=RuntimeError('vision rejected') if failure == 'vision' else None)
    h.readonly = lambda operation, *args, **_options: operation(*args)
    h.check_pose = Mock(
        side_effect=RuntimeError('SDK unreachable') if failure == 'sdk' else None,
        return_value={'side': 'right'},
    )
    h.record = Mock()
    if failure:
        with pytest.raises(RuntimeError):
            h.admit_at_table(target)
        assert not hasattr(h.node, 'parking_pose')
    else:
        h.admit_at_table(target)
        h.acquire.assert_called_once_with(target)
        h.check_pose.assert_called_once()
        assert h.node.parking_pose == tuple(h.reference_pose)
        assert h.record.call_args.kwargs['direct_table_navigation']
    if failure in ('heading', 'stale'):
        h.acquire.assert_not_called()
    h.node.nav.assert_not_called()
    h.node.arm.assert_not_called()


def test_table_admission_refreshes_vision_after_pause_without_repeating_navigation():
    h = helper()
    h.node.latest['competition']['episode_id'] = h.episode
    h.node.nav = Mock()
    h.pump_feedback = h.wait_for_feedback = h.guard = Mock()
    h.acquire = Mock()
    h.readonly = Mock(side_effect=[module.PlanningPaused('paused'), {'side': 'right'}])
    h.record = Mock()
    h.admit_at_table('milk')
    assert h.acquire.call_count == 2
    h.node.nav.assert_not_called()
    assert h.node.parking_pose == tuple(h.reference_pose)


@pytest.mark.parametrize('target', list(module.TABLE_HEADINGS))
def test_near_body_rejection_backs_away_from_table_then_refreshes_sdk_admission(target):
    from eldercare_delivery.msg import NavigationGoal

    h = helper()
    h.node.latest['competition'].update(episode_id=h.episode, elapsed_sec=10.0)
    yaw = module.TABLE_HEADINGS[target]
    pose = h.node.latest['odom'].pose.pose
    pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    h.reference_pose = np.array([0.0, 0.0, yaw])
    h.map_base = pin.SE3(pin.rpy.rpyToMatrix(0.0, 0.0, yaw), np.zeros(3))
    x = 0.313138955 if target == 'medicinebottle' else 0.333138955
    h.world_target = h.map_base * np.array([x, -0.298847648, 0.183035772])
    h.pump_feedback = h.wait_for_feedback = h.guard = Mock()
    h.acquire = Mock()
    h.readonly = lambda operation, *args, **_options: operation(*args)
    h.check_pose = Mock(
        side_effect=[
            RuntimeError('抓取点太靠近躯干，无法保留安全接近距离'),
            {'side': 'right'},
            {'side': 'right'},
        ]
    )
    h.node.arm = Mock(side_effect=AssertionError('no arms before SDK admission'))

    def move(goal, mode):
        assert mode == NavigationGoal.GRASP_ADJUST
        # Candidate SDK proof must precede any movement.
        assert h.check_pose.call_count == 2 and h.acquire.call_count == 1
        h.reference_pose = np.array(goal)

    h.node.nav = Mock(side_effect=move)
    h.record = Mock()
    h.admit_at_table(target)
    goal, _ = h.node.nav.call_args.args
    assert goal == pytest.approx((-0.046861045 * math.cos(yaw), -0.046861045 * math.sin(yaw), yaw))
    assert h.acquire.call_count == 2 and h.check_pose.call_count == 3
    assert h.node.parking_pose == tuple(h.reference_pose)
    assert h.record.call_args.kwargs['attempt'] == 1
    h.node.arm.assert_not_called()


@pytest.mark.parametrize('candidate_failure', [False, True])
def test_near_body_recovery_stops_on_retry_budget_or_unreachable_candidate(candidate_failure):
    h = helper()
    h.node.latest['competition'].update(episode_id=h.episode, elapsed_sec=10.0)
    h.settings['final_adjust_max_attempts'] = 1
    h.pump_feedback = h.wait_for_feedback = h.guard = Mock()
    h.acquire = Mock()
    h.world_target = np.array([0.333138955, -0.298847648, 0.183035772])
    h.readonly = lambda operation, *args, **_options: operation(*args)
    near = RuntimeError('抓取点太靠近躯干，无法保留安全接近距离')
    h.check_pose = Mock(
        side_effect=[near, RuntimeError('candidate IK failed')]
        if candidate_failure
        else [near, {'side': 'right'}, near]
    )
    h.node.nav = Mock()
    h.record = Mock()
    with pytest.raises(
        RuntimeError, match='candidate IK failed' if candidate_failure else '太靠近'
    ):
        h.admit_at_table('milk')
    assert h.node.nav.call_count == (0 if candidate_failure else 1)
    assert not hasattr(h.node, 'parking_pose')
