import importlib
import math
from types import SimpleNamespace

import pytest


MODULE = importlib.import_module('eldercare_delivery.safety.stability')


def stopped_control(**changes):
    return dict(
        episode_id=7,
        standing=True,
        owner='',
        root_speed_mps=0.0,
        root_angular_speed_radps=0.0,
        **changes,
    )


def test_stop_confirmation_requires_a_full_second_of_new_physical_samples():
    observation = MODULE.PhysicalStopObservation()
    observation.observe(0.0, stopped_control())
    assert not observation.confirmed(1.0)
    for stamp in (0.25, 0.5, 0.75, 1.0):
        observation.observe(stamp, stopped_control())
    assert observation.confirmed(1.0)
    assert observation.confirmed(1.499)
    assert not observation.confirmed(1.5)
    assert not observation.confirmed(0.9)


@pytest.mark.parametrize(
    'changes',
    [
        {'standing': False, 'state': 'failed'},
        {'owner': 'native'},
        {'root_speed_mps': 0.02},
        {'root_angular_speed_radps': 0.05},
        {'root_speed_mps': math.nan},
        {'episode_id': 8},
        {'episode_id': True},
    ],
)
def test_invalid_motion_or_episode_revokes_previously_confirmed_stop(changes):
    observation = MODULE.PhysicalStopObservation()
    for stamp in (0.0, 0.25, 0.5, 0.75, 1.0):
        observation.observe(stamp, stopped_control())
    observation.observe(1.1, dict(stopped_control(), **changes))
    assert not observation.confirmed(1.1)


@pytest.mark.parametrize('stamp', [1.0, 0.9, 1.501, math.nan, math.inf])
def test_bad_sample_timing_cannot_extend_a_confirmed_stop(stamp):
    observation = MODULE.PhysicalStopObservation()
    for moment in (0.0, 0.25, 0.5, 0.75, 1.0):
        observation.observe(moment, stopped_control())
    observation.observe(stamp, stopped_control())
    assert not observation.confirmed(1.5 if stamp == 1.0 else stamp)


def failed_control(**changes):
    return dict(
        stopped_control(), state='failed', hardware_ready=True, root_tilt_deg=120.0, **changes
    )


def test_failed_tilted_robot_can_confirm_reset_stop_without_becoming_ready():
    control = dict(failed_control(), standing=False)
    assert not MODULE.control_is_stopped(control)
    observation = MODULE.PhysicalStopObservation(MODULE.failed_control_is_stationary)
    for stamp in (0.0, 0.25, 0.5, 0.75, 1.0):
        observation.observe(stamp, control)
    assert observation.confirmed(1.0)
    assert not observation.confirmed(1.5), 'Cached failed feedback cannot authorize a reset'


@pytest.mark.parametrize(
    'changes',
    [
        {'state': 'running'},
        {'hardware_ready': False},
        {'owner': 'native'},
        {'root_speed_mps': 0.02},
        {'root_speed_mps': -0.01},
        {'root_angular_speed_radps': 0.05},
        {'root_angular_speed_radps': math.nan},
        {'root_tilt_deg': math.inf},
        {'root_tilt_deg': -1.0},
        {'root_tilt_deg': 181.0},
        {'root_tilt_deg': True},
        {'episode_id': True},
    ],
)
def test_unsafe_failed_feedback_revokes_reset_stop_confirmation(changes):
    observation = MODULE.PhysicalStopObservation(MODULE.failed_control_is_stationary)
    for stamp in (0.0, 0.25, 0.5, 0.75, 1.0):
        observation.observe(stamp, failed_control())
    observation.observe(1.1, dict(failed_control(), **changes))
    assert not observation.confirmed(1.1)


@pytest.mark.parametrize(
    'changes,stamp',
    [
        ({'episode_id': 8}, 1.1),
        ({}, 1.501),
        ({}, 0.9),
    ],
)
def test_failed_reset_stop_restarts_after_epoch_change_or_sample_gap(changes, stamp):
    observation = MODULE.PhysicalStopObservation(MODULE.failed_control_is_stationary)
    for moment in (0.0, 0.25, 0.5, 0.75, 1.0):
        observation.observe(moment, failed_control())
    observation.observe(stamp, dict(failed_control(), **changes))
    assert not observation.confirmed(stamp)


def metrics():
    return dict(
        target_lifted=True,
        release_commanded=True,
        delivery_supported=True,
        target_held=False,
        target_jaw_contact=False,
        delivery_actuation_settled=True,
        target_displaced_for_delivery=True,
        delivery_distance_m=0.012,
        target_speed_mps=0.0,
        target_angular_speed_radps=0.0,
    )


def competition(state='running', episode=7):
    return dict(episode_id=episode, state=state, judge_metrics=metrics())


def bench():
    return dict(
        episode_id=7,
        pose_revision=0,
        requested_pose=[],
        root_immovable=False,
        root_torque_assist_enabled=False,
        kinematic_base_enabled=False,
    )


def feed(observation, end):
    for index in range(int(end * 10) + 1):
        observation.observe(index / 10.0, competition())


def test_first_valid_release_sample_completes_without_a_timed_window():
    observation = MODULE.ReleaseObservation(7)
    assert observation.observe(0.0, competition())
    assert observation.summary()['completed_at'] == 0.0
    assert observation.summary()['observed_seconds'] == 0.0


def test_ready_and_held_samples_cannot_replace_actual_release_confirmation():
    observation = MODULE.ReleaseObservation(7)
    assert not observation.observe(-100.0, competition(state='ready'))
    held = competition()
    held['judge_metrics']['target_held'] = True
    assert not observation.observe(-50.0, held)
    assert observation.observe(0.0, competition())
    assert observation.summary()['observed_seconds'] == 0.0


def test_ready_after_release_is_a_reset_not_a_valid_sample():
    observation = MODULE.ReleaseObservation(7)
    observation.observe(0.0, competition())
    with pytest.raises(MODULE.StabilityError, match='simulator state'):
        observation.observe(0.1, competition(state='ready'))


@pytest.mark.parametrize('stamp', [0.1, 3.0, 12.970, 13.1])
def test_release_confirmation_does_not_depend_on_the_previous_duration_thresholds(stamp):
    observation = MODULE.ReleaseObservation(7)
    assert observation.observe(stamp, competition())
    assert observation.summary()['completed_at'] == stamp
    assert observation.summary()['observed_seconds'] == 0.0


def test_held_object_waits_for_actual_release_but_adds_no_delay_after_it():
    observation = MODULE.ReleaseObservation(7)
    held = competition()
    held['judge_metrics']['target_held'] = True
    for index in range(131):
        assert not observation.observe(index / 10.0, held)
    with pytest.raises(MODULE.StabilityError, match='incomplete'):
        observation.summary()
    assert observation.observe(14.0, competition())
    assert observation.summary()['completed_at'] == 14.0
    assert observation.summary()['observed_seconds'] == 0.0


@pytest.mark.parametrize('episode', [True, 1.0])
def test_boolean_or_float_episode_cannot_masquerade_as_integer_one(episode):
    with pytest.raises(MODULE.StabilityError, match='episode'):
        MODULE.ReleaseObservation(1).observe(0.0, competition(episode=episode))


@pytest.mark.parametrize('field', list(metrics()))
def test_missing_release_evidence_never_passes(field):
    sample = competition()
    del sample['judge_metrics'][field]
    with pytest.raises(MODULE.StabilityError, match=field):
        MODULE.ReleaseObservation(7).observe(0.0, sample)


@pytest.mark.parametrize(
    'field,value',
    [
        ('target_held', True),
        ('target_jaw_contact', True),
        ('delivery_supported', False),
        ('delivery_actuation_settled', False),
        ('release_commanded', False),
        ('target_displaced_for_delivery', False),
        ('delivery_distance_m', 0.1),
        ('target_speed_mps', 0.101),
        ('target_angular_speed_radps', 0.201),
        ('target_speed_mps', math.nan),
        ('delivery_distance_m', math.inf),
        ('delivery_distance_m', -0.01),
        ('target_speed_mps', True),
    ],
)
def test_real_terminal_instability_is_not_hidden_by_timing(field, value):
    observation = MODULE.ReleaseObservation(7)
    feed(observation, 2.0)
    sample = competition()
    sample['judge_metrics'][field] = value
    with pytest.raises(MODULE.StabilityError, match=field):
        observation.observe(2.1, sample)


@pytest.mark.parametrize('stamp', [0.0, -0.1, math.nan, math.inf])
def test_duplicate_out_of_order_or_invalid_sample_is_rejected(stamp):
    observation = MODULE.ReleaseObservation(7)
    observation.observe(0.0, competition())
    with pytest.raises(MODULE.StabilityError, match='timestamp|order'):
        observation.observe(stamp, competition())


def test_gap_beyond_existing_half_second_boundary_fails():
    observation = MODULE.ReleaseObservation(7)
    observation.observe(0.0, competition())
    with pytest.raises(MODULE.StabilityError, match='sample gap'):
        observation.observe(0.501, competition())


def test_old_episode_is_rejected():
    with pytest.raises(MODULE.StabilityError, match='episode'):
        MODULE.ReleaseObservation(7).observe(0.0, competition(episode=6))


@pytest.mark.parametrize('state', ['finished', 'paused', 'failed', 'stopped'])
def test_terminal_labels_cannot_replace_live_release_physics(state):
    observation = MODULE.ReleaseObservation(7)
    observation.observe(0.0, competition())
    with pytest.raises(MODULE.StabilityError, match='simulator state'):
        observation.observe(0.1, competition(state=state))


@pytest.mark.parametrize('field', list(bench()))
def test_missing_unassisted_physics_evidence_fails(field):
    sample = bench()
    del sample[field]
    with pytest.raises(MODULE.StabilityError):
        MODULE.validate_bench(sample, 7)


@pytest.mark.parametrize(
    'field', ['root_immovable', 'root_torque_assist_enabled', 'kinematic_base_enabled']
)
def test_assisted_physics_fails(field):
    sample = bench()
    sample[field] = True
    with pytest.raises(MODULE.StabilityError, match=field):
        MODULE.validate_bench(sample, 7)


def test_wait_helper_uses_new_samples_instead_of_polling_cached_state(monkeypatch):
    clock = [0.0]
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: clock[0])
    node = SimpleNamespace(
        latest=dict(
            competition=competition(), bench=bench(), control=stopped_control(state='running')
        ),
        received=dict(competition=0.0, bench=0.0, control=0.0),
    )

    def wait(predicate, description, timeout):
        assert not predicate(), 'The cached pre-check sample cannot authorize completion'
        clock[0] = 0.1
        node.received.update(competition=0.1, bench=0.1, control=0.1)
        assert predicate(), 'The first valid new sample must complete immediately'

    node.wait = wait
    assert MODULE.wait_for_release_observation(node)['completed_at'] == 0.1


@pytest.mark.parametrize('channel', ['competition', 'bench', 'control'])
def test_wait_helper_fails_when_player_heartbeat_is_lost(monkeypatch, channel):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 2.0)
    node = SimpleNamespace(
        latest=dict(
            competition=competition(), bench=bench(), control=stopped_control(state='running')
        ),
        received=dict(competition=2.0, bench=2.0, control=2.0),
    )
    node.received[channel] = 0.9
    node.wait = lambda predicate, *arguments: predicate()
    with pytest.raises(MODULE.StabilityError, match=channel + ' heartbeat'):
        MODULE.wait_for_release_observation(node)


def test_audit_reconstructs_physics_before_unity_completes_the_episode():
    records = []
    for index in range(131):
        stamp = index / 10.0
        records.extend(
            [
                dict(topic='bench', wall=stamp, value=bench()),
                dict(topic='control', wall=stamp, value=stopped_control(state='running')),
                dict(topic='competition', wall=stamp, value=competition()),
            ]
        )
    terminal = competition(state='stopped')
    terminal['delivery_completed'] = True
    terminal['navigation_metrics'] = {'collision_count': 0}
    result = dict(
        passed=True,
        full_task_evaluated=True,
        grasp_action=dict(status=4, success=True),
        competition=terminal,
        release_observation=dict(first_released_at=13.0, completed_at=13.0),
    )
    records.append(dict(topic='competition', wall=13.1, value=terminal))
    assert MODULE.audit_release_records(result, records)['observed_seconds'] == 0.0
    records = [
        record
        for record in records
        if not (record['topic'] == 'competition' and record['wall'] == 13.0)
    ]
    with pytest.raises(MODULE.StabilityError, match='incomplete'):
        MODULE.audit_release_records(result, records)


def test_local_completion_can_supply_the_first_fresh_release_sample():
    sample = competition(state='stopped')
    sample['delivery_completed'] = True
    assert MODULE.ReleaseObservation(7).observe(0.1, sample)


@pytest.mark.parametrize(
    'field,value',
    [
        ('target_held', True),
        ('target_jaw_contact', True),
        ('delivery_supported', False),
        ('delivery_actuation_settled', False),
        ('target_speed_mps', 0.2),
    ],
)
def test_local_completion_flag_cannot_bypass_physical_release_validation(field, value):
    sample = competition(state='stopped')
    sample['delivery_completed'] = True
    sample['judge_metrics'][field] = value
    assert not MODULE.ReleaseObservation(7).observe(0.1, sample)


def test_completion_context_waits_for_matching_terminal_feedback():
    control = stopped_control(state='stopped')
    latest = dict(competition=competition(), bench=bench(), control=control)
    received = dict(competition=0.0, bench=0.0, control=0.0)
    assert not MODULE.release_context_stopped(latest, received, 7, 0.0)
    latest['competition'].update(state='stopped', delivery_completed=True)
    assert MODULE.release_context_stopped(latest, received, 7, 0.0)


@pytest.mark.parametrize(
    'control_changes',
    [{'owner': 'native'}, {'root_speed_mps': 0.1}, {'state': 'paused'}, {'episode_id': 8}],
)
def test_release_context_rejects_owned_moving_paused_or_foreign_control(control_changes):
    control = dict(stopped_control(state='running'), **control_changes)
    latest = dict(competition=competition(), bench=bench(), control=control)
    received = dict(competition=0.0, bench=0.0, control=0.0)
    with pytest.raises(MODULE.StabilityError):
        MODULE.require(
            MODULE.release_context_stopped(latest, received, 7, 0.0),
            'stopped control',
            control,
            'stopped',
        )


def test_release_context_requires_control_heartbeat_for_offline_and_live_checks():
    with pytest.raises(MODULE.StabilityError, match='control heartbeat'):
        MODULE.release_context_stopped(
            dict(competition=competition(), bench=bench()), dict(competition=0.0, bench=0.0), 7, 0.0
        )
