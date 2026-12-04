from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from eldercare_delivery.workflow import claw_hold as MODULE


def node():
    return SimpleNamespace(
        latest={
            'competition': {'episode_id': 7},
            'claw_servo': {
                'episode_id': 7,
                'stamp_sec': 100,
                'stamp_nanosec': 0,
                'right': {'enabled': True, 'holding': True, 'ready': True, 'fault': False},
            },
        },
        received={'claw_servo': 99.95},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100_000_000_000)),
    )


def test_claw_hold_accepts_only_fresh_same_episode_ready_measurement(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    state = node()
    assert MODULE.claw_hold_ready(state)
    state.latest['claw_servo']['right']['ready'] = False
    assert not MODULE.claw_hold_ready(state)


@pytest.mark.parametrize(
    'fault', ['old_receipt', 'old_measurement', 'future', 'episode', 'missing']
)
def test_old_or_wrong_episode_claw_feedback_cannot_enable_loaded_motion(monkeypatch, fault):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    state = node()
    if fault == 'old_receipt':
        state.received['claw_servo'] = 98.5
    elif fault == 'old_measurement':
        state.latest['claw_servo']['stamp_sec'] = 98
    elif fault == 'future':
        state.latest['claw_servo']['stamp_sec'] = 101
    elif fault == 'episode':
        state.latest['claw_servo']['episode_id'] = 6
    else:
        state.latest.pop('claw_servo')
    with pytest.raises(RuntimeError, match='fresh per-jaw'):
        MODULE.claw_hold_ready(state)


def test_contact_fault_stops_loaded_motion_even_when_old_ready_flag_is_true(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    state = node()
    state.latest['claw_servo']['right'].update(fault=True, mode='fault')
    with pytest.raises(RuntimeError, match='contact hold unstable'):
        MODULE.claw_hold_ready(state)


def test_in_flight_grasp_ignores_transient_servo_gaps_but_keeps_contact_faults(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    state = node()
    state.received['claw_servo'] = 98.5
    assert MODULE.abort_grasp_on_claw_fault(state) is False
    state.received['claw_servo'] = 99.95
    state.latest['claw_servo']['right'].update(fault=True, mode='fault')
    with pytest.raises(RuntimeError, match='contact hold unstable'):
        MODULE.abort_grasp_on_claw_fault(state)


def test_no_fault_is_insufficient_when_holding_never_established(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    state = node()
    state.latest['claw_servo']['right'].update(holding=False, ready=False, mode='following')
    with pytest.raises(RuntimeError, match='not established'):
        MODULE.require_claw_hold(state)


def test_established_dynamic_hold_does_not_require_jaws_to_remain_settled(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    state = node()
    state.latest['claw_servo']['right']['ready'] = False
    MODULE.require_claw_hold(state)


def test_already_ready_grip_passes_without_an_extra_settling_delay(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    state = node()
    state.healthy = lambda: True
    state.wait = Mock(side_effect=lambda predicate, *_args: predicate())
    MODULE.wait_for_claw_hold(state)
    assert state.wait.call_count == 1


def test_established_hold_passes_without_waiting_for_a_static_ready_window(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    state = node()
    state.latest['claw_servo']['right']['ready'] = False
    state.healthy = lambda: True

    # The independent hold must have engaged, but small jaw movement is allowed.
    def wait(predicate, *_args):
        assert predicate()

    state.wait = wait
    MODULE.wait_for_claw_hold(state)


def test_explicit_baseline_mode_is_visible_and_does_not_require_contact_hold(monkeypatch):
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    state = node()
    state.latest['claw_servo']['right'] = {'enabled': False}
    assert MODULE.claw_hold_ready(state)


def test_carry_contact_fault_prevents_any_new_arm_or_hand_command(monkeypatch):
    from eldercare_delivery.workflow.carry import CarryStabilizer

    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: 100.0)
    state = node()
    state.healthy = lambda: True
    state.received['odom'] = 99.95
    state.latest['claw_servo']['right'].update(fault=True, mode='fault')
    carry = object.__new__(CarryStabilizer)
    carry.node = state
    carry.publisher = Mock()
    with pytest.raises(RuntimeError, match='contact hold unstable'):
        carry.update()
    carry.publisher.publish.assert_not_called()
