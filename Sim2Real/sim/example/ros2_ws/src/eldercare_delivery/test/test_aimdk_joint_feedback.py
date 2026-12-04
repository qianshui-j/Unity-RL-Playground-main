"""Exercise direct AimDK state input without a sensor_msgs joint-state bridge."""

import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import rclpy
from aimdk_msgs.msg import (
    DomainErrorState,
    HandState,
    HandStateArray,
    HandType,
    JointState,
    JointStateArray,
)
from rclpy.time import Time


def valid_groups(stamp=99.9):
    from eldercare_delivery.runtime.joint_feedback import JOINT_GROUPS

    groups = {}
    for group, names in JOINT_GROUPS.items():
        message = JointStateArray(
            joints=[
                JointState(name=name, position=0.01 * index) for index, name in enumerate(names)
            ]
        )
        message.header.meas_stamp = Time(seconds=stamp).to_msg()
        groups[group] = message
    return groups


def test_runtime_subscribes_directly_to_aimdk_groups_without_joint_states_or_polling():
    from eldercare_delivery.runtime.observation import SensorState
    from eldercare_delivery.runtime.joint_feedback import JOINT_STATE_TOPICS

    rclpy.init()
    node = SensorState(use_bench_time=True)
    try:
        assert node.get_parameter('use_sim_time').value is True
        assert '/joint_states' not in [
            subscription.topic_name for subscription in node.subscriptions
        ]
        assert set(JOINT_STATE_TOPICS.values()) <= {
            subscription.topic_name for subscription in node.subscriptions
        }
        assert not any(
            client.srv_name == '/aimdk_5Fmsgs/srv/GetAllJointState' for client in node.clients
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_official_state_groups_keep_all_31_named_physical_measurements():
    from eldercare_delivery.runtime.joint_feedback import joint_positions

    reply = valid_groups()
    values = joint_positions(reply)
    assert len(values) == 31
    assert values['right_wrist_roll_joint'] == reply['arm_joints'].joints[-1].position
    assert values['waist_pitch_joint'] == reply['waist_joints'].joints[1].position
    assert not any('picker' in name or 'gripper' in name for name in values)


@pytest.mark.parametrize(
    'fault', ['response', 'missing', 'duplicate', 'faultcode', 'nan', 'arm_name']
)
def test_invalid_standard_joint_feedback_is_rejected(fault):
    from eldercare_delivery.runtime.joint_feedback import joint_positions

    reply = valid_groups()
    if fault == 'response':
        reply['arm_joints'].state.value = DomainErrorState.DISCONNECT
    elif fault == 'missing':
        reply['leg_joints'].joints = reply['leg_joints'].joints[:-1]
    elif fault == 'duplicate':
        reply['head_joints'].joints[0].name = reply['arm_joints'].joints[0].name
    elif fault == 'faultcode':
        reply['arm_joints'].joints[0].error_code = 1
    elif fault == 'nan':
        reply['waist_joints'].joints[0].position = math.nan
    else:
        reply['arm_joints'].joints[0].name = 'invented_joint'
    with pytest.raises(ValueError):
        joint_positions(reply)


def test_claw_feedback_is_read_as_normalized_opening_without_inventing_jaw_angles():
    from eldercare_delivery.runtime.joint_feedback import hand_openings

    message = HandStateArray(
        left_hand_type=HandType(value=HandType.CLAW),
        right_hand_type=HandType(value=HandType.CLAW),
        left_hands=[HandState(name='claw', position=0.2)],
        right_hands=[HandState(name='claw', position=0.7)],
    )
    assert hand_openings(message) == [0.2, 0.7]
    message.right_hands[0].faultcode = 1
    with pytest.raises(ValueError):
        hand_openings(message)


def feedback_node():
    from eldercare_delivery.runtime.observation import SensorState
    from eldercare_delivery.runtime.joint_feedback import JointFeedback

    node = object.__new__(SensorState)
    node.latest = {}
    node.received = {}
    node.localization_epoch = ('current', 2)
    node.joint_feedback_error = None
    node.joint_feedback = JointFeedback()
    node.deferred_joint_states = {}
    node.deferred_joint_floor = {}
    node.joint_sample_receipts = {}
    node.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=100.0))
    node.get_logger = Mock(return_value=Mock())
    return node


def test_coherent_state_sample_preserves_original_aimdk_messages_without_a_shim():
    node = feedback_node()
    groups = valid_groups()
    for group, message in groups.items():
        node.receive_joint_states(group, message)
    assert node.latest['joints']['arm_joints'] is groups['arm_joints']
    assert (
        node.measured_joint_positions()['right_wrist_roll_joint']
        == groups['arm_joints'].joints[-1].position
    )


@pytest.mark.parametrize('stamp', [99.4, 100.1])
def test_stale_or_future_measurements_cannot_be_relabelled_as_fresh_feedback(stamp):
    node = feedback_node()
    for group, message in valid_groups(stamp).items():
        node.receive_joint_states(group, message)
    assert 'joints' not in node.latest and 'joints' not in node.received


def test_joint_fault_revokes_cached_feedback_and_old_valid_samples_cannot_restore_it():
    node = feedback_node()
    for group, message in valid_groups().items():
        node.receive_joint_states(group, message)
    bad = valid_groups(100.0)['arm_joints']
    bad.joints[0].error_code = 1
    node.receive_joint_states('arm_joints', bad)
    for group, message in valid_groups().items():
        node.receive_joint_states(group, message)
    assert 'joints' not in node.latest and 'joints' not in node.received
    assert node.joint_feedback_error


def test_repeated_publications_of_one_measurement_do_not_refresh_its_receipt_time():
    node = feedback_node()
    for group, message in valid_groups().items():
        node.receive_joint_states(group, message)
    received = node.received['joints']
    snapshot = node.latest['joints']
    for group, message in valid_groups().items():
        node.receive_joint_states(group, message)
    assert node.received['joints'] == received and node.latest['joints'] is snapshot


def test_mixed_measurement_times_do_not_form_a_false_whole_body_sample():
    from eldercare_delivery.runtime.joint_feedback import JointFeedback

    feedback = JointFeedback()
    groups = valid_groups()
    arm = valid_groups(99.91)['arm_joints']
    for group, message in groups.items():
        assert (
            feedback.receive(group, arm if group == 'arm_joints' else message, 100 * 10**9) is None
        )
    complete = feedback.receive('arm_joints', groups['arm_joints'], 100 * 10**9)
    assert set(complete) == set(groups)


def test_epoch_reset_rejects_previous_measurements_and_bounds_partial_sample_storage():
    from eldercare_delivery.runtime.joint_feedback import JointFeedback

    feedback = JointFeedback()
    feedback.clear(100 * 10**9)
    for group, message in valid_groups().items():
        assert feedback.receive(group, message, 100 * 10**9) is None
    for index in range(50):
        message = valid_groups(100.001 + index * 0.001)['arm_joints']
        assert feedback.receive('arm_joints', message, 100.1 * 10**9) is None
    assert len(feedback.pending) == 32


def test_new_epoch_can_wait_for_the_first_actual_hand_sample():
    from eldercare_delivery.runtime.joint_feedback import JointFeedbackUnavailable

    node = feedback_node()
    measured = [0.2, 0.3]
    node.measured_hand_openings = Mock(
        side_effect=[JointFeedbackUnavailable('hand feedback rebuilding'), measured]
    )

    def wait(predicate, *_args):
        assert not predicate()
        assert predicate()

    node.wait = wait
    assert node.wait_for_hand_openings('hand recovery') == measured


def test_valid_hand_feedback_returns_without_any_mandatory_wait():
    node = feedback_node()
    measured = [0.2, 0.3]
    node.measured_hand_openings = lambda: measured
    node.wait = (
        lambda predicate, *_args: pytest.fail('valid hand sample rejected')
        if not predicate()
        else None
    )
    assert node.wait_for_hand_openings('current hands') == measured


def test_invalid_hand_feedback_is_not_hidden_as_a_transient_gap():
    node = feedback_node()
    node.measured_hand_openings = Mock(side_effect=ValueError('invalid hand opening'))
    node.wait = lambda predicate, *_args: predicate()
    with pytest.raises(ValueError, match='invalid hand opening'):
        node.wait_for_hand_openings('invalid hands')


def test_arm_control_uses_fresh_arm_feedback_without_waiting_for_other_groups():
    node = feedback_node()
    arm = valid_groups()['arm_joints']
    node.receive_joint_states('arm_joints', arm)
    assert len(node.measured_arm_positions()) == 14
    assert node.measured_arm_positions()['right_wrist_roll_joint'] == arm.joints[-1].position
    with pytest.raises(RuntimeError, match='joint feedback is stale'):
        node.measured_joint_positions()


def test_arm_feedback_fault_revokes_the_arm_and_duplicate_cannot_restore_it():
    node = feedback_node()
    arm = valid_groups()['arm_joints']
    node.receive_joint_states('arm_joints', arm)
    bad = valid_groups(100.0)['arm_joints']
    bad.joints[0].error_code = 1
    node.receive_joint_states('arm_joints', bad)
    node.receive_joint_states('arm_joints', arm)
    node.receive_joint_states('arm_joints', valid_groups(100.0)['arm_joints'])
    with pytest.raises(RuntimeError, match='arm feedback is stale'):
        node.measured_arm_positions()


@pytest.mark.parametrize('expired', ['receipt', 'measurement'])
def test_arm_feedback_requires_fresh_receipt_and_actual_measurement(expired):
    node = feedback_node()
    node.receive_joint_states('arm_joints', valid_groups()['arm_joints'])
    if expired == 'receipt':
        node.received['arm_joints'] -= 1.0
    else:
        node.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=101.0))
    with pytest.raises(RuntimeError, match='arm .* is stale'):
        node.measured_arm_positions()


def test_arm_entry_processes_fresh_feedback_after_blocking_planning():
    node = feedback_node()
    node.receive_joint_states('arm_joints', valid_groups(99.8)['arm_joints'])
    node.received['arm_joints'] -= 1.0

    def wait(predicate, *_args):
        assert not predicate()
        node.receive_joint_states('arm_joints', valid_groups()['arm_joints'])
        assert predicate()

    node.wait = wait
    assert len(node.wait_for_arm_positions('after planning')) == 14


def test_duplicate_arm_measurement_does_not_refresh_receipt_and_epoch_clears_it():
    node = feedback_node()
    arm = valid_groups()['arm_joints']
    node.receive_joint_states('arm_joints', arm)
    received = node.received['arm_joints']
    node.receive_joint_states('arm_joints', arm)
    assert node.received['arm_joints'] == received
    node.joint_feedback.clear(100 * 10**9)
    assert not node.joint_feedback.receive_group('arm_joints', arm, 100 * 10**9)
    assert not node.joint_feedback.groups


def test_grasp_entry_cannot_send_arm_motion_until_new_valid_arm_feedback_arrives():
    from eldercare_delivery.workflow.delivery import Delivery
    from x2_arm.config import ARM_POS_ORDER

    node = feedback_node()
    node.command = SimpleNamespace(execute_arm=Mock())
    node.healthy = lambda: True
    node.receive_joint_states('arm_joints', valid_groups(99.8)['arm_joints'])
    node.received['arm_joints'] -= 1.0
    fresh = valid_groups()['arm_joints']

    def wait(predicate, *_args):
        assert not predicate()
        node.command.execute_arm.assert_not_called()
        node.receive_joint_states('arm_joints', fresh)
        assert predicate()

    node.wait = wait
    Delivery.arm(node, [0.0] * 14)
    measured = {state.name: state.position for state in fresh.joints}
    assert node.command.execute_arm.call_args.args[0] == [measured[name] for name in ARM_POS_ORDER]
    assert 'joints' not in node.latest


def test_localization_epoch_revokes_independent_arm_and_rejects_previous_sample():
    import json
    from std_msgs.msg import String

    node = feedback_node()
    node.rgbd_frames = {}
    node.tf = Mock()
    arm = valid_groups()['arm_joints']
    node.receive_joint_states('arm_joints', arm)
    node.receive_localization(
        String(data=json.dumps(dict(session_id='current', generation=3, state='waiting_for_pose')))
    )
    node.receive_joint_states('arm_joints', arm)
    assert 'arm_joints' not in node.latest and 'arm_joints' not in node.received
    assert not node.joint_feedback.groups


def test_configuration_retries_when_body_measurement_expires_while_hands_recover(monkeypatch):
    from eldercare_delivery.runtime import observation
    from eldercare_delivery.runtime.joint_feedback import (
        JointFeedbackUnavailable,
    )

    node = feedback_node()
    clock, receipt = [100.0], [1000.0]
    node.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=clock[0]))
    monkeypatch.setattr(observation.time, 'monotonic', lambda: receipt[0])
    for group, message in valid_groups().items():
        node.receive_joint_states(group, message)
    node.measured_joint_positions = Mock(
        side_effect=[
            {'waist_yaw_joint': 0.1},
            JointFeedbackUnavailable('measurement expired during TF recovery'),
            {'waist_yaw_joint': 0.1},
        ]
    )
    node.measured_hand_openings = Mock(
        side_effect=[JointFeedbackUnavailable('hand feedback gap'), [0.2, 0.3]]
    )

    def wait(predicate, *_args):
        assert not predicate()
        clock[0], receipt[0] = 100.5, 1000.6
        assert not predicate()
        for group, message in valid_groups(100.49).items():
            node.receive_joint_states(group, message)
        assert predicate()

    node.wait = wait
    positions, openings, stamp = node.wait_for_measured_configuration('Unity measurements')
    assert positions == dict(waist_yaw_joint=0.1)
    assert openings == [0.2, 0.3]
    assert stamp.nanoseconds == Time(seconds=100.49).nanoseconds
    assert node.measured_joint_positions.call_count == 3
    assert node.measured_hand_openings.call_count == 2


def test_configuration_does_not_retry_invalid_hand_feedback():
    node = feedback_node()
    for group, message in valid_groups().items():
        node.receive_joint_states(group, message)
    node.measured_hand_openings = Mock(side_effect=ValueError('invalid hand opening'))
    node.wait = lambda predicate, *_args: predicate()
    with pytest.raises(ValueError, match='invalid hand opening'):
        node.wait_for_measured_configuration('invalid Unity measurements')


def test_small_clock_lead_waits_for_original_measurement_time_and_keeps_actual_receipt(monkeypatch):
    from eldercare_delivery.runtime import observation

    node = feedback_node()
    now, receipt = [100.0], [1000.0]
    node.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=now[0]))
    monkeypatch.setattr(observation.time, 'monotonic', lambda: receipt[0])
    groups = valid_groups(100.1)
    for group, message in groups.items():
        node.receive_joint_states(group, message)
    assert 'joints' not in node.latest and 'arm_joints' not in node.latest
    receipt[0] = 1000.05
    for group, message in groups.items():
        node.receive_joint_states(group, message)
    node.release_deferred_joint_states()
    assert 'joints' not in node.latest
    now[0], receipt[0] = 100.11, 1000.11
    node.release_deferred_joint_states()
    assert len(node.measured_joint_positions()) == 31
    assert len(node.measured_arm_positions()) == 14
    assert node.received['joints'] == node.received['arm_joints'] == 1000.0
    assert node.latest['joints']['arm_joints'] is groups['arm_joints']
    assert not node.deferred_joint_states


def test_deferred_fault_cannot_be_hidden_by_healthy_duplicates():
    node = feedback_node()
    arm = valid_groups(100.1)['arm_joints']
    node.receive_joint_states('arm_joints', arm)
    bad = valid_groups(100.1)['arm_joints']
    bad.joints[0].error_code = 1
    node.receive_joint_states('arm_joints', bad)
    node.receive_joint_states('arm_joints', arm)
    node.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=100.2))
    node.release_deferred_joint_states()
    assert 'arm_joints' not in node.latest and node.joint_feedback_error


def test_deferred_samples_are_bounded_and_epoch_clears_previous_future_data():
    import json
    from std_msgs.msg import String

    node = feedback_node()
    for index in range(50):
        node.receive_joint_states('arm_joints', valid_groups(100.001 + index * 0.001)['arm_joints'])
    assert len(node.deferred_joint_states) == 32
    node.receive_joint_states('arm_joints', valid_groups(101.0)['arm_joints'])
    assert len(node.deferred_joint_states) == 32
    node.rgbd_frames, node.tf = {}, Mock()
    node.receive_localization(
        String(
            data=json.dumps(
                dict(
                    session_id='current',
                    generation=3,
                    state='waiting_for_pose',
                    generation_stamp_sec=100,
                    generation_stamp_nanosec=150000000,
                )
            )
        )
    )
    assert not node.deferred_joint_states
    node.receive_joint_states('arm_joints', valid_groups(100.1)['arm_joints'])
    assert not node.deferred_joint_states
    node.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=100.2))
    node.release_deferred_joint_states()
    assert 'arm_joints' not in node.latest


def test_future_fault_cannot_be_forgotten_when_newer_deferred_samples_fill_the_queue():
    node = feedback_node()
    bad = valid_groups(100.1)['arm_joints']
    bad.joints[0].error_code = 1
    node.receive_joint_states('arm_joints', bad)
    for index in range(32):
        node.receive_joint_states('arm_joints', valid_groups(100.101 + index * 0.001)['arm_joints'])
    node.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=100.1))
    node.receive_joint_states('arm_joints', valid_groups(100.1)['arm_joints'])
    assert 'arm_joints' not in node.latest and node.joint_feedback_error


def test_capacity_eviction_cannot_refresh_an_earlier_duplicate_receipt():
    node = feedback_node()
    arm = valid_groups(100.1)['arm_joints']
    node.receive_joint_states('arm_joints', arm)
    for index in range(32):
        node.receive_joint_states('arm_joints', valid_groups(100.101 + index * 0.001)['arm_joints'])
    node.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=100.1))
    node.receive_joint_states('arm_joints', arm)
    assert 'arm_joints' not in node.latest


def test_configuration_keeps_a_fresh_sample_while_waiting_for_its_matching_frames():
    node = feedback_node()
    for group, message in valid_groups().items():
        node.receive_joint_states(group, message)
    node.measured_hand_openings = Mock(return_value=[0.0, 0.0])
    accepted = [False]
    desired_stamp = Time(seconds=99.9).nanoseconds

    def wait(predicate, *_args):
        assert not predicate()
        for group, message in valid_groups(99.95).items():
            node.receive_joint_states(group, message)
        accepted[0] = True
        assert predicate()

    node.wait = wait
    positions, openings, stamp = node.wait_for_measured_configuration(
        'matching planning frames', accept=lambda value: accepted[0]
    )
    assert stamp.nanoseconds == desired_stamp
    assert len(positions) == 31 and openings == [0.0, 0.0]
    assert node.measured_hand_openings.call_count == 2


def test_joint_fault_revokes_a_configuration_waiting_for_its_tf():
    from eldercare_delivery.runtime.joint_feedback import JointFeedbackUnavailable

    node = feedback_node()
    for group, message in valid_groups().items():
        node.receive_joint_states(group, message)
    node.measured_hand_openings = Mock(
        side_effect=[JointFeedbackUnavailable('hand feedback gap'), [0.0, 0.0]]
    )

    def wait(predicate, *_args):
        assert not predicate()
        bad = valid_groups(100.0)['arm_joints']
        bad.joints[0].error_code = 1
        node.receive_joint_states('arm_joints', bad)
        for group, message in valid_groups(100.0).items():
            node.receive_joint_states(group, message)
        assert not predicate()
        node.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=100.2))
        for group, message in valid_groups(100.1).items():
            node.receive_joint_states(group, message)
        assert predicate()

    node.wait = wait
    _, _, stamp = node.wait_for_measured_configuration('fault recovery')
    assert stamp.nanoseconds == Time(seconds=100.1).nanoseconds


def test_reordered_fault_revokes_old_configuration_without_revoking_newer_healthy_arm():
    from eldercare_delivery.runtime.joint_feedback import JointFeedbackUnavailable

    node = feedback_node()
    for group, message in valid_groups().items():
        node.receive_joint_states(group, message)
    node.measured_hand_openings = Mock(
        side_effect=[JointFeedbackUnavailable('hand feedback gap'), [0.0, 0.0]]
    )

    def wait(predicate, *_args):
        assert not predicate()
        node.receive_joint_states('arm_joints', valid_groups(100.0)['arm_joints'])
        bad = valid_groups(99.95)['arm_joints']
        bad.joints[0].error_code = 1
        node.receive_joint_states('arm_joints', bad)
        assert len(node.measured_arm_positions()) == 14
        assert not predicate()
        node.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=100.2))
        for group, message in valid_groups(100.1).items():
            node.receive_joint_states(group, message)
        assert predicate()

    node.wait = wait
    _, _, stamp = node.wait_for_measured_configuration('reordered fault')
    assert stamp.nanoseconds == Time(seconds=100.1).nanoseconds


def test_configuration_rechecks_expiry_after_frame_admission():
    node = feedback_node()
    clock = [100.0]
    node.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=clock[0]))
    for group, message in valid_groups().items():
        node.receive_joint_states(group, message)
    node.measured_hand_openings = lambda: [0.0, 0.0]

    def accept(_configuration):
        clock[0] = 100.5
        return True

    def wait(predicate, *_args):
        assert not predicate()
        for group, message in valid_groups(100.49).items():
            node.receive_joint_states(group, message)
        assert predicate()

    node.wait = wait
    _, _, stamp = node.wait_for_measured_configuration('expiry during TF', accept=accept)
    assert stamp.nanoseconds == Time(seconds=100.49).nanoseconds


@pytest.mark.parametrize('stamp', [99.4, 100.1])
def test_hand_measurement_rejects_stale_and_future_samples(stamp):
    from eldercare_delivery.runtime.joint_feedback import JointFeedbackUnavailable

    node = feedback_node()
    message = HandStateArray(
        left_hand_type=HandType(value=HandType.CLAW),
        right_hand_type=HandType(value=HandType.CLAW),
        left_hands=[HandState(name='claw', position=0.2)],
        right_hands=[HandState(name='claw', position=0.7)],
    )
    message.header.meas_stamp = Time(seconds=stamp).to_msg()
    node.receive('hands', message)
    with pytest.raises(JointFeedbackUnavailable, match='measurement is stale'):
        node.measured_hand_openings()


def test_hand_feedback_uses_unity_values_and_rejects_old_epoch_or_receipt():
    from eldercare_delivery.runtime.joint_feedback import JointFeedbackUnavailable

    node = feedback_node()
    message = HandStateArray(
        left_hand_type=HandType(value=HandType.CLAW),
        right_hand_type=HandType(value=HandType.CLAW),
        left_hands=[HandState(name='claw', position=0.2)],
        right_hands=[HandState(name='claw', position=0.7)],
    )
    message.header.meas_stamp = Time(seconds=99.9).to_msg()
    node.receive('hands', message)
    assert node.measured_hand_openings() == [0.2, 0.7]
    node.received['hands'] -= 0.5
    with pytest.raises(JointFeedbackUnavailable, match='feedback is stale'):
        node.measured_hand_openings()
    node.receive('hands', message)
    node.joint_feedback.clear(100_000_000_000)
    with pytest.raises(JointFeedbackUnavailable, match='measurement is stale'):
        node.measured_hand_openings()
