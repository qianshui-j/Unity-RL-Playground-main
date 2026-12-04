import importlib
import math
import sys
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


MODULE = importlib.import_module('eldercare_delivery.operator.coordinator')


def running_episode(node, target=0, seed=42, episode=7):
    node.latest['competition'].update(
        state='running', episode_id=episode, target_index=target, seed=seed
    )
    node.latest['control'].update(state='running', episode_id=episode)
    node.received.update(competition=time.monotonic(), control=time.monotonic())


@pytest.mark.parametrize(
    'phase,allowed',
    [
        ('navigating', False),
        ('picking', False),
        ('returning', False),
        ('judging', True),
        ('finished', True),
    ],
)
def test_local_completion_is_expected_only_after_the_workflow_finishes_withdrawal(
    bridge, phase, allowed
):
    running_episode(bridge)
    bridge.observe_episode()
    bridge.current_phase = phase
    bridge.latest['competition'].update(state='stopped', delivery_completed=True)
    bridge.latest['control']['state'] = 'stopped'
    bridge.observe_episode()
    assert bridge.stop_requested is not allowed
    assert MODULE.Delivery.healthy(bridge) is allowed


@pytest.mark.parametrize('changed', ['none', 'session', 'episode', 'stale', 'reset', 'stopped'])
def test_final_completion_requires_the_original_session_and_fresh_matching_state(bridge, changed):
    running_episode(bridge)
    bridge.observe_episode()
    bridge.latest['competition'].update(state='stopped', delivery_completed=True)
    bridge.latest['control']['state'] = 'stopped'
    if changed == 'session':
        bridge.latest['control']['session_id'] = 'restarted-player'
    elif changed == 'episode':
        bridge.latest['competition']['episode_id'] += 1
    elif changed == 'stale':
        bridge.received['control'] -= 1.0
    elif changed == 'reset':
        bridge.reset_pending = True
    elif changed == 'stopped':
        bridge.stop_requested = True
    assert bridge.completion_received() is (changed == 'none')


@pytest.mark.parametrize('index,target', enumerate(MODULE.GOALS))
def test_running_state_queues_each_target_without_lifecycle_calls(bridge, index, target):
    running_episode(bridge, index, 123)
    bridge.observe_episode()
    assert bridge.pending_task == (target, 123)
    assert bridge.task_episode == ('fixture', 7)
    bridge.service.assert_not_called()
    bridge.mode.assert_not_called()


def test_repeated_state_does_not_repeat_completed_episode(bridge):
    running_episode(bridge)
    bridge.observe_episode()
    bridge.pending_task = None
    bridge.active = False
    bridge.observe_episode()
    assert bridge.pending_task is None
    running_episode(bridge, episode=8)
    bridge.observe_episode()
    assert bridge.pending_task == ('cup', 42)


@pytest.mark.parametrize('terminated', [True, False])
def test_fresh_reset_recovers_physical_cleanup_only_after_child_actions_terminated(
    bridge, terminated
):
    bridge.children_stopped = False
    bridge.children_terminated = terminated
    bridge.task_episode = ('fixture', 6)
    bridge.observe_episode()
    assert bridge.children_stopped is terminated
    running_episode(bridge)
    bridge.observe_episode()
    assert (bridge.pending_task is not None) is terminated
    bridge.service.assert_not_called()


@pytest.mark.parametrize(
    'field,value',
    [
        ('target_index', -1),
        ('target_index', 4),
        ('target_index', True),
        ('seed', -1),
        ('seed', 2**32),
        ('seed', False),
    ],
)
def test_invalid_status_never_queues_motion(bridge, field, value):
    running_episode(bridge)
    bridge.latest['competition'][field] = value
    bridge.observe_episode()
    assert bridge.pending_task is None


@pytest.mark.parametrize('blocker', ['stale', 'identity', 'backend', 'cleanup', 'paused'])
def test_state_trigger_requires_fresh_identity_readiness_and_cleaned_children(bridge, blocker):
    running_episode(bridge)
    if blocker == 'stale':
        bridge.received['competition'] -= 1
    elif blocker == 'identity':
        bridge.latest['control']['episode_id'] = 8
    elif blocker == 'backend':
        bridge.manipulation_ready.return_value = False
    elif blocker == 'cleanup':
        bridge.children_stopped = False
    else:
        bridge.latest['competition']['state'] = bridge.latest['control']['state'] = 'paused'
    bridge.observe_episode()
    assert bridge.pending_task is None
    bridge.service.assert_not_called()


def test_reset_before_execution_discards_the_queued_task(bridge):
    running_episode(bridge)
    bridge.observe_episode()
    bridge.latest['competition'].update(state='resetting', episode_id=8)
    bridge.observe_episode()
    bridge.execute_pending()
    assert bridge.pending_task is None
    assert not bridge.active
    bridge.service.assert_not_called()


def test_pause_intent_is_read_from_status_without_sending_commands(bridge):
    running_episode(bridge)
    bridge.observe_episode()
    bridge.latest['competition']['pause_requested'] = True
    bridge.observe_episode()
    assert bridge.pause_requested and not bridge.stop_requested
    bridge.latest['competition']['pause_requested'] = False
    bridge.observe_episode()
    assert not bridge.pause_requested
    bridge.service.assert_not_called()


def test_second_coordinator_cannot_claim_the_running_episode(bridge):
    running_episode(bridge)
    bridge.get_node_names.return_value = ['eldercare_delivery', 'eldercare_delivery']
    bridge.observe_episode()
    assert bridge.pending_task is None


def test_pending_episode_survives_a_one_sided_pause_update(bridge):
    running_episode(bridge)
    bridge.observe_episode()
    bridge.latest['competition'].update(state='paused', pause_requested=True)
    bridge.observe_episode()
    bridge.execute_pending()
    assert bridge.pending_task == ('cup', 42)
    assert not bridge.stop_requested
    bridge.latest['control']['state'] = 'paused'
    bridge.observe_episode()
    bridge.execute_pending()
    assert bridge.pending_task == ('cup', 42)


def test_confirmed_local_pause_waits_for_resume_instead_of_failing_the_task(monkeypatch, bridge):
    running_episode(bridge)
    bridge.observe_episode()
    bridge.latest['competition'].update(state='paused', pause_requested=True)
    bridge.latest['control']['state'] = 'paused'
    monkeypatch.setattr(MODULE.rclpy, 'ok', lambda: True)

    def resume(node, **_kwargs):
        node.latest['competition'].update(state='running', pause_requested=False)
        node.latest['control']['state'] = 'running'
        node.observe_episode()

    monkeypatch.setattr(MODULE.rclpy, 'spin_once', resume)
    assert bridge.healthy()
    assert not bridge.stop_requested
    bridge.service.assert_not_called()


def test_lost_feedback_terminates_without_replaying_a_partially_executed_episode(bridge):
    running_episode(bridge)
    bridge.observe_episode()
    bridge.pending_task = None
    bridge.received['control'] -= 2
    bridge.observe_episode()
    assert bridge.stop_requested
    bridge.active = False
    bridge.received['control'] = time.monotonic()
    bridge.observe_episode()
    assert bridge.pending_task is None


def test_resume_restores_the_arm_mode_released_for_physical_stopping(monkeypatch, bridge):
    running_episode(bridge)
    bridge.pause_requested = True
    bridge.children_stopped = False
    bridge.last_motion_mode = 'UPPERBODY_REMOTE_SPLIT'
    bridge.wait = Mock()
    monkeypatch.setattr(MODULE.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(
        MODULE.rclpy, 'spin_once', lambda node, **_: setattr(node, 'pause_requested', False)
    )
    bridge.pause_at_boundary()
    assert [call.args[0] for call in bridge.mode.call_args_list] == [
        'STAND_DEFAULT',
        'UPPERBODY_REMOTE_SPLIT',
    ]
    assert bridge.resume_motion_mode is None
    bridge.service.assert_not_called()
    assert bridge.wait.call_args_list[0].args[1] == '暂停前步态停稳确认'


def test_reset_during_pause_settling_never_changes_the_new_episode_mode(bridge):
    running_episode(bridge)
    bridge.task_episode = ('fixture', 7)
    bridge.pause_requested = True
    bridge.children_stopped = False

    def reset_during_wait(*_args):
        bridge.latest['competition'].update(state='ready', episode_id=8)
        bridge.latest['control']['episode_id'] = 8
        bridge.reset_pending = True

    bridge.wait = reset_during_wait
    bridge.stop_children()
    bridge.mode.assert_not_called()
    assert bridge.children_stopped


def test_pause_before_navigation_submission_does_not_cancel_an_unknown_request(bridge):
    running_episode(bridge)
    bridge.nav_active = True
    bridge.nav_goal_submitted = False
    bridge.cancel_pub = Mock()
    bridge.wait = Mock()
    bridge.stop_children()
    bridge.cancel_pub.publish.assert_not_called()
    assert not bridge.nav_active
    assert all(call.args[1] != '导航终止确认' for call in bridge.wait.call_args_list)


@pytest.fixture(autouse=True)
def isolate_visual_parking_boundary(monkeypatch):
    # Workflow tests keep the perception/geometry boundary separate. Its
    # episode freshness, native planning and parking contracts have own tests.
    import eldercare_delivery.workflow.handoff

    def approach(node, target, nominal, initial):
        node.parking_pose = nominal

    monkeypatch.setattr(eldercare_delivery.workflow.handoff, 'approach_for_grasp', approach)
    import eldercare_delivery.workflow.placement

    monkeypatch.setattr(eldercare_delivery.workflow.placement, 'prepare_carry', Mock())
    monkeypatch.setattr(eldercare_delivery.workflow.placement, 'place', Mock())
    monkeypatch.setattr(eldercare_delivery.workflow.placement, 'wait_arm_tracking', Mock())


def delivery_node():
    from nav_msgs.msg import Odometry

    node = Mock()
    node.latest = {
        'bench': {},
        'odom': Odometry(),
        'targets': SimpleNamespace(
            header=SimpleNamespace(frame_id='map'),
            poses=[None, None, None, SimpleNamespace(position=SimpleNamespace(z=0.8))],
        ),
    }
    node.received = {}
    return node


@pytest.mark.parametrize(
    'metrics',
    [
        {'max_non_target_displacement_m': 0.02},
        {'max_non_target_tilt_deg': 20.0},
    ],
)
def test_navigation_aborts_on_non_target_disturbance_before_continuing(metrics):
    from rclpy.clock import Clock, ClockType
    from eldercare_delivery.workflow.delivery import Delivery

    node = Mock()
    node.request_id = 100
    node.parking_region = None
    node.latest = {'competition': {'judge_metrics': metrics}}
    node.get_clock.return_value = Clock(clock_type=ClockType.STEADY_TIME)
    node.wait.side_effect = lambda predicate, *_a: predicate()
    with pytest.raises(RuntimeError, match='非目标物品'):
        Delivery.nav(node, (0.0, 0.0, 0.0))
    assert node.nav_goal_submitted
    node.nav_pub.publish.assert_called_once()


def test_operator_keeps_subscription_queue_registered_across_idle_and_sdk_spins(
    monkeypatch, tmp_path
):
    node = Mock()
    node.children_stopped = True
    node.pending_task = ('cup', 42)
    node.reset_pending = False
    registered = set()
    removed = []
    spins = []

    class Executor:
        def add_node(self, value):
            added = value not in registered
            registered.add(value)
            return added

        def remove_node(self, value):
            removed.append(value)
            registered.remove(value)

        def spin_once(self, timeout_sec):
            assert node in registered
            spins.append(timeout_sec)

    executor = Executor()

    def sdk_command():
        assert node in registered
        MODULE.rclpy.spin_once(node, timeout_sec=0.01)
        assert node in registered
        node.pending_task = None

    node.execute_pending.side_effect = sdk_command
    bridge_constructor = Mock(return_value=node)
    monkeypatch.setattr(MODULE, 'DeliveryCoordinator', bridge_constructor)
    monkeypatch.setattr(MODULE.rclpy, 'get_global_executor', lambda: executor)
    monkeypatch.setattr(MODULE.rclpy, 'init', Mock())
    monkeypatch.setattr(MODULE.rclpy, 'shutdown', Mock())
    monkeypatch.setattr(MODULE.rclpy, 'ok', Mock(side_effect=[True, True, False, True]))
    monkeypatch.setattr(MODULE, 'has_local_dds_environment', lambda _environment: True)
    monkeypatch.setenv('ROS_DOMAIN_ID', '70')
    monkeypatch.setenv('X02_SIM_DOMAIN_ID', '70')
    monkeypatch.setattr(MODULE.signal, 'signal', Mock())
    monkeypatch.setattr(sys, 'argv', ['delivery_coordinator', '--output-root', str(tmp_path)])
    MODULE.main()
    bridge_constructor.assert_called_once_with(tmp_path, worker_port=8766)
    assert spins == [0.03, 0.01, 0.03]
    assert removed == [node] and not registered


def test_readiness_checks_the_selected_worker_without_contacting_the_shared_default(monkeypatch):
    node = SimpleNamespace(worker_port=8775, detector_config={'model': 'pinned'})
    check = Mock(return_value=True)
    monkeypatch.setattr(MODULE, 'refresh_nav_lifecycle', Mock())
    monkeypatch.setattr(MODULE, 'health', check)
    MODULE.DeliveryCoordinator.refresh_readiness(node)
    check.assert_called_once_with(8775, node.detector_config)
    assert node.detector_ready is True


def test_canceled_stream_reports_the_fresh_same_episode_judge_failure():
    competition = dict(state='failed', episode_id=7, detail='target dropped: Milk')
    detail = MODULE.task_failure_detail(
        InterruptedError('command stream canceled'), competition, dict(episode_id=7), 99.9, 100.0
    )
    assert detail == '仿真裁判失败：target dropped: Milk；command stream canceled'
    assert competition == dict(state='failed', episode_id=7, detail='target dropped: Milk')


@pytest.mark.parametrize(
    'changes,control,received_at',
    [
        ({'state': 'finished'}, {'episode_id': 7}, 99.9),
        ({'state': 'running'}, {'episode_id': 7}, 99.9),
        ({}, {'episode_id': 8}, 99.9),
        ({'episode_id': None}, {}, 99.9),
        ({'detail': ''}, {'episode_id': 7}, 99.9),
        ({'detail': None}, {'episode_id': 7}, 99.9),
        ({}, {'episode_id': 7}, 99.5),
        ({}, {'episode_id': 7}, 100.1),
        ({}, {'episode_id': 7}, float('nan')),
    ],
)
def test_canceled_stream_does_not_invent_a_judge_failure(changes, control, received_at):
    competition = dict(state='failed', episode_id=7, detail='target dropped: Milk')
    competition.update(changes)
    assert (
        MODULE.task_failure_detail(
            InterruptedError('command stream canceled'), competition, control, received_at, 100.0
        )
        == 'command stream canceled'
    )


def test_original_planning_failure_is_not_replaced_by_a_judge_detail():
    assert (
        MODULE.task_failure_detail(
            RuntimeError('original SDK IK failed'),
            dict(state='failed', episode_id=7, detail='stop requested'),
            dict(episode_id=7),
            99.9,
            100.0,
        )
        == 'original SDK IK failed'
    )


@pytest.fixture
def bridge():
    node = object.__new__(MODULE.DeliveryCoordinator)
    node.active = False
    node.task_episode = None
    node.seen_episodes = set()
    node.pending_task = None
    node.reset_pending = False
    node.stop_requested = False
    node.pause_requested = False
    node.paused = False
    node.cleaning_up = False
    node.children_stopped = True
    node.nav_active = False
    node.grasp_handle = None
    node.grasp_pending = None
    node.latest = {
        'competition': {'state': 'ready', 'episode_id': 7},
        'control': {
            'episode_id': 7,
            'standing': True,
            'state': 'ready',
            'hardware_ready': True,
            'session_id': 'fixture',
            'owner': '',
            'root_speed_mps': 0.0,
            'root_angular_speed_radps': 0.0,
        },
    }
    now = time.monotonic()
    node.received = {'control': now, 'competition': now}
    node.idle_stop_observation = MODULE.PhysicalStopObservation()
    for offset in (-1.0, -0.75, -0.5, -0.25, 0.0):
        node.idle_stop_observation.observe(
            node.received['control'] + offset, node.latest['control']
        )
    node.current_phase = 'ready'
    node.navigation_map_name = 'eldercare'
    node.detail = ''
    node.navigation_ready = Mock(return_value=True)
    node.get_node_names = Mock(return_value=['eldercare_delivery'])
    node.manipulation_ready = Mock(return_value=True)
    node.ui_pub = Mock()
    node.ui_pub.get_subscription_count.return_value = 1
    node.get_publishers_info_by_topic = Mock(
        return_value=[
            SimpleNamespace(node_name='eldercare_delivery', node_namespace='/'),
        ]
    )
    node.service = Mock()
    node.mode = Mock()
    return node


def test_child_cleanup_releases_native_mode_before_confirming_physical_stop(bridge):
    bridge.latest['competition']['state'] = bridge.latest['control']['state'] = 'running'
    operations = []
    bridge.mode.side_effect = lambda value: operations.append(('mode', value))
    bridge.wait = lambda predicate, label, timeout: operations.append(('wait', label))
    bridge.stop_children()
    assert operations == [('mode', 'STAND_DEFAULT'), ('wait', '控制权释放与物理停稳确认')]
    assert bridge.children_stopped is True


def test_protected_same_episode_failure_uses_safe_mode_and_still_confirms_physical_stop(bridge):
    now = time.monotonic()
    bridge.latest['competition'] = dict(state='failed', episode_id=7)
    bridge.latest['control'].update(state='failed', episode_id=7)
    bridge.received.update(competition=now, control=now)
    operations = []
    bridge.mode.side_effect = lambda mode: operations.append(mode)
    bridge.wait = lambda predicate, label, timeout: operations.append(label)
    bridge.stop_children()
    assert operations == ['DAMPING_DEFAULT', '控制权释放与物理停稳确认']
    assert bridge.children_stopped is True


@pytest.mark.parametrize('state', ['failed', 'paused', 'stopped'])
def test_upright_terminal_cleanup_keeps_support_and_requires_new_standing_samples(
    monkeypatch, bridge, state
):
    clock = [100.0]
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: clock[0])
    bridge.latest['competition'] = dict(state=state, episode_id=7)
    bridge.latest['control'].update(
        state=state,
        episode_id=7,
        can_hold_stopped_posture=True,
        standing=False,
        root_tilt_deg=2.0,
    )
    bridge.received.update(competition=100.0, control=100.0)

    def wait(predicate, _label, _timeout):
        # A motionless but unsupported failed robot must not count as a standing stop.
        for offset in (0.0, 0.25, 0.5, 0.75, 1.0):
            clock[0] = 100.0 + offset
            bridge.received['control'] = clock[0]
            assert not predicate()
        bridge.latest['control']['standing'] = True
        for offset in (1.1, 1.35, 1.6, 1.85, 2.1):
            clock[0] = 100.0 + offset
            bridge.received['control'] = clock[0]
            assert predicate() is (offset == 2.1)

    bridge.wait = wait
    bridge.stop_children()
    bridge.mode.assert_called_once_with('STAND_DEFAULT')
    bridge.service.assert_not_called()
    assert bridge.children_stopped


def test_paused_completion_uses_safe_mode_and_new_stop_samples_without_resuming(
    monkeypatch, bridge
):
    clock = [100.0]
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: clock[0])
    bridge.latest['competition'] = dict(state='paused', episode_id=7)
    bridge.latest['control'].update(state='paused', episode_id=7)
    bridge.received.update(competition=100.0, control=100.0)

    def mode(value):
        if value != 'DAMPING_DEFAULT':
            raise RuntimeError('SecureLevelForbid')

    bridge.mode.side_effect = mode
    confirmations = []

    def wait(predicate, *_args):
        for offset in (0.0, 0.25, 0.5, 0.75, 1.0):
            clock[0] = 100.0 + offset
            bridge.received['control'] = clock[0]
            confirmations.append(predicate())
        assert confirmations == [False, False, False, False, True]

    bridge.wait = wait
    bridge.stop_children()
    bridge.mode.assert_called_once_with('DAMPING_DEFAULT')
    bridge.service.assert_not_called()
    assert bridge.children_stopped is True


def test_cleanup_waits_for_control_to_acknowledge_the_completed_pause(monkeypatch, bridge):
    clock = [100.0]
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: clock[0])
    bridge.latest['competition'] = dict(state='paused', episode_id=7)
    bridge.latest['control'].update(state='running', episode_id=7)
    bridge.received.update(competition=100.0, control=100.0)

    def mode(value):
        if value != 'DAMPING_DEFAULT':
            raise RuntimeError('SecureLevelForbid')

    bridge.mode.side_effect = mode
    waits = []

    def wait(predicate, label, *_args):
        waits.append(label)
        if len(waits) == 1:
            bridge.mode.assert_not_called()
            assert not predicate()
            clock[0] = 100.1
            bridge.latest['control']['state'] = 'paused'
            bridge.received['control'] = clock[0]
            assert predicate()
        else:
            for offset in (0.1, 0.35, 0.6, 0.85, 1.1):
                clock[0] = 100.0 + offset
                bridge.received['control'] = clock[0]
                complete = predicate()
            assert complete

    bridge.wait = wait
    bridge.stop_children()
    assert len(waits) == 2
    bridge.mode.assert_called_once_with('DAMPING_DEFAULT')
    bridge.service.assert_not_called()
    assert bridge.children_stopped is True


def test_failed_cleanup_refreshes_matching_stale_feedback_before_selecting_safe_mode(
    monkeypatch, bridge
):
    clock = [100.0]
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: clock[0])
    bridge.latest['competition'] = dict(state='failed', episode_id=7)
    bridge.latest['control'].update(
        state='failed', standing=False, hardware_ready=True, root_tilt_deg=120.0
    )
    bridge.received.update(competition=99.4, control=99.4)

    def wait(predicate, label, _timeout):
        if label == '暂停或失败控制状态同步':
            bridge.mode.assert_not_called()
            assert not predicate()
            clock[0] = 100.1
            bridge.received.update(competition=clock[0], control=clock[0])
            assert predicate()
        else:
            for offset in (0.0, 0.25, 0.5, 0.75, 1.0):
                clock[0] = 100.1 + offset
                bridge.received['control'] = clock[0]
                assert predicate() is (offset == 1.0)
                bridge.service.assert_not_called()

    bridge.wait = wait
    bridge.stop_children()
    bridge.mode.assert_called_once_with('DAMPING_DEFAULT')
    bridge.service.assert_not_called()
    assert bridge.children_stopped


@pytest.mark.parametrize('protected_state', ['failed', 'paused'])
@pytest.mark.parametrize('episode,age', [(8, 0.0), (7, 0.5), (7, -0.1), (True, 0.0)])
def test_failure_mode_does_not_bypass_other_episode_or_stale_protection_context(
    bridge, episode, age, protected_state
):
    bridge.latest['competition'] = dict(state=protected_state, episode_id=episode)
    bridge.latest['control'].update(state=protected_state, episode_id=7)
    now = time.monotonic()
    bridge.received.update(competition=now - age, control=now - age)
    bridge.mode.side_effect = RuntimeError('SecureLevelForbid')
    bridge.wait = Mock()
    with pytest.raises(RuntimeError, match='SecureLevelForbid'):
        bridge.stop_children()
    bridge.mode.assert_called_once_with('STAND_DEFAULT')
    bridge.service.assert_not_called()


def test_protected_tilted_cleanup_waits_for_new_stationary_feedback(monkeypatch, bridge):
    clock = [100.0]
    monkeypatch.setattr(MODULE.time, 'monotonic', lambda: clock[0])
    bridge.latest['competition'] = dict(state='failed', episode_id=7)
    bridge.latest['control'].update(
        state='failed', standing=False, hardware_ready=True, root_tilt_deg=120.0
    )
    bridge.received.update(competition=100.0, control=100.0)

    def wait(predicate, label, timeout):
        for offset in (0.0, 0.25, 0.5, 0.75, 1.0):
            clock[0] = 100.0 + offset
            bridge.received['control'] = clock[0]
            assert predicate() is (offset == 1.0)
            bridge.service.assert_not_called()

    bridge.wait = wait
    bridge.stop_children()
    bridge.mode.assert_called_once_with('DAMPING_DEFAULT')
    bridge.service.assert_not_called()
    assert bridge.children_stopped


@pytest.mark.parametrize('target', ('cup', 'milk'))
def test_delivery_requires_direct_settled_docking_before_grasp(target):
    delivery = importlib.import_module('eldercare_delivery.workflow.delivery')
    node = delivery_node()
    operations = []
    node.nav.side_effect = lambda pose, mode=None: operations.append(('nav', pose, mode))
    node.grasp.side_effect = lambda name: operations.append(('grasp', name))
    delivery.run_delivery(node, target)
    assert operations[0] == (
        'nav',
        (-delivery.DEPARTURE_CLEARANCE_M, 0.0, 0.0),
        delivery.NavigationGoal.CLEARANCE,
    )
    assert operations[1] == ('nav', delivery.GOALS[target], delivery.NavigationGoal.TRANSIT)
    assert operations[2] == ('grasp', target)
    assert all(op[2] != delivery.NavigationGoal.CENTER_TURN for op in operations if op[0] == 'nav')


def test_successful_grasp_waits_for_fresh_physical_hold_without_fixed_settling(monkeypatch):
    from nav_msgs.msg import Odometry

    delivery = importlib.import_module('eldercare_delivery.workflow.delivery')
    placement = importlib.import_module('eldercare_delivery.workflow.placement')
    future = SimpleNamespace(
        done=lambda: True,
        result=lambda: SimpleNamespace(status=4, result=SimpleNamespace(success=True, error='')),
    )
    handle = SimpleNamespace(accepted=True, get_result_async=lambda: future)
    client = Mock()
    client.send_goal_async.return_value = SimpleNamespace(done=lambda: True, result=lambda: handle)
    monkeypatch.setattr(delivery, 'ActionClient', lambda *_args: client)
    monkeypatch.setattr(delivery.time, 'monotonic', lambda: 100.0)
    import eldercare_delivery.workflow.claw_hold as claw_hold

    monkeypatch.setattr(claw_hold, 'wait_for_claw_hold', Mock())
    monkeypatch.setattr(placement, 'wait_arm_tracking', Mock())
    node = Mock()
    odometry = Odometry()
    odometry.pose.pose.orientation.z = math.sin(-math.pi / 4)
    odometry.pose.pose.orientation.w = math.cos(-math.pi / 4)
    node.latest = {
        'control': {'standing': True},
        'competition': {'judge_metrics': {'target_held': True}},
        'odom': odometry,
    }
    node.received = {'competition': 99.9, 'odom': 99.9}
    node.healthy.return_value = True
    confirmations = []

    def wait(predicate, label, *_args):
        if label == 'fresh physical grasp confirmation':
            assert not predicate()  # A cached held state cannot prove this grasp.
            node.received['competition'] = 100.01
            assert predicate()  # No extra settling timer after a new held sample.
            confirmations.append(label)

    node.wait.side_effect = wait
    delivery.Delivery.grasp(node, 'cup')
    assert confirmations == ['fresh physical grasp confirmation']


@pytest.mark.parametrize('target', ('cup', 'medicinebottle', 'medicinebox', 'milk'))
@pytest.mark.parametrize('heading', [0.0, 0.7, math.pi, -math.pi / 2])
def test_delivery_backs_away_from_measured_pose_then_sends_one_table_goal(target, heading):
    delivery = importlib.import_module('eldercare_delivery.workflow.delivery')
    node = delivery_node()
    orientation = node.latest['odom'].pose.pose.orientation
    orientation.z = math.sin(heading / 2)
    orientation.w = math.cos(heading / 2)
    position = node.latest['odom'].pose.pose.position
    position.x, position.y = 0.52, 1.74
    delivery.run_delivery(node, target)
    clearance = node.nav.call_args_list[0].args
    assert clearance[0] == pytest.approx(
        (
            0.52 - delivery.DEPARTURE_CLEARANCE_M * math.cos(heading),
            1.74 - delivery.DEPARTURE_CLEARANCE_M * math.sin(heading),
            heading,
        )
    )
    assert clearance[1] == delivery.NavigationGoal.CLEARANCE
    assert node.nav.call_args_list[1].args == (
        delivery.GOALS[target],
        delivery.NavigationGoal.TRANSIT,
    )
    assert node.nav.call_count == 4  # Clearance, one table goal, loaded retreat and return.


def test_departure_waits_for_fresh_odometry_before_backing_away(monkeypatch):
    from eldercare_delivery.workflow import delivery

    node = delivery_node()
    monkeypatch.setattr(delivery.time, 'monotonic', lambda: 100.0)
    import eldercare_delivery.workflow.claw_hold as claw_hold

    monkeypatch.setattr(claw_hold, 'wait_for_claw_hold', Mock())

    def wait(predicate, label, *_args):
        if label != 'fresh departure odometry':
            return
        assert not predicate()
        node.received['odom'] = 99.0
        assert not predicate()
        node.nav.assert_not_called()
        node.latest['odom'].pose.pose.position.x = 0.52
        node.latest['odom'].pose.pose.position.y = 1.74
        node.received['odom'] = 99.9
        assert predicate()

    node.wait.side_effect = wait
    delivery.run_delivery(node, 'cup')
    assert node.nav.call_args_list[0].args[0] == pytest.approx(
        (0.52 - delivery.DEPARTURE_CLEARANCE_M, 1.74, 0.0)
    )


@pytest.mark.parametrize('frame', ['map', 'base_link'])
def test_milk_delivery_captures_ready_height_before_grasp_without_using_stale_previous_task(
    monkeypatch, frame
):
    delivery = importlib.import_module('eldercare_delivery.workflow.delivery')
    placement = importlib.import_module('eldercare_delivery.workflow.placement')
    node = Mock()
    node.initial_target_height_m = 0.9
    node.latest = {
        'odom': delivery_node().latest['odom'],
        'competition': {'state': 'ready'},
        'control': {},
        'bench': {},
        'targets': SimpleNamespace(
            header=SimpleNamespace(frame_id=frame),
            poses=[None, None, None, SimpleNamespace(position=SimpleNamespace(z=0.8))],
        ),
    }
    node.received = {'targets': time.monotonic()}
    monkeypatch.setattr(placement, 'prepare_carry', Mock())
    monkeypatch.setattr(placement, 'place', Mock())
    if frame != 'map':
        with pytest.raises(RuntimeError, match='not in map'):
            delivery.run_delivery(node, 'milk')
        node.grasp.assert_not_called()
    else:
        delivery.run_delivery(node, 'milk')
        assert node.initial_target_height_m == 0.8
        placement.place.assert_called_once_with(node)


@pytest.mark.parametrize('target', tuple(MODULE.GOALS))
def test_return_prepares_level_carry_before_first_stride(monkeypatch, target):
    delivery = importlib.import_module('eldercare_delivery.workflow.delivery')
    placement = importlib.import_module('eldercare_delivery.workflow.placement')
    operations = []
    node = delivery_node()
    node.nav.side_effect = lambda pose, mode=None: operations.append(('nav', pose, mode))
    node.grasp.side_effect = lambda name: operations.append(('grasp', name))
    monkeypatch.setattr(
        placement, 'prepare_carry', lambda value: operations.append(('carry', value))
    )
    monkeypatch.setattr(placement, 'place', lambda value: operations.append(('place', value)))
    delivery.run_delivery(node, target)
    outbound_count = 2
    assert [operation[0] for operation in operations] == ['nav'] * outbound_count + [
        'grasp',
        'carry',
        'nav',
        'nav',
        'place',
    ]
    assert operations[outbound_count] == ('grasp', target)
    assert operations[outbound_count + 1] == ('carry', node)
    retreat = operations[outbound_count + 2]
    forward, lateral, yaw = delivery.GOALS[target]
    lateral_clearance = -0.40 if target == 'medicinebox' else 0.0
    assert retreat[1] == pytest.approx(
        (
            forward - 0.70 * delivery.math.cos(yaw) - lateral_clearance * delivery.math.sin(yaw),
            lateral - 0.70 * delivery.math.sin(yaw) + lateral_clearance * delivery.math.cos(yaw),
            yaw,
        )
    )
    if target == 'medicinebox':
        assert retreat[1][1] >= lateral + 0.39  # Clear the cup row before passing it.
    assert retreat[2] == delivery.NavigationGoal.RETREAT
    assert operations[outbound_count + 3] == (
        'nav',
        (0.37 if target == 'cup' else 0.40, 2.05, 0.0),
        delivery.NavigationGoal.TARGET,
    )
    assert operations[outbound_count + 4] == ('place', node)


def test_failed_loaded_navigation_stops_arm_compensation_before_cleanup(monkeypatch):
    delivery = importlib.import_module('eldercare_delivery.workflow.delivery')
    placement = importlib.import_module('eldercare_delivery.workflow.placement')
    node = delivery_node()

    def navigation(_pose, _mode):
        if node.start_carry.called:
            raise RuntimeError('navigation interrupted')

    node.nav.side_effect = navigation
    place = Mock()
    monkeypatch.setattr(placement, 'place', place)
    with pytest.raises(RuntimeError, match='navigation interrupted'):
        delivery.run_delivery(node, 'cup')
    node.start_carry.assert_called_once_with()
    node.stop_carry.assert_called_once_with()
    place.assert_not_called()


def test_safe_boundary_pause_and_resume(monkeypatch, bridge):
    bridge.pause_requested = True
    bridge.wait = Mock(side_effect=lambda predicate, *args: predicate())

    def resume(node, **kwargs):
        assert node.paused
        node.pause_requested = False

    monkeypatch.setattr(MODULE.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(MODULE.rclpy, 'spin_once', resume)
    bridge.pause_at_boundary()
    requests = [call.args[1].data for call in bridge.service.call_args_list]
    assert requests == []
    assert not bridge.paused


def test_navigation_wait_yields_to_pause_but_reset_takes_priority(monkeypatch, bridge):
    monkeypatch.setattr(MODULE.Delivery, 'wait', lambda node, predicate, *args: predicate())
    bridge.active = bridge.nav_active = bridge.pause_requested = True
    with pytest.raises(MODULE.NavigationPauseRequested):
        bridge.wait(lambda: False, 'navigation')
    bridge.stop_requested = True
    with pytest.raises(InterruptedError) as error:
        bridge.wait(lambda: False, 'navigation')
    assert not isinstance(error.value, MODULE.NavigationPauseRequested)
    bridge.cleaning_up = True
    assert bridge.wait(lambda: True, 'cleanup')


def test_navigation_pause_cancels_and_settles_then_resumes_the_original_goal(monkeypatch, bridge):
    pose = (0.5, -1.5, 3.14)
    mode = MODULE.Delivery.nav.__globals__['NavigationGoal'].TRANSIT
    calls = []

    def navigate(node, goal, requested_mode):
        assert goal == pose and requested_mode == mode
        assert node.nav_active
        calls.append('navigate')
        if len(calls) == 1:
            node.pause_requested = True
            raise MODULE.NavigationPauseRequested()

    def stop():
        calls.append('cancel and settle')
        bridge.nav_active = False
        bridge.children_stopped = True

    def pause():
        assert not bridge.nav_active and bridge.children_stopped
        calls.append('pause and resume')
        bridge.pause_requested = False

    monkeypatch.setattr(MODULE.Delivery, 'nav', navigate)
    bridge.stop_children = stop
    bridge.pause_at_boundary = pause
    bridge.nav(pose, mode)
    assert calls == ['navigate', 'cancel and settle', 'pause and resume', 'navigate']
    assert not bridge.nav_active


def test_table_approach_pause_requires_fresh_planning_before_more_motion(monkeypatch, bridge):
    from eldercare_delivery.workflow.handoff import PlanningPaused

    bridge.parking_region = {'request_id': 'old-proof'}
    mode = MODULE.Delivery.nav.__globals__['NavigationGoal'].DIRECT
    original_nav = Mock(side_effect=MODULE.NavigationPauseRequested())
    monkeypatch.setattr(MODULE.Delivery, 'nav', original_nav)
    calls = []

    def stop():
        bridge.nav_active = False
        bridge.children_stopped = True
        calls.append('cancel and settle')

    def resume():
        assert not bridge.nav_active and bridge.children_stopped
        bridge.pause_requested = False
        calls.append('pause and resume')

    bridge.stop_children = stop
    bridge.pause_at_boundary = resume
    with pytest.raises(PlanningPaused):
        bridge.nav((0.5, -1.5, 3.14), mode)
    assert original_nav.call_count == 1
    assert calls == ['cancel and settle', 'pause and resume']
    assert not bridge.nav_active


@pytest.mark.parametrize('failure', ['stop', 'reset while paused'])
def test_navigation_pause_failure_never_resubmits_motion(monkeypatch, bridge, failure):
    original_nav = Mock(side_effect=MODULE.NavigationPauseRequested())
    monkeypatch.setattr(MODULE.Delivery, 'nav', original_nav)
    bridge.stop_children = Mock()
    bridge.pause_at_boundary = Mock()
    if failure == 'stop':
        bridge.stop_children.side_effect = RuntimeError('physical stop unconfirmed')
    else:
        bridge.pause_at_boundary.side_effect = InterruptedError('operator reset')
    with pytest.raises((RuntimeError, InterruptedError)):
        bridge.nav((0.5, -1.5, 0.0))
    assert original_nav.call_count == 1
    bridge.service.assert_not_called()


def test_boundary_pause_releases_control_and_confirms_stopping_before_freezing(monkeypatch, bridge):
    bridge.pause_requested = True
    bridge.children_stopped = False
    calls = []

    def stop():
        calls.append('release and settle')
        bridge.children_stopped = True

    bridge.stop_children = stop
    bridge.service.side_effect = lambda name, request: calls.append(request.data)
    bridge.wait = Mock()
    monkeypatch.setattr(MODULE.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(
        MODULE.rclpy, 'spin_once', lambda node, **kwargs: setattr(node, 'pause_requested', False)
    )
    bridge.pause_at_boundary()
    assert calls == ['release and settle']


def test_boundary_pause_never_freezes_when_physical_stop_fails(bridge):
    bridge.pause_requested = True
    bridge.children_stopped = False
    bridge.stop_children = Mock(side_effect=RuntimeError('not stopped'))
    with pytest.raises(RuntimeError, match='not stopped'):
        bridge.pause_at_boundary()
    bridge.service.assert_not_called()


def test_wait_interrupts_task_but_allows_cleanup(monkeypatch, bridge):
    monkeypatch.setattr(MODULE.Delivery, 'wait', lambda node, predicate, *args: predicate())
    bridge.stop_requested = True
    with pytest.raises(InterruptedError):
        bridge.wait(lambda: True, 'task')
    bridge.cleaning_up = True
    assert bridge.wait(lambda: True, 'cleanup')


def test_cleanup_waits_for_grasp_terminal_result_before_reset(bridge):
    bridge.reset_pending = True
    bridge.children_stopped = False
    bridge.grasp_handle = Mock()
    bridge.nav_active = True
    bridge.request_id = 91
    bridge.nav_status = SimpleNamespace(request_id=91, state=MODULE.NavigationStatus.CANCELED)
    bridge.cancel_pub = Mock()
    bridge.wait = Mock()
    handle = bridge.grasp_handle
    bridge.stop_children()
    handle.cancel_goal_async.assert_called_once()
    handle.get_result_async.assert_called_once()
    assert [call.args[1] for call in bridge.wait.call_args_list] == [
        '导航终止确认',
        '抓取取消确认',
        '抓取终止确认',
    ]
    bridge.service.assert_not_called()
    assert bridge.children_stopped
    assert bridge.current_phase == 'ready'


def test_cleanup_timeout_blocks_scene_reset(bridge):
    bridge.reset_pending = True
    bridge.children_stopped = False
    bridge.grasp_handle = Mock()
    bridge.wait = Mock(side_effect=RuntimeError('grasp still active'))
    with pytest.raises(RuntimeError, match='grasp still active'):
        bridge.stop_children()
    bridge.service.assert_not_called()
    assert not bridge.children_stopped


def test_reset_during_grasp_acceptance_cancels_the_late_accepted_goal(bridge):
    bridge.reset_pending = True
    bridge.children_stopped = False
    handle = Mock(accepted=True)
    bridge.grasp_pending = Mock()
    bridge.grasp_pending.result.return_value = handle
    bridge.wait = Mock()
    bridge.stop_children()
    assert [call.args[1] for call in bridge.wait.call_args_list] == [
        '抓取提交确认',
        '抓取取消确认',
        '抓取终止确认',
    ]
    handle.cancel_goal_async.assert_called_once()
    handle.get_result_async.assert_called_once()
    bridge.service.assert_not_called()
    assert bridge.grasp_pending is None


def test_reset_after_rejected_pending_grasp_does_not_cancel_a_nonexistent_goal(bridge):
    bridge.reset_pending = True
    bridge.children_stopped = False
    handle = Mock(accepted=False)
    bridge.grasp_pending = Mock()
    bridge.grasp_pending.result.return_value = handle
    bridge.wait = Mock()
    bridge.stop_children()
    handle.cancel_goal_async.assert_not_called()
    bridge.service.assert_not_called()


def test_navigation_readiness_requires_active_nav2_and_fresh_odometry(bridge):
    bridge.player_ready = Mock(return_value=True)
    bridge.map_received = True
    bridge.received = {
        'odom': time.monotonic(),
        'locomotion': time.monotonic(),
        'localization': time.monotonic(),
    }
    bridge.latest['localization'] = {'state': 'located', 'map_name': 'eldercare'}
    bridge.latest['locomotion'] = {'registered': True, 'source': 'nav2'}
    bridge.nav_pub = Mock()
    bridge.nav_pub.get_subscription_count.return_value = 1
    bridge.nav_lifecycle_clients = {'planner_server': Mock()}
    bridge.nav_lifecycle_seen = {'planner_server': (True, time.monotonic())}
    assert MODULE.DeliveryCoordinator.navigation_ready(bridge)
    bridge.nav_lifecycle_seen['planner_server'] = (False, time.monotonic())
    assert not MODULE.DeliveryCoordinator.navigation_ready(bridge)


@pytest.mark.parametrize(
    'localization,age',
    [
        ({'state': 'idle', 'map_name': 'eldercare'}, 0.0),
        ({'state': 'waiting_for_pose', 'map_name': 'eldercare'}, 0.0),
        ({'state': 'failed', 'map_name': 'eldercare'}, 0.0),
        ({'state': 'located', 'map_name': 'other'}, 0.0),
        ({'state': 'located', 'map_name': 'eldercare'}, 2.0),
    ],
)
def test_paused_cached_odometry_cannot_override_localization_invalidity(bridge, localization, age):
    bridge.player_ready = Mock(return_value=True)
    bridge.map_received = True
    bridge.paused = True
    bridge.received = {
        'odom': time.monotonic() - 10.0,
        'locomotion': time.monotonic(),
        'localization': time.monotonic() - age,
    }
    bridge.latest['odom'] = object()
    bridge.latest['locomotion'] = {'registered': True, 'source': 'nav2'}
    bridge.latest['localization'] = localization
    bridge.nav_pub = Mock()
    bridge.nav_pub.get_subscription_count.return_value = 1
    bridge.nav_lifecycle_clients = {'planner_server': Mock()}
    bridge.nav_lifecycle_seen = {'planner_server': (True, time.monotonic())}
    assert not MODULE.DeliveryCoordinator.navigation_ready(bridge)


@pytest.mark.parametrize(
    'status, age',
    [
        ({}, 0.0),
        ({'registered': False, 'source': 'nav2'}, 0.0),
        ({'registered': 'true', 'source': 'nav2'}, 0.0),
        ({'registered': True, 'source': 'other'}, 0.0),
        ({'registered': True, 'source': 'nav2'}, 2.0),
    ],
)
def test_navigation_readiness_rejects_unconfirmed_or_stale_control_source(bridge, status, age):
    bridge.player_ready = Mock(return_value=True)
    bridge.map_received = True
    bridge.received = {
        'odom': time.monotonic(),
        'locomotion': time.monotonic() - age,
        'localization': time.monotonic(),
    }
    bridge.latest['localization'] = {'state': 'located', 'map_name': 'eldercare'}
    bridge.latest['locomotion'] = status
    bridge.nav_pub = Mock()
    bridge.nav_pub.get_subscription_count.return_value = 1
    bridge.nav_lifecycle_clients = {'planner_server': Mock()}
    bridge.nav_lifecycle_seen = {'planner_server': (True, time.monotonic())}
    assert not MODULE.DeliveryCoordinator.navigation_ready(bridge)


@pytest.mark.parametrize('data', ['null', '[]', 'broken'])
def test_locomotion_status_does_not_accept_malformed_messages(bridge, data):
    bridge.receive = Mock()
    bridge.receive_locomotion_status(SimpleNamespace(data=data))
    bridge.receive.assert_not_called()


def test_locomotion_status_uses_measured_registration_feedback(bridge):
    bridge.receive = Mock()
    bridge.receive_locomotion_status(SimpleNamespace(data='{"registered": true, "source": "nav2"}'))
    bridge.receive.assert_called_once_with('locomotion', {'registered': True, 'source': 'nav2'})


def test_grasp_readiness_requires_images_and_detector_without_frame_age_gate(bridge):
    bridge.player_ready = Mock(return_value=True)
    bridge.detector_ready = True
    bridge.grasp_client = Mock()
    bridge.grasp_client.server_is_ready.return_value = True
    bridge.command = Mock()
    bridge.command.client.server_is_ready.return_value = True
    bridge.latest.update(rgb=object(), depth=object())
    bridge.received = {'rgb': time.monotonic(), 'depth': time.monotonic()}
    assert MODULE.DeliveryCoordinator.manipulation_ready(bridge)
    bridge.received['depth'] -= 2.0
    assert MODULE.DeliveryCoordinator.manipulation_ready(bridge)
    bridge.paused = True
    bridge.latest.update(rgb=object(), depth=object())
    assert MODULE.DeliveryCoordinator.manipulation_ready(bridge)
    bridge.detector_ready = False
    assert not MODULE.DeliveryCoordinator.manipulation_ready(bridge)
    bridge.detector_ready = True
    del bridge.latest['depth']
    assert not MODULE.DeliveryCoordinator.manipulation_ready(bridge)


@pytest.mark.parametrize('target', ['cup', 'medicinebottle', 'medicinebox', 'milk'])
def test_outbound_navigation_folds_initial_arms_before_departure(target):
    delivery = importlib.import_module('eldercare_delivery.workflow.delivery')
    node = delivery_node()
    delivery.run_delivery(node, target)
    node.arm.assert_called_once_with(delivery.INITIAL)
    node.execute_arm.assert_not_called()
    node.execute_hand.assert_not_called()
    assert [call.args for call in node.mode.call_args_list] == [
        ('UPPERBODY_REMOTE_SPLIT',),
        ('STAND_DEFAULT',),
    ]
    assert node.command.execute_hand.call_args.args == ('both', 0.0, 0.0, 1.0)
    assert node.nav.call_args_list[0].args[1] == delivery.NavigationGoal.CLEARANCE
    stage = node.nav.call_args_list[1]
    assert stage.args[0] == delivery.GOALS[target]
    assert stage.args[1] == delivery.NavigationGoal.TRANSIT


@pytest.mark.parametrize('failed_stage', [0, 1])
def test_failed_clearance_or_table_navigation_never_starts_grasp(failed_stage):
    from eldercare_delivery.workflow import delivery

    node = delivery_node()
    node.nav.side_effect = [None] * failed_stage + [RuntimeError('table route failed')]
    with pytest.raises(RuntimeError, match='table route failed'):
        delivery.run_delivery(node, 'cup')
    assert node.nav.call_count == failed_stage + 1
    node.arm.assert_called_once_with(delivery.INITIAL)
    node.grasp.assert_not_called()


def test_handoff_rejection_prevents_submission_of_grasp(monkeypatch):
    import eldercare_delivery.workflow.handoff

    delivery = importlib.import_module('eldercare_delivery.workflow.delivery')

    def rejected(*args):
        raise RuntimeError('no safe grasp parking region')

    monkeypatch.setattr(eldercare_delivery.workflow.handoff, 'approach_for_grasp', rejected)
    node = delivery_node()
    with pytest.raises(RuntimeError, match='no safe grasp parking region'):
        delivery.run_delivery(node, 'medicinebox')
    node.grasp.assert_not_called()


@pytest.mark.parametrize(
    'terminal_state,matching,cleared',
    [
        (5, True, True),
        (4, True, True),
        (2, True, False),
        (5, False, False),
        (None, True, False),
    ],
)
def test_rejected_navigation_keeps_only_nonterminal_request_active(
    monkeypatch, bridge, terminal_state, matching, cleared
):
    from types import SimpleNamespace

    bridge.request_id = 7
    bridge.nav_status = (
        None
        if terminal_state is None
        else SimpleNamespace(request_id=7 if matching else 6, state=terminal_state)
    )
    monkeypatch.setattr(
        MODULE.Delivery, 'nav', Mock(side_effect=RuntimeError('parking region rejected'))
    )
    with pytest.raises(RuntimeError, match='parking region rejected'):
        bridge.nav((0.5, -1.5, 0.0))
    assert bridge.nav_active is not cleared
    assert not bridge.children_stopped


@pytest.mark.parametrize('target', ('cup', 'medicinebottle', 'medicinebox', 'milk'))
def test_oblique_pose_cannot_send_the_original_sdk_grasp_action(monkeypatch, target):
    from nav_msgs.msg import Odometry
    from eldercare_delivery.workflow.handoff import TABLE_HEADINGS

    delivery = importlib.import_module('eldercare_delivery.workflow.delivery')
    placement = importlib.import_module('eldercare_delivery.workflow.placement')
    monkeypatch.setattr(placement, 'wait_arm_tracking', Mock())
    client_factory = Mock()
    monkeypatch.setattr(delivery, 'ActionClient', client_factory)
    odometry = Odometry()
    heading = TABLE_HEADINGS[target] + 0.09
    odometry.pose.pose.orientation.z = math.sin(heading / 2)
    odometry.pose.pose.orientation.w = math.cos(heading / 2)
    node = Mock()
    node.latest = {'control': {'standing': True}, 'odom': odometry}
    node.received = {'odom': time.monotonic()}
    with pytest.raises(RuntimeError, match='禁止抓取'):
        delivery.Delivery.grasp(node, target)
    client_factory.assert_not_called()
    node.arm.assert_not_called()
