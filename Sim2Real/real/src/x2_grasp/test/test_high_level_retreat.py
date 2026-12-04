"""Exercise retreat/settling/cleanup with recorded-style feedback, no robot."""
import importlib.util
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace as NS
import pytest


@pytest.fixture
def controller(monkeypatch):
    clock = NS(now=0.)
    def stub(name, **items):
        mod = ModuleType(name); mod.__dict__.update(items)
        monkeypatch.setitem(sys.modules, name, mod)
    stub('rclpy', ok=lambda: True,
         spin_once=lambda *a, **k: setattr(clock, 'now', clock.now+.02))
    stub('rclpy.qos', QoSProfile=object, ReliabilityPolicy=object)
    stub('nav_msgs.msg', Odometry=object)
    stub('aimdk_msgs.msg', JointStateArray=object, McCommonState=object,
         McLocomotionVelocity=object, McInputAction=NS(INPUTACTION_ADD=1001, INPUTACTION_ENABLE=2001, INPUTACTION_DELETE=1003))
    stub('aimdk_msgs.srv', SetMcInputSource=object, GetMcAction=object)
    spec = importlib.util.spec_from_file_location('x2_grasp._retreat_adapter_test',
        Path(__file__).parents[1]/'x2_grasp/high_level_retreat.py')
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    mod.time = NS(monotonic=lambda: clock.now)
    obj = mod.HighLevelRetreat.__new__(mod.HighLevelRetreat)
    obj.source = 'own'; obj.registered = obj.active = False; obj.fault = None
    obj.node = NS(cfg=dict(retreat_distance=.5, retreat_speed=.8, retreat_timeout=30.),
        stopping=False, log=lambda _: None, wait=lambda predicate,*a: predicate())
    obj.preflight = obj.standing = lambda: None
    obj.wait_for_navigation_feedback = lambda: None
    obj.stable_start = lambda _: (0., 0., 0.)
    obj.health = lambda: None
    obj.measured_speed = lambda: 0.
    state = NS(progress=0., turn=0., lateral=0., events=[], ticks=0, stuck=False, fail=None)
    obj.node.switch_mode = lambda _: None
    obj.pose = lambda: (-state.progress, state.lateral, state.turn)
    obj.leg_position = lambda: (-state.progress, state.lateral)
    obj.samples = {'mc': (NS(input_source=NS(name='own'), action_info=NS(
        action_desc='STAND_DEFAULT', status=NS(value=100))), 0., 0.), 'odom': (None,0.,0.)}
    obj.input_action = lambda value: state.events.append(('input', value))
    obj.send = lambda value: state.events.append(('speed', value))
    # Similar to the field stop: the robot continues to settle after zero.
    trace = [0., .035, .076, .113, .177, .27, .32, .42, .50, .52]
    def tick(_):
        clock.now += .1; state.ticks += 1
        state.progress = 0. if state.stuck else trace[min(state.ticks-1, len(trace)-1)]
        obj.samples['odom'] = (None, clock.now, clock.now)
        if state.fail and state.ticks == 3: raise RuntimeError(state.fail)
    obj.tick = tick
    return obj, state, clock


def test_navigation_handoff_requires_settled_final_distance(controller):
    obj, state, clock = controller
    obj.run(NS(map_id=1))
    assert state.progress == .52 and clock.now >= 3
    assert [v for kind,v in state.events if kind=='input'] == [1001,2001,1003]
    assert not obj.registered and not obj.active
    speeds = [v for kind,v in state.events if kind=='speed']
    assert any(v<0 for v in speeds) and speeds[-1]==0


@pytest.mark.parametrize('error', ['Stale odom feedback', 'Another input sent velocity', 'Retreat interrupted'])
def test_fault_always_zeroes_and_deletes_own_input(controller, error):
    obj, state, _ = controller; state.fail=error
    with pytest.raises(RuntimeError, match=error): obj.run(NS(map_id=1))
    assert state.events[-1] == ('input',1003)
    assert ('speed',0) in state.events and not obj.registered


def test_no_progress_never_claims_success(controller):
    obj, state, _ = controller; state.stuck=True
    with pytest.raises(TimeoutError, match='no progress'): obj.run(NS(map_id=1))
    assert state.events[-1] == ('input',1003)


def test_stop_short_does_not_continue_to_navigation(controller):
    obj, state, _ = controller
    original=obj.tick
    def tick(d):
        original(d)
        state.progress=min(state.progress,.30)
        state.turn=.23
    obj.tick=tick
    with pytest.raises(RuntimeError, match='navigation blocked'): obj.run(NS(map_id=1))
    assert state.events[-1] == ('input',1003)


def timed_fixture(controller, *, moving=True):
    obj, state, clock = controller
    obj.node.cfg['retreat_duration'] = 1.0
    timed_commands = []
    original_send = obj.send
    def send(v):
        timed_commands.append((clock.now, v))
        original_send(v)
    obj.send = send
    def tick(_):
        clock.now += .1
        state.progress = min(.2, clock.now * .1) if moving else 0.
        obj.samples['odom'] = (None, clock.now, clock.now)
    obj.tick = tick
    return obj, state, clock, timed_commands


@pytest.mark.parametrize("duration", [1.0, 2.0, 3.0])
def test_timed_retreat_sends_fixed_speed_until_deadline_then_zero_and_releases(controller, duration):
    obj, state, clock, commands = timed_fixture(controller)
    obj.node.cfg['retreat_duration'] = duration
    obj.run(NS(map_id=1))
    assert 0 < state.progress <= .2
    nonzero = [(t,v) for t,v in commands if v]
    assert nonzero and all(t < duration for t,v in nonzero)
    assert all(v == -.8 for t,v in nonzero)
    assert all(v == 0 for t,v in commands if t >= duration)
    assert clock.now >= duration + .99  # One second of zero, not odometry settling.
    assert state.events[-1] == ('input',1003)


def test_timed_completion_does_not_claim_measured_motion(controller):
    obj, state, _, _ = timed_fixture(controller, moving=False)
    messages = []
    obj.node.log = messages.append
    obj.run(NS(map_id=1))
    assert state.progress == 0
    assert messages[-1].endswith('actual distance was not measured')
    assert state.events[-1] == ('input',1003)


def test_timed_retreat_does_not_ignore_feedback_faults(controller):
    obj, state, _, _ = timed_fixture(controller)
    def tick(_): raise RuntimeError('Stale mc feedback')
    obj.tick = tick
    with pytest.raises(RuntimeError, match='Stale mc'):
        obj.run(NS(map_id=1))
    assert ('speed', 0) in state.events
    assert state.events[-1] == ('input',1003)


def test_timed_retreat_known_fault_never_sends_backward_command(controller):
    obj, state, _, _ = timed_fixture(controller)
    obj.fault = 'Arm fault or invalid telemetry'
    obj.health = lambda: type(obj).health(obj)
    with pytest.raises(RuntimeError, match='Arm fault'):
        obj.run(NS(map_id=1))
    assert not any(v < 0 for kind, v in state.events if kind == 'speed')
    assert ('speed', 0) in state.events
    assert state.events[-1] == ('input', 1003)


def test_timed_retreat_ignores_geometry_and_distance_braking(controller):
    obj, state, _, commands = timed_fixture(controller)
    obj.node.cfg['retreat_duration'] = 3.0
    original = obj.tick
    def tick(destination):
        original(destination)
        state.progress = 2.4
        state.lateral = .3
        state.turn = .5
    obj.tick = tick
    def forbidden():
        raise AssertionError('Timed retreat must not inspect odometry')
    obj.pose = obj.leg_position = obj.measured_speed = forbidden
    obj.run(NS(map_id=1))
    assert all(v == -.8 for _, v in commands if v)
    assert commands[-1][1] == 0
    assert not obj.registered


def test_timed_retreat_lost_input_stops_and_releases(controller):
    obj, state, _, _ = timed_fixture(controller)
    original = obj.tick
    def tick(destination):
        original(destination)
        obj.samples['mc'][0].input_source.name = 'other'
    obj.tick = tick
    with pytest.raises(RuntimeError, match='Lost velocity input ownership'):
        obj.run(NS(map_id=1))
    assert ('speed', 0) in state.events
    assert state.events[-1] == ('input', 1003)


def test_timed_retreat_cancel_stops_and_releases(controller):
    obj, state, _, _ = timed_fixture(controller)
    original = obj.tick
    def tick(destination):
        original(destination)
        obj.node.stopping = True
    obj.tick = tick
    with pytest.raises(RuntimeError, match='Retreat interrupted'):
        obj.run(NS(map_id=1))
    assert ('speed', 0) in state.events
    assert state.events[-1] == ('input', 1003)


def test_timed_health_does_not_require_odometry_or_source_clock_age(controller):
    obj, _, clock = controller
    obj.node.cfg['retreat_duration'] = 3.0
    clock.now = 10.0
    mc = obj.samples['mc'][0]
    obj.samples = {'mc': (mc, 10.0, 0.0), 'arm': (None, 10.0, 0.0)}
    type(obj).health(obj)
    obj.samples['mc'] = (mc, 9.4, 0.0)
    with pytest.raises(RuntimeError, match='Stale mc'):
        type(obj).health(obj)


def test_timed_health_detects_control_mode_change_while_active(controller):
    obj, _, clock = controller
    obj.node.cfg['retreat_duration'] = 3.0
    obj.samples['arm'] = (None, clock.now, 0.0)
    obj.samples['mc'][0].action_info.action_desc = 'UPPERBODY_REMOTE_SPLIT'
    type(obj).health(obj)  # Preflight runs before the workflow's mode switch.
    obj.active = True
    with pytest.raises(RuntimeError, match='Unexpected retreat mode: UPPERBODY_REMOTE_SPLIT/100'):
        type(obj).health(obj)


@pytest.mark.parametrize("mode", ["STAND_DEFAULT", "LOCOMOTION_DEFAULT"])
@pytest.mark.parametrize("status", [100, 200])
def test_timed_health_accepts_standing_and_walking_running_or_transition(controller, mode, status):
    obj, _, clock = controller
    obj.node.cfg['retreat_duration'] = 3.0
    obj.active = True
    obj.samples['arm'] = (None, clock.now, 0.0)
    info = obj.samples['mc'][0].action_info
    info.action_desc, info.status.value = mode, status
    type(obj).health(obj)


@pytest.mark.parametrize("mode,status", [("SOFT_EMERGENCY_STOP", 100), ("PASSIVE_DEFAULT", 100),
                                        ("RUN_DEFAULT", 100), ("LOCOMOTION_DEFAULT", 0),
                                        ("LOCOMOTION_DEFAULT", 300)])
def test_timed_health_preserves_existing_unknown_mode_or_status_failure(controller, mode, status):
    obj, _, clock = controller
    obj.node.cfg['retreat_duration'] = 3.0
    obj.active = True
    obj.samples['arm'] = (None, clock.now, 0.0)
    info = obj.samples['mc'][0].action_info
    info.action_desc, info.status.value = mode, status
    with pytest.raises(RuntimeError, match=f'Unexpected retreat mode: {mode}/{status}'):
        type(obj).health(obj)


@pytest.mark.parametrize("duration", [1.0, 3.0])
def test_timed_walking_transition_does_not_interrupt_or_extend_command_window(controller, duration):
    obj, state, clock, commands = timed_fixture(controller)
    obj.node.cfg['retreat_duration'] = duration
    obj.health = lambda: type(obj).health(obj)
    obj.samples['arm'] = (None, clock.now, 0.0)
    original = obj.tick

    def tick(destination):
        original(destination)
        message = obj.samples['mc'][0]
        message.action_info.action_desc = 'LOCOMOTION_DEFAULT'
        message.action_info.status.value = 200 if clock.now < .4 else 100
        obj.samples['mc'] = (message, clock.now, clock.now)
        obj.samples['arm'] = (None, clock.now, clock.now)

    obj.tick = tick
    events = []

    def switch_mode(mode):
        assert not obj.active and not obj.registered
        assert state.events[-1] == ('input', 1003)
        events.append(mode)

    obj.node.switch_mode = switch_mode
    obj.standing = lambda: events.append('standing_readback')
    obj.wait_for_navigation_feedback = lambda: events.append('feedback')
    obj.run(NS(map_id=1))
    assert events == ['standing_readback', 'STAND_DEFAULT', 'standing_readback', 'feedback']
    assert all(command == -.8 and sent_at < duration for sent_at, command in commands if command)
    assert duration + .99 <= clock.now < duration + 1.2


def test_timed_failed_standing_switch_does_not_claim_handoff_complete(controller):
    obj, state, _, _ = timed_fixture(controller)
    messages = []
    obj.node.log = messages.append

    def switch_mode(_):
        assert not obj.active and not obj.registered
        raise RuntimeError('Official mode switch rejected')

    obj.node.switch_mode = switch_mode
    obj.wait_for_navigation_feedback = lambda: pytest.fail('Failed switch must not complete handoff')
    with pytest.raises(RuntimeError, match='Official mode switch rejected'):
        obj.run(NS(map_id=1))
    assert state.events[-1] == ('input', 1003)
    assert ('speed', 0) in state.events
    assert not any('handoff complete' in message for message in messages)


def test_timed_preflight_only_requires_control_feedback_and_velocity_receiver(controller):
    obj, _, clock = controller
    obj.node.cfg['retreat_duration'] = 3.0
    obj.samples['arm'] = (None, clock.now, 0.0)
    obj.samples.pop('odom')
    obj.samples['mc'][0].speed_status = NS(forward_bounds=NS(min_value=-.8))
    obj.client = NS(service_is_ready=lambda: True)
    obj.pub = NS(get_subscription_count=lambda: 1)
    obj.health = lambda: type(obj).health(obj)
    def forbidden():
        raise AssertionError('Timed preflight must not inspect odometry')
    obj.pose = obj.leg_position = forbidden
    type(obj).preflight(obj)


def test_timed_tick_checks_restorer_without_polling_localization(controller):
    obj, state, clock = controller
    obj.node.cfg['retreat_duration'] = 3.0
    obj.samples['arm'] = (None, clock.now, 0.0)
    obj.samples.pop('odom')
    obj.health = lambda: type(obj).health(obj)
    def forbidden(*args, **kwargs):
        raise AssertionError('Timed command must not wait for SLAM state')
    obj.node.check_state = forbidden
    obj.node.rc_session = NS(check=lambda: state.events.append(('restorer', True)))
    type(obj).tick(obj, NS(map_id=1))
    assert state.events == [('restorer', True)]


@pytest.mark.parametrize("key", ["odom", "leg", "mc", "arm"])
@pytest.mark.parametrize("age,accepted", [(0.254, True), (0.5, True), (0.501, False), (0.524, False)])
@pytest.mark.parametrize("field", ["source", "receipt"])
def test_feedback_half_second_boundary(controller, key, age, accepted, field):
    obj, _, clock = controller
    clock.now = 10.
    obj.node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=10_000_000_000))
    obj.samples = {k: (None, 10., 10.) for k in ("odom", "leg", "mc", "arm")}
    obj.samples[key] = (None, 10.-age if field == "receipt" else 10.,
                        10.-age if field == "source" else 10.)
    if accepted:
        type(obj).health(obj)
    else:
        with pytest.raises(RuntimeError, match="Stale"):
            type(obj).health(obj)


@pytest.fixture
def feedback_waiter(controller):
    retreat, state, clock = controller
    clock.now = 10.0
    mc_message = retreat.samples['mc'][0]
    retreat.samples = {key: (mc_message, clock.now, clock.now)
                       for key in ("odom", "leg", "mc", "arm")}
    retreat.node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=int(clock.now * 1e9)))
    retreat.health = lambda: type(retreat).health(retreat)
    state.refresh_at = 10.15
    state.refresh_keys = set(retreat.samples)
    state.wait_started = None

    def wait(predicate, seconds, label):
        state.wait_started = clock.now
        deadline = clock.now + seconds
        while not predicate():
            if retreat.node.stopping:
                raise RuntimeError("Sequence interrupted")
            if clock.now >= deadline:
                raise TimeoutError(label)
            clock.now += .05
            if clock.now >= state.refresh_at:
                for key in state.refresh_keys:
                    message = retreat.samples[key][0]
                    retreat.samples[key] = (message, clock.now, clock.now)

    retreat.node.wait = wait
    return retreat, state, clock


def test_navigation_feedback_waits_for_new_samples_even_if_cache_is_healthy(feedback_waiter):
    retreat, state, clock = feedback_waiter
    type(retreat).wait_for_navigation_feedback(retreat)
    assert clock.now >= state.refresh_at
    assert not state.events


def test_navigation_feedback_recovers_from_recorded_524ms_delay(feedback_waiter):
    retreat, state, clock = feedback_waiter
    retreat.samples['odom'] = (None, clock.now, clock.now - .524)
    type(retreat).wait_for_navigation_feedback(retreat)
    assert .15 <= clock.now - state.wait_started < 3.0
    assert not state.events


@pytest.mark.parametrize("missing_key", ["odom", "leg", "mc", "arm"])
def test_navigation_feedback_times_out_if_any_stream_stays_stale(feedback_waiter, missing_key):
    retreat, state, clock = feedback_waiter
    state.refresh_keys.remove(missing_key)
    with pytest.raises(TimeoutError, match="Fresh stationary feedback unavailable"):
        type(retreat).wait_for_navigation_feedback(retreat)
    assert 3.0 <= clock.now - state.wait_started < 3.1
    assert not state.events


def test_navigation_feedback_fault_is_not_retried(feedback_waiter):
    retreat, state, clock = feedback_waiter
    retreat.fault = "Arm fault or invalid telemetry"
    with pytest.raises(RuntimeError, match="Arm fault"):
        type(retreat).wait_for_navigation_feedback(retreat)
    assert clock.now == 10.0
    assert not state.events


@pytest.mark.parametrize("attribute", ["active", "registered"])
def test_navigation_feedback_never_waits_with_live_retreat_input(feedback_waiter, attribute):
    retreat, state, _ = feedback_waiter
    setattr(retreat, attribute, True)
    with pytest.raises(RuntimeError, match="Release the retreat input"):
        type(retreat).wait_for_navigation_feedback(retreat)
    assert state.wait_started is None
    assert not state.events


def test_navigation_feedback_requires_stationary_robot(feedback_waiter):
    retreat, state, _ = feedback_waiter
    retreat.measured_speed = lambda: .04
    with pytest.raises(TimeoutError, match="Fresh stationary feedback unavailable"):
        type(retreat).wait_for_navigation_feedback(retreat)
    assert not state.events


def test_navigation_feedback_rejects_changed_mc_mode(feedback_waiter):
    retreat, state, _ = feedback_waiter
    retreat.samples['mc'][0].action_info.action_desc = 'UPPERBODY_REMOTE_SPLIT'
    with pytest.raises(RuntimeError, match="Standing handoff not confirmed"):
        type(retreat).wait_for_navigation_feedback(retreat)
    assert not state.events


def test_navigation_feedback_wait_is_cancelable(feedback_waiter):
    retreat, state, _ = feedback_waiter
    retreat.node.stopping = True
    with pytest.raises(RuntimeError, match="interrupted"):
        type(retreat).wait_for_navigation_feedback(retreat)
    assert not state.events


def test_timed_navigation_handoff_only_requires_fresh_control_feedback(feedback_waiter):
    retreat, state, clock = feedback_waiter
    retreat.node.cfg['retreat_duration'] = 3.0
    retreat.samples = {k: v for k, v in retreat.samples.items() if k in ('mc', 'arm')}
    state.refresh_keys = set(retreat.samples)
    def forbidden():
        raise AssertionError('Timed handoff must not inspect odometry')
    retreat.pose = retreat.leg_position = retreat.measured_speed = forbidden
    type(retreat).wait_for_navigation_feedback(retreat)
    assert clock.now >= state.refresh_at
    assert not state.events
