"""Exercise the real adapter with a simulated clock and ROS transports.

These tests do not replace validation with the installed AimDK message classes.
"""
import copy
import importlib.util
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace as NS

import pytest

from x2_grasp.grasp_navigation import Destination


def request():
    return NS(header=NS(), target_pose=NS(header=NS(), pose=NS(position=NS(), orientation=NS())))


request.TASK_TYPE_DIRECT_NAVI_TO_RELATIVE = 7


@pytest.fixture
def adapter(monkeypatch):
    def module(name, **attributes):
        obj = ModuleType(name)
        obj.__dict__.update(attributes)
        monkeypatch.setitem(sys.modules, name, obj)
    clock = NS(now=0.0)
    module("rclpy", ok=lambda: True, spin_once=lambda *a, **k: setattr(clock, "now", clock.now + 0.25))
    module("rclpy.action", ActionClient=object)
    module("rclpy.node", Node=object)
    module("rclpy.qos", QoSProfile=object, ReliabilityPolicy=object, DurabilityPolicy=object)
    module("rclpy.signals", SignalHandlerOptions=NS(NO=0))
    module("action_msgs.msg", GoalStatus=NS(STATUS_SUCCEEDED=4))
    module("std_msgs.msg", String=NS)
    module("aimdk_msgs.msg", PncTaskRequest=request, PncTaskResponse=object, TaskMasterState=object)
    module("aimdk_msgs.srv", **{name: NS(Request=lambda: NS(header=NS(), command=NS())) for name in
                                ("GetAllJointState", "GetMcAction", "GetStoredMapByName", "SetMcAction")})
    module("x2_grasp.action", Grasp=NS(Goal=NS))
    spec = importlib.util.spec_from_file_location("x2_grasp._navigation_adapter_test",
        Path(__file__).parents[1] / "x2_grasp/grasp_navigation_node.py")
    loaded = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(loaded)
    # Do not monkeypatch the global time module used by pytest.
    loaded.time = NS(monotonic=lambda: clock.now, time_ns=lambda: 1234567890000000)
    node = loaded.GraspNavigation.__new__(loaded.GraspNavigation)
    node.cfg = dict(max_forward_speed=0.2, target_radius=0.25, navigation_timeout=20.0,
                    retreat_distance=0.5, retreat_speed=0.15, retreat_timeout=30.0)
    node.walker = NS(cleanup=lambda: None)
    node.walking = False
    node.last_nav_task_id = 0
    node.stopping = False
    node.nav_reply = node.nav_error = node.nav_request = None
    node.nav_status = None
    node.nav_active = False
    node.grasp_goal = node.grasp_send = node.grasp_result = None
    node.log = lambda _: None
    node.get_logger = lambda: NS(warning=lambda _: None)
    node.get_clock = lambda: NS(now=lambda: NS(to_msg=lambda: NS(sec=1234, nanosec=0)))
    node.check_state = lambda *a, **k: None
    published = []
    node.nav_pub = NS(publish=lambda msg: published.append(copy.deepcopy(msg)))
    return node, clock, published, loaded


def test_real_adapter_builds_official_request_and_finishes(adapter):
    node, _, sent, _ = adapter
    def publish(msg):
        sent.append(copy.deepcopy(msg))
        node.on_navigation(NS(task_type=2, task_id=msg.task_id, map_id=msg.map_id, task_status=4))
    node.nav_pub.publish = publish
    node.navigate(Destination(456, 12, 1.0, -2.0, 0.0))
    assert len(sent) == 1
    req = sent[0]
    assert (req.task_type, req.task_request, req.pnc_mode, req.map_id) == (2, 1, 0, 456)
    assert req.target_pose.header.frame_id == "map"
    assert (req.target_pose.pose.position.x, req.target_pose.pose.position.y) == (1.0, -2.0)
    assert req.target_pose.pose.orientation.w == 1.0
    assert not node.nav_active
    node.cleanup_motion()
    assert len(sent) == 1


def test_local_planning_failure_allows_official_recovery_without_stop_or_restart(adapter):
    node, clock, sent, loaded = adapter
    statuses = iter([17, 17, 20, 21, 1, 4])
    logs = []
    node.log = logs.append

    def spin(*args, **kwargs):
        clock.now += 0.25
        node.on_navigation(NS(task_type=2, task_id=node.nav_request.task_id,
                              map_id=456, task_status=next(statuses)))
        assert node.nav_error is None

    loaded.rclpy.spin_once = spin
    node.navigate(Destination(456, 12, 1.0, 2.0, 0.0))
    node.cleanup_motion()
    assert [message.task_request for message in sent] == [1]
    assert not node.nav_active
    assert clock.now == 1.5
    assert sum("status=17" in message for message in logs) == 1
    assert any("RUNNING after recovery" in message for message in logs)


@pytest.mark.parametrize("outcome", ["timeout", "failed", "recovery_timeout", "interrupt"])
def test_recovery_still_obeys_original_timeout_failure_and_cancellation(adapter, outcome):
    node, clock, sent, loaded = adapter
    node.cfg["navigation_timeout"] = 12.0

    def spin(*args, **kwargs):
        clock.now += 0.25
        if not node.nav_active or node.nav_request.task_request != 1:
            return
        status = 17
        if clock.now >= 0.5:
            if outcome == "failed":
                status = 2
            elif outcome == "recovery_timeout":
                status = 22
            elif outcome == "interrupt":
                node.stopping = True
        node.on_navigation(NS(task_type=2, task_id=node.nav_request.task_id,
                              map_id=456, task_status=status))

    loaded.rclpy.spin_once = spin
    expected = "Official navigation timeout" if outcome == "timeout" else (
        "interrupted" if outcome == "interrupt" else f"status={2 if outcome == 'failed' else 22}")
    with pytest.raises((RuntimeError, TimeoutError), match=expected):
        node.navigate(Destination(456, 12, 1.0, 2.0, 0.0))
    if outcome == "timeout":
        assert clock.now == 12.0
        assert node.nav_error is None
    node.cleanup_motion()
    assert [message.task_request for message in sent] == [1, 2, 2, 2]
    assert len({(message.task_id, message.map_id) for message in sent}) == 1


def test_foreign_recovery_does_not_acknowledge_or_log_current_task(adapter):
    node, _, _, _ = adapter
    logs = []
    node.log = logs.append
    node.nav_active = True
    node.nav_request = NS(task_type=2, task_id=123, map_id=456)
    node.on_navigation(NS(task_type=2, task_id=124, map_id=456, task_status=17))
    assert node.nav_reply is node.nav_status is node.nav_error is None
    assert not logs


@pytest.mark.parametrize("failure", ["no_ack", "failed", "stale_completion", "lost_localization", "interrupt", "total_timeout"])
def test_navigation_abort_stops_only_own_task_without_retrying_start(adapter, failure):
    node, clock, sent, _ = adapter
    def publish(msg):
        sent.append(copy.deepcopy(msg))
        if msg.task_request != 1:
            return
        if failure in ("failed", "stale_completion", "total_timeout"):
            node.on_navigation(NS(task_type=2, task_id=msg.task_id + (failure == "stale_completion"),
                                  map_id=msg.map_id, task_status=2 if failure == "failed" else (1 if failure == "total_timeout" else 4)))
    node.nav_pub.publish = publish
    def state(*a, **k):
        if failure == "lost_localization":
            raise RuntimeError("lost localization")
        if failure == "interrupt" and clock.now >= 0.5:
            node.stopping = True
    node.check_state = state
    with pytest.raises((RuntimeError, TimeoutError)):
        node.navigate(Destination(456, 12, 1.0, 2.0, 0.0))
    node.cleanup_motion()
    assert [msg.task_request for msg in sent] == [1, 2, 2, 2]
    assert len({(msg.task_id, msg.map_id) for msg in sent}) == 1


def test_interrupt_blocks_even_an_already_ready_operation(adapter):
    node, _, _, _ = adapter
    node.stopping = True
    with pytest.raises(RuntimeError, match="interrupted"):
        node.wait(lambda: True, 1.0, "test")


def test_navigation_preflight_waits_for_delayed_dds_discovery(adapter):
    node, clock, _, _ = adapter
    node.nav_pub.get_subscription_count = lambda: int(clock.now >= 1.0)
    node.count_publishers = lambda _: int(clock.now >= 2.0)
    node.check_ready(Destination(456, 12, 1.0, 2.0, 0.0))
    assert clock.now >= 2.0


def test_navigation_preflight_times_out_if_pnc_remains_absent(adapter):
    node, _, _, _ = adapter
    node.nav_pub.get_subscription_count = lambda: 0
    node.count_publishers = lambda _: 0
    with pytest.raises(TimeoutError, match="endpoints"):
        node.check_ready(Destination(456, 12, 1.0, 2.0, 0.0))


@pytest.mark.parametrize("feedback_timeout", [False, True])
def test_post_retreat_gate_waits_for_fresh_feedback_before_navigation(adapter, feedback_timeout):
    node, _, sent, _ = adapter
    node.walking = True
    node.nav_pub.get_subscription_count = lambda: 1
    node.count_publishers = lambda _: 1
    events = []

    def feedback():
        events.append("feedback")
        if feedback_timeout:
            raise TimeoutError("Fresh stationary feedback unavailable")

    node.walker.wait_for_navigation_feedback = feedback
    node.check_state = lambda *args, **kwargs: events.append("state")
    destination = Destination(456, 12, 1.0, 2.0, 0.0)
    if feedback_timeout:
        with pytest.raises(TimeoutError, match="Fresh stationary feedback unavailable"):
            node.check_ready(destination)
        assert events == ["feedback"]
        assert not sent
    else:
        node.check_ready(destination)
        assert events == ["feedback", "state"]

        def publish(message):
            sent.append(copy.deepcopy(message))
            node.on_navigation(NS(task_type=2, task_id=message.task_id,
                                  map_id=message.map_id, task_status=4))

        node.nav_pub.publish = publish
        node.navigate(destination)
        assert len(sent) == 1
        assert sent[0].task_request == 1
        assert sent[0].task_type == 2


def test_joint_reply_uses_actual_sdk_shape_without_header(adapter):
    node, _, _, loaded = adapter
    node.joints = object()
    joints = [NS(name=name, position=0.0, velocity=0.0, effort=0.0, error_code=0)
              for name in loaded.ARM_POS_ORDER]
    node.call = lambda *args: NS(arm_joints=joints)
    assert len(node.read_joints()) == 14
    joints[0].error_code = 32
    with pytest.raises(RuntimeError, match="fault"):
        node.read_joints()


def test_mode_rejection_is_not_treated_as_handoff_success(adapter):
    node, _, _, _ = adapter
    node.get_mode, node.set_mode = object(), object()
    node.read_joints = lambda: None
    def call(client, _request):
        if client is node.get_mode:
            return NS(header=NS(code=0), info=NS(action_desc="UPPERBODY_REMOTE_SPLIT", status=NS(value=100)))
        return NS(response=NS(header=NS(code=0), status=NS(value=0)))
    node.call = call
    with pytest.raises(RuntimeError, match="rejected"):
        node.switch_mode("STAND_DEFAULT")


@pytest.fixture
def mode_adapter(adapter):
    node, clock, _, _ = adapter
    state = NS(action_desc="UPPERBODY_REMOTE_SPLIT", status=NS(value=100))
    requests = []
    node.get_mode, node.set_mode = object(), object()
    node.read_joints = lambda: None

    def call(client, req):
        if client is node.get_mode:
            return NS(header=NS(code=0), info=copy.deepcopy(state))
        requests.append((clock.now, copy.deepcopy(req)))
        return NS(response=NS(header=NS(code=9), status=NS(value=2),
                              message="当前动作正在播放"))

    node.call = call
    return node, clock, state, requests


def test_mode_busy_retries_then_confirms_readback(mode_adapter):
    node, clock, state, requests = mode_adapter
    previous = node.call

    def call(client, req):
        reply = previous(client, req)
        if client is node.set_mode and len(requests) == 3:
            reply.response.header.code = 0
            reply.response.status.value = 1
            state.action_desc = "STAND_DEFAULT"
        return reply

    node.call = call
    node.switch_mode("STAND_DEFAULT")
    assert len(requests) == 3
    assert clock.now == 1.0
    assert all(req.source == "x2_arm" and req.header.stamp.sec == 1234
               and req.command.action_desc == "STAND_DEFAULT" for _, req in requests)


def test_persistent_mode_busy_is_bounded_and_keeps_official_reason(mode_adapter):
    node, clock, _, requests = mode_adapter
    with pytest.raises(TimeoutError, match="code=9, status=2, message=当前动作正在播放"):
        node.switch_mode("STAND_DEFAULT")
    assert clock.now == 15.0
    assert len(requests) == 30
    assert all(later[0] - earlier[0] >= 0.5
               for earlier, later in zip(requests, requests[1:]))


@pytest.mark.parametrize("code,status", [(0, 0), (2, 2), (4, 2), (6, 2), (8, 2), (10, 2), (102, 2)])
def test_other_mode_rejections_are_not_retried(mode_adapter, code, status):
    node, clock, _, requests = mode_adapter
    previous = node.call

    def call(client, req):
        reply = previous(client, req)
        if client is node.set_mode:
            reply.response.header.code = code
            reply.response.status.value = status
        return reply

    node.call = call
    with pytest.raises(RuntimeError, match=f"code={code}, status={status}"):
        node.switch_mode("STAND_DEFAULT")
    assert len(requests) == 1
    assert clock.now == 0.0


@pytest.mark.parametrize("status", [200, 300])
def test_mode_transition_is_polled_without_reissuing_command(mode_adapter, status):
    node, clock, state, requests = mode_adapter
    state.status.value = status
    previous = node.call

    def call(client, req):
        if clock.now >= 1.0:
            state.action_desc, state.status.value = "STAND_DEFAULT", 100
        return previous(client, req)

    node.call = call
    node.switch_mode("STAND_DEFAULT")
    assert clock.now == 1.0
    assert not requests


def test_mode_retry_stops_if_joint_fault_appears(mode_adapter):
    node, clock, _, requests = mode_adapter

    def joints():
        if clock.now > 0:
            raise RuntimeError("Arm joint fault")

    node.read_joints = joints
    with pytest.raises(RuntimeError, match="joint fault"):
        node.switch_mode("STAND_DEFAULT")
    assert len(requests) == 1


def test_mode_retry_is_cancelable(mode_adapter, adapter):
    node, clock, _, requests = mode_adapter
    loaded = adapter[3]

    def spin(*args, **kwargs):
        clock.now += 0.25
        node.stopping = True

    loaded.rclpy.spin_once = spin
    with pytest.raises(RuntimeError, match="interrupted"):
        node.switch_mode("STAND_DEFAULT")
    assert len(requests) == 1


def test_already_running_mode_sends_no_request(mode_adapter):
    node, _, state, requests = mode_adapter
    state.action_desc = "STAND_DEFAULT"
    node.switch_mode("STAND_DEFAULT")
    assert not requests


def test_accepted_mode_switch_requires_running_readback_without_resending(mode_adapter):
    node, clock, _, requests = mode_adapter
    previous = node.call

    def call(client, req):
        reply = previous(client, req)
        if client is node.set_mode:
            reply.response.header.code, reply.response.status.value = 0, 1
        return reply

    node.call = call
    with pytest.raises(TimeoutError, match="did not reach RUNNING"):
        node.switch_mode("STAND_DEFAULT")
    assert clock.now == 15.0
    assert len(requests) == 1


def test_unsupported_mode_is_not_sent(mode_adapter):
    node, _, _, requests = mode_adapter
    with pytest.raises(ValueError, match="Unsupported mode"):
        node.switch_mode("PASSIVE_DEFAULT")
    assert not requests


@pytest.mark.parametrize("initial_status", [100, 200])
def test_walking_can_switch_back_to_standing_using_existing_mode_handshake(mode_adapter, initial_status):
    node, clock, state, requests = mode_adapter
    state.action_desc, state.status.value = 'LOCOMOTION_DEFAULT', initial_status
    previous = node.call

    def call(client, req):
        if client is node.get_mode and clock.now >= .5:
            state.status.value = 100
        reply = previous(client, req)
        if client is node.set_mode:
            reply.response.header.code, reply.response.status.value = 0, 1
            state.action_desc, state.status.value = 'STAND_DEFAULT', 100
        return reply

    node.call = call
    node.switch_mode('STAND_DEFAULT')
    assert len(requests) == 1
    assert requests[0][1].command.action_desc == 'STAND_DEFAULT'
    assert clock.now == (0.0 if initial_status == 100 else .5)


@pytest.mark.parametrize("desired", ['LOCOMOTION_DEFAULT', 'UPPERBODY_REMOTE_SPLIT'])
def test_walking_handoff_does_not_expand_requested_mode_targets(mode_adapter, desired):
    node, _, state, requests = mode_adapter
    state.action_desc = 'LOCOMOTION_DEFAULT'
    with pytest.raises((ValueError, RuntimeError), match='Unsupported mode|Unexpected mode'):
        node.switch_mode(desired)
    assert not requests


def test_repeated_navigation_uses_distinct_ids_and_ignores_old_finish(adapter):
    node, clock, sent, loaded = adapter
    destination = Destination(456, 12, 1.0, 2.0, .8)
    def publish(msg):
        sent.append(copy.deepcopy(msg))
        old = sent[0]
        node.on_navigation(NS(task_type=2, task_id=old.task_id, map_id=456, task_status=4))
        if len(sent) > 1:
            assert node.nav_reply is None
    node.nav_pub.publish = publish
    node.navigate(destination)
    def spin(*args, **kwargs):
        clock.now += .25
        node.on_navigation(NS(task_type=2, task_id=node.nav_request.task_id, map_id=456, task_status=4))
    loaded.rclpy.spin_once = spin
    node.navigate(destination)
    assert sent[1].task_id > sent[0].task_id
    assert len(sent) == 2 and not node.nav_active


def test_retreat_uses_velocity_adapter_and_never_publishes_unsupported_type7(adapter):
    node, _, sent, _ = adapter
    calls = []
    node.walker.run = calls.append
    destination = Destination(456, 12, 1.0, 2.0, 0)
    node.retreat(destination)
    assert calls == [destination]
    assert not sent


def test_retreat_error_propagates_without_pnc_request(adapter):
    node, _, sent, _ = adapter
    def fail(_): raise RuntimeError("stale odom")
    node.walker.run = fail
    with pytest.raises(RuntimeError, match="stale odom"):
        node.retreat(Destination(456, 12, 1, 2, 0))
    assert not sent


def test_zero_distance_skips_retreat_without_publishing(adapter):
    node, _, sent, _ = adapter
    node.cfg["retreat_distance"] = 0.0
    node.retreat(Destination(456, 12, 1.0, 2.0, 0.0))
    assert not sent


def test_cleanup_still_stops_pnc_if_input_source_cleanup_fails(adapter):
    node, _, sent, _ = adapter
    def fail(): raise RuntimeError("delete unavailable")
    node.walker.cleanup = fail
    node.nav_request = node.make_navigation_request(Destination(456, 12, 1, 2, 0))
    node.nav_active = True
    with pytest.raises(RuntimeError, match="delete unavailable"):
        node.cleanup_motion()
    assert [m.task_request for m in sent] == [2, 2, 2]


@pytest.mark.parametrize("stage", ["grasp", "navigation"])
def test_prepare_requires_grasp_server_only_for_new_grasp(adapter, monkeypatch, stage):
    node, _, sent, loaded = adapter
    node.cfg.update(map_name="301", destination_source="task_site", task_name="test",
                    site_name="1", execute=False, rc_em_host="10.0.1.40", start_stage=stage)
    node.state = NS(loc_map_name="301", loc_map_id=456)
    node.state_count = 2
    destination = Destination(456, 0, 1.0, 2.0, 0.0, 123, "1")
    node.saved_task_destination = lambda *args: destination
    events = []
    node.check_ready = lambda *_: events.append("ready")
    node.walker.preflight = lambda: events.append("walking_feedback")
    monkeypatch.setattr(loaded, "RcApp", lambda *_: NS(status=lambda: events.append("rc_read")))
    node.grasp_client = NS(server_is_ready=lambda: False)
    if stage == "grasp":
        with pytest.raises(TimeoutError, match="Grasp Action unavailable"):
            node.prepare()
        assert events == ["ready"]
    else:
        assert node.prepare() == destination
        assert events == ["ready", "walking_feedback", "rc_read"]
    assert not sent


@pytest.mark.parametrize("accepted,status,success", [(True, 4, True), (False, 4, True),
                                                   (True, 6, False), (True, 4, False)])
def test_grasp_adapter_sends_once_and_requires_success(adapter, accepted, status, success):
    node, _, sent, _ = adapter
    node.cfg.update(target="bottle", execute=True, grasp_timeout=4.0)
    logs = []
    node.log = logs.append
    future = NS(done=lambda: True,
                result=lambda: NS(status=status, result=NS(success=success, error="test failure")))
    handle = NS(accepted=accepted, get_result_async=lambda: future)
    goals = []

    def send_goal(goal, feedback_callback):
        goals.append(goal.target)
        feedback_callback(NS(feedback=NS(stage="returning_high", detail="step 1/14")))
        return NS(done=lambda: True, result=lambda: handle)

    node.grasp_client = NS(send_goal_async=send_goal)
    if accepted and status == 4 and success:
        node.grasp()
    else:
        with pytest.raises(RuntimeError, match="rejected|unsuccessful"):
            node.grasp()
    assert goals == ["bottle"]
    assert "Grasp stage: returning_high; step 1/14" in logs
    assert not sent
