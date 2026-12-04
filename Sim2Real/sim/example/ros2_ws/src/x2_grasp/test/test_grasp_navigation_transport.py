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
    module("aimdk_msgs.srv", **{name: NS(Request=lambda: NS(command=NS())) for name in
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
    node.last_nav_task_id = 0
    node.stopping = False
    node.nav_reply = node.nav_error = node.nav_request = None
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


def test_retreat_then_destination_uses_distinct_ids_and_ignores_previous_finish(adapter):
    node, clock, sent, loaded = adapter
    destination = Destination(456, 12, 1.0, 2.0, 0.8)
    def publish(msg):
        sent.append(copy.deepcopy(msg))
        if msg.task_type == 7:
            node.on_navigation(NS(task_type=7, task_id=msg.task_id, map_id=456, task_status=4))
        else:
            old = sent[0]
            node.on_navigation(NS(task_type=7, task_id=old.task_id, map_id=456, task_status=4))
            # Even a response carrying the new ID but the previous leg's type is foreign.
            node.on_navigation(NS(task_type=7, task_id=msg.task_id, map_id=456, task_status=4))
            assert node.nav_reply is None
    node.nav_pub.publish = publish
    node.retreat(destination)
    retreat = sent[0]
    assert (retreat.task_type, retreat.pnc_mode, retreat.task_request) == (7, 0, 1)
    assert retreat.target_pose.header.frame_id == "base_link"
    assert (retreat.target_pose.pose.position.x, retreat.target_pose.pose.position.y) == (-0.5, 0.0)
    assert (retreat.target_pose.pose.orientation.z, retreat.target_pose.pose.orientation.w) == (0.0, 1.0)
    assert retreat.max_forward_speed == 0.15
    def spin(*args, **kwargs):
        clock.now += 0.25
        current = node.nav_request
        node.on_navigation(NS(task_type=2, task_id=current.task_id, map_id=456, task_status=4))
    loaded.rclpy.spin_once = spin
    node.navigate(destination)
    assert clock.now > 0.0  # It waited for the new destination response.
    assert sent[1].task_id > sent[0].task_id  # Wall clock deliberately frozen in fixture.
    assert len(sent) == 2 and not node.nav_active


@pytest.mark.parametrize("failure", ["blocked", "timeout", "no_ack", "interrupt"])
def test_failed_retreat_stops_relative_task(adapter, failure):
    node, clock, sent, _ = adapter
    def publish(msg):
        sent.append(copy.deepcopy(msg))
        if msg.task_request == 1 and failure in ("blocked", "timeout"):
            node.on_navigation(NS(task_type=7, task_id=msg.task_id, map_id=msg.map_id,
                                  task_status=13 if failure == "blocked" else 1))
    node.nav_pub.publish = publish
    if failure == "interrupt":
        def check(*a, **k):
            if clock.now >= 0.5:
                node.stopping = True
        node.check_state = check
    with pytest.raises((RuntimeError, TimeoutError)):
        node.retreat(Destination(456, 12, 1.0, 2.0, 0.0))
    node.cleanup_motion()
    assert [msg.task_request for msg in sent] == [1, 2, 2, 2]
    assert all(msg.task_type == 7 and msg.task_id == sent[0].task_id for msg in sent)


def test_zero_distance_skips_retreat_without_publishing(adapter):
    node, _, sent, _ = adapter
    node.cfg["retreat_distance"] = 0.0
    node.retreat(Destination(456, 12, 1.0, 2.0, 0.0))
    assert not sent


def test_unsupported_retreat_fails_before_grasp_or_mode_change(adapter):
    from x2_grasp.grasp_navigation import run_sequence
    node, _, sent, _ = adapter
    node.switch_mode = lambda *_: pytest.fail("Mode must not change")
    node.grasp = lambda: pytest.fail("Grasp must not start")
    with pytest.raises(RuntimeError, match="receiver rejects"):
        run_sequence(node, execute=True)
    assert not sent
