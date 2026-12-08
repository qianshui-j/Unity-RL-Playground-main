#!/usr/bin/env python3
"""Run the original grasp SDK through navigation, carry and tray placement."""

import json
import math
import time
from rclpy.action import ActionClient
from std_msgs.msg import String
from aimdk_msgs.srv import SetMcAction
from aimdk_msgs.msg import McLocomotionVelocity
from rosidl_runtime_py.convert import message_to_ordereddict
from eldercare_delivery.msg import NavigationGoal, NavigationStatus, NavigationCancel
from x2_arm.config import ARM_POS_ORDER
from x2_grasp.action import Grasp
from ..runtime.observation import RuntimeObservation
from ..runtime.command import CommandClient
from ..safety.stability import simulator_completed_delivery

INITIAL = [
    1.2731359345094624,
    0.03413565903406619,
    -0.07579751929492956,
    -2.27,
    0.1545639039472131,
    -0.004608812247381713,
    -0.02815883873055132,
    0.9350104220897286,
    0.040999999999999995,
    0.08560524097887254,
    -1.9654180356625377,
    -0.1347762840115763,
    -0.5375240140519244,
    0.05363766833871084,
]
GOALS = {
    'cup': (0.55, -1.97, -math.pi / 2),
    'medicinebottle': (0.7918, -2.04, -math.pi / 2),
    'medicinebox': (-0.02, -2.06, -math.pi),
    'milk': (0.91, -1.52, 0.0),
}
DEPARTURE_CLEARANCE_M = 0.80


class Delivery(RuntimeObservation):
    def __init__(
        self,
        output,
        *,
        grasp_backend='baseline',
        openai_model=None,
        openai_base_url=None,
        openai_key_file=None,
    ):
        super().__init__(output, use_bench_time=True)
        self.grasp_backend = grasp_backend
        self.openai_model = openai_model
        self.openai_base_url = openai_base_url
        self.openai_key_file = openai_key_file
        self.nav_pub = self.create_publisher(
            NavigationGoal, '/eldercare/navigation_executor/goal', 10
        )
        self.cancel_pub = self.create_publisher(
            NavigationCancel, '/eldercare/navigation_executor/cancel', 10
        )
        self.create_subscription(
            NavigationStatus, '/eldercare/navigation_executor/status', self.on_nav, 10
        )
        self.create_subscription(
            String, '/eldercare/navigation_executor/diagnostics', self.on_navigation_diagnostic, 100
        )
        self.create_subscription(
            McLocomotionVelocity, '/aima/mc/locomotion/velocity', self.on_native_motion, 100
        )
        self.parking_region = None
        self.parking_pub = self.create_publisher(
            String, '/eldercare/navigation_executor/parking_region', 10
        )
        self.nav_status = None
        self.request_id = int(time.time()) % 1000000
        self.command = CommandClient(self)
        self.phases = []
        self.current_phase = 'ready'
        self.grasp_result = None
        self.feedback = []
        self.grasp_handle = None
        self.grasp_pending = None

    def receive(self, key, message, received_at=None):
        super().receive(key, message, received_at)
        if key == 'odom' and self.collect:
            p = message.pose.pose.position
            q = message.pose.pose.orientation
            self.evidence.write(
                json.dumps(
                    dict(
                        wall=time.monotonic(),
                        sim=self.physical_time(),
                        topic='odometry',
                        value=dict(position=[p.x, p.y, p.z], orientation=[q.x, q.y, q.z, q.w]),
                    )
                )
                + '\n'
            )

    def on_native_motion(self, msg):
        if self.collect:
            self.evidence.write(
                json.dumps(
                    dict(
                        wall=time.monotonic(),
                        sim=self.physical_time(),
                        topic='native_mc_motion',
                        value=message_to_ordereddict(msg),
                    )
                )
                + '\n'
            )

    def on_navigation_diagnostic(self, msg):
        if self.collect:
            self.evidence.write(
                json.dumps(
                    dict(
                        wall=time.monotonic(),
                        sim=self.physical_time(),
                        topic='navigation_diagnostics',
                        value=json.loads(msg.data),
                    )
                )
                + '\n'
            )

    def on_nav(self, msg):
        if self.collect:
            self.evidence.write(
                json.dumps(
                    dict(
                        wall=time.monotonic(),
                        sim=self.physical_time(),
                        topic='navigation_status',
                        value=dict(request_id=msg.request_id, state=msg.state, detail=msg.detail),
                    )
                )
                + '\n'
            )
        self.nav_status = msg
        print('NAV', msg.request_id, msg.state, msg.detail, flush=True)

    def phase(self, value):
        self.current_phase = value
        record = {'phase': value, 'wall': time.monotonic(), 'sim': self.physical_time()}
        self.phases.append(record)
        print(json.dumps(record), flush=True)

    def start_carry(self):
        from .carry import CarryStabilizer

        self.carry_stabilizer = CarryStabilizer(self)

    def stop_carry(self):
        self.carry_stabilizer.stop()

    def healthy(self):
        competition = self.latest.get('competition', {})
        return competition.get('state') == 'running' or (
            self.current_phase in ('judging', 'finished')
            and simulator_completed_delivery(competition)
        )

    def mode(self, value):
        client = self.create_client(SetMcAction, '/aimdk_5Fmsgs/srv/SetMcAction')
        assert client.wait_for_service(timeout_sec=5)
        request = SetMcAction.Request()
        request.source = 'sdk_eldercare_delivery'
        request.command.action_desc = value
        future = client.call_async(request)
        self.wait(future.done, 'MC mode', 5)
        result = future.result()
        self.destroy_client(client)
        if result.response.status.value != 1:
            raise RuntimeError(result.response.message)
        self.last_motion_mode = value

    def q(self):
        values = self.measured_arm_positions()
        return [values[n] for n in ARM_POS_ORDER]

    def arm(self, goal, seconds=2.0, hands=(0.0, 0.0)):
        values = self.wait_for_arm_positions('fresh AimDK arm feedback before motion')
        result = self.command.execute_arm(
            [values[n] for n in ARM_POS_ORDER],
            goal,
            seconds,
            hands,
            cancel_requested=lambda: not self.healthy(),
        )
        print('ARM', result, flush=True)
        if not self.healthy():
            raise RuntimeError('Unity failed: ' + str(self.latest['competition']))

    def nav(self, pose, mode=NavigationGoal.TARGET):
        self.nav_goal_submitted = False
        self.request_id += 1
        self.nav_status = None
        msg = NavigationGoal(request_id=self.request_id, mode=mode)
        msg.pose.header.frame_id = 'map'
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(pose[0])
        msg.pose.pose.position.y = float(pose[1])
        msg.pose.pose.orientation.z = math.sin(pose[2] / 2)
        msg.pose.pose.orientation.w = math.cos(pose[2] / 2)
        if self.parking_region is not None:
            contract = dict(
                self.parking_region,
                request_id=self.request_id,
                created_at=time.monotonic(),
                episode_id=self.latest['competition']['episode_id'],
                session_id=self.latest['control']['session_id'],
            )
            self.parking_pub.publish(String(data=json.dumps(contract)))
            began = time.monotonic()
            self.wait(lambda: time.monotonic() - began > 0.15, 'parking contract delivery', 2.0)
        self.nav_pub.publish(msg)
        self.nav_goal_submitted = True

        def navigation_finished():
            # This is a stop-only physical safety check, never a target pose
            # or steering input. A clear base path can still sweep an object.
            metrics = self.latest.get('competition', {}).get('judge_metrics', {})
            if (
                metrics.get('max_non_target_displacement_m', 0.0) > 0.015
                or metrics.get('max_non_target_tilt_deg', 0.0) > 15.0
            ):
                raise RuntimeError('导航触碰非目标物品，停止并检查机械臂扫掠空间')
            return (
                self.nav_status is not None
                and self.nav_status.request_id == self.request_id
                and self.nav_status.state >= 3
            ) or not self.healthy()

        self.wait(
            navigation_finished,
            'navigation',
            310,
        )
        if not self.healthy():
            raise RuntimeError('Unity failed: ' + str(self.latest['competition']))
        if self.nav_status.state != 3:
            raise RuntimeError(self.nav_status.detail)

    def on_feedback(self, message):
        item = dict(
            wall=time.monotonic(), stage=message.feedback.stage, detail=message.feedback.detail
        )
        self.feedback.append(item)
        print('GRASP', item['stage'], item['detail'], flush=True)

    def grasp(self, target):
        if getattr(self, 'grasp_backend', 'baseline') == 'openai':
            return self.grasp_openai(target)
        self.phase('picking')
        self.wait(lambda: self.latest['control'].get('standing'), 'standing at table', 15)
        from .handoff import require_table_facing, yaw_of

        self.wait(
            lambda: self.latest.get('odom') is not None
            and 0 <= time.monotonic() - self.received.get('odom', 0.0) < 0.5,
            'fresh table-facing grasp pose',
            2.0,
        )
        require_table_facing(target, yaw_of(self.latest['odom'].pose.pose))
        self.mode('UPPERBODY_REMOTE_SPLIT')
        self.arm(INITIAL)
        from .placement import wait_arm_tracking

        wait_arm_tracking(self, INITIAL, 'original grasp initial pose tracking', tolerance=0.01)
        require_table_facing(target, yaw_of(self.latest['odom'].pose.pose))
        client = ActionClient(self, Grasp, '/x2_grasp/grasp')
        assert client.wait_for_server(timeout_sec=5)
        sent = client.send_goal_async(
            Grasp.Goal(target=target),
            feedback_callback=self.on_feedback,
        )
        self.grasp_pending = sent
        self.wait(sent.done, 'grasp accepted', 5)
        handle = sent.result()
        self.grasp_handle = handle
        self.grasp_pending = None
        if not handle.accepted:
            raise RuntimeError('grasp rejected')
        future = handle.get_result_async()

        def grasp_finished():
            if future.done() or not self.healthy():
                return True
            from .claw_hold import abort_grasp_on_claw_fault

            # Contact faults cancel the lift; brief servo gaps must not.
            abort_grasp_on_claw_fault(self)
            return False

        self.wait(grasp_finished, 'grasp result', 120)
        if not future.done():
            handle.cancel_goal_async()
            raise RuntimeError('Unity failed during grasp')
        result = future.result()
        self.grasp_handle = None
        self.grasp_result = dict(
            status=result.status, success=result.result.success, error=result.result.error
        )
        if result.status != 4 or not result.result.success:
            raise RuntimeError(result.result.error)
        completed_at = time.monotonic()
        self.wait(
            lambda: not self.healthy()
            or (
                self.received.get('competition', 0.0) > completed_at
                and self.latest['competition']['judge_metrics']['target_held']
            ),
            'fresh physical grasp confirmation',
            3.0,
        )
        if not self.healthy() or not self.latest['competition']['judge_metrics']['target_held']:
            raise RuntimeError('object not physically held')
        from .claw_hold import wait_for_claw_hold

        wait_for_claw_hold(self)

    def grasp_openai(self, target):
        self.phase('picking')
        self.wait(lambda: self.latest['control'].get('standing'), 'standing at table', 15)
        from .handoff import require_table_facing, yaw_of

        self.wait(
            lambda: self.latest.get('odom') is not None
            and 0 <= time.monotonic() - self.received.get('odom', 0.0) < 0.5,
            'fresh table-facing grasp pose',
            2.0,
        )
        require_table_facing(target, yaw_of(self.latest['odom'].pose.pose))
        self.mode('UPPERBODY_REMOTE_SPLIT')
        self.arm(INITIAL)
        from .placement import wait_arm_tracking

        wait_arm_tracking(self, INITIAL, 'OpenAI grasp initial pose tracking', tolerance=0.01)

        from .llm_grasp_agent import OpenAIChatClient, OpenAIGraspAgent, load_openai_config
        from .llm_grasp_tools import GraspToolExecutor

        config = load_openai_config(
            key_file=getattr(self, 'openai_key_file', None),
            model_override=getattr(self, 'openai_model', None),
            base_url_override=getattr(self, 'openai_base_url', None),
        )
        solver = self.grasp_handoff.solver if hasattr(self, 'grasp_handoff') else None
        tools = GraspToolExecutor(self, target, solver=solver)
        client = OpenAIChatClient(config)

        def record_llm_event(event):
            if self.collect:
                self.evidence.write(
                    json.dumps(
                        dict(
                            wall=time.monotonic(),
                            sim=self.physical_time(),
                            topic='llm_grasp',
                            value=event,
                        ),
                        ensure_ascii=False,
                    )
                    + '\n'
                )
                self.evidence.flush()
            self.feedback.append(dict(wall=time.monotonic(), stage='llm', detail=event))

        import rclpy

        agent = OpenAIGraspAgent(
            tools,
            client,
            max_turns=config.max_turns,
            max_wall_sec=config.max_wall_sec,
            event_recorder=record_llm_event,
            spin_callback=lambda: rclpy.spin_once(self, timeout_sec=0.02),
            cancel_requested=lambda: not self.healthy(),
        )
        outcome = agent.run(target)
        self.grasp_result = outcome
        if not outcome.get('success'):
            raise RuntimeError(outcome.get('error', 'OpenAI grasp failed'))
        completed_at = time.monotonic()
        self.wait(
            lambda: not self.healthy()
            or (
                self.received.get('competition', 0.0) > completed_at
                and self.latest['competition']['judge_metrics']['target_held']
            ),
            'fresh physical grasp confirmation',
            3.0,
        )
        if not self.healthy() or not self.latest['competition']['judge_metrics']['target_held']:
            raise RuntimeError('object not physically held')
        from .claw_hold import wait_for_claw_hold

        wait_for_claw_hold(self)


def run_delivery(node, target, seed=None, result=None):
    if result is None:
        result = {'passed': False}
    node.wait(
        lambda: all(k in node.latest for k in ['competition', 'bench', 'joints', 'control']),
        'live Unity',
        30,
    )
    selected_at = time.monotonic()
    node.wait(
        lambda: node.received.get('competition', 0) > selected_at
        and node.latest['competition']['state'] == 'running'
        and node.latest['competition']['target_index'] == list(GOALS).index(target)
        and (seed is None or node.latest['competition']['seed'] == seed),
        'selection',
    )
    if target == 'milk':
        node.wait(
            lambda: node.received.get('targets', 0.0) > selected_at
            and time.monotonic() - node.received.get('targets', 0.0) < 0.5,
            'fresh initial object height',
            10,
        )
        targets = node.latest['targets']
        if targets.header.frame_id != 'map' or len(targets.poses) <= 3:
            raise RuntimeError('initial object pose is not in map')
        initial_height = targets.poses[3].position.z
        if not math.isfinite(initial_height):
            raise RuntimeError('invalid initial object height')
        node.initial_target_height_m = float(initial_height)
        print('INITIAL_OBJECT_HEIGHT', node.initial_target_height_m, flush=True)
    node.collect = True
    node.phase('preparing')
    node.wait(node.healthy, 'Unity running', 5)
    result['start'] = node.latest['bench']
    node.mode('UPPERBODY_REMOTE_SPLIT')
    node.command.execute_hand('both', 0.0, 0.0, 1.0, cancel_requested=lambda: not node.healthy())
    # Keep the folded initial arms clear of table edges while navigating.
    node.arm(INITIAL)
    node.mode('STAND_DEFAULT')
    node.phase('navigating')
    from .handoff import approach_for_grasp, yaw_of

    node.wait(
        lambda: node.latest.get('odom') is not None
        and 0 <= time.monotonic() - node.received.get('odom', 0.0) < 0.5,
        'fresh departure odometry',
        5,
    )
    pose = node.latest['odom'].pose.pose
    heading = yaw_of(pose)
    # Clear the starting table along the measured body heading, then let the
    # single table goal own the route and its turns. No standalone turn stage.
    node.nav(
        (
            pose.position.x - DEPARTURE_CLEARANCE_M * math.cos(heading),
            pose.position.y - DEPARTURE_CLEARANCE_M * math.sin(heading),
            heading,
        ),
        NavigationGoal.CLEARANCE,
    )
    node.nav(GOALS[target], NavigationGoal.TRANSIT)

    if getattr(node, 'grasp_backend', 'baseline') == 'openai':
        from .handoff import require_table_facing

        node.wait(
            lambda: node.latest.get('odom') is not None
            and 0 <= time.monotonic() - node.received.get('odom', 0.0) < 0.5,
            'fresh arrival odometry for OpenAI grasp',
            5.0,
        )
        arrived_pose = node.latest['odom'].pose.pose
        arrived_yaw = yaw_of(arrived_pose)
        require_table_facing(target, arrived_yaw)
        node.parking_pose = (arrived_pose.position.x, arrived_pose.position.y, arrived_yaw)
    else:
        approach_for_grasp(node, target, GOALS[target], INITIAL)
    result['table'] = node.latest['bench']
    node.phase('arrived')
    node.grasp(target)
    node.phase('returning')
    from .placement import prepare_carry

    # Retain the upper-body initial joint posture after the SDK's retraction.
    prepare_carry(node)
    forward, lateral, yaw = vars(node).get('parking_pose', GOALS[target])
    node.start_carry()
    try:
        retreat_lateral = -0.40 if target == 'medicinebox' else 0.0
        node.nav(
            (
                forward - 0.70 * math.cos(yaw) - retreat_lateral * math.sin(yaw),
                lateral - 0.70 * math.sin(yaw) + retreat_lateral * math.cos(yaw),
                yaw,
            ),
            NavigationGoal.RETREAT,
        )
        # Keep the lateral alignment and heading shared across placement profiles.
        return_x = {'cup': 0.37, 'medicinebottle': 0.42}.get(target, 0.40)
        return_goal = (return_x, 2.05, 0.0)
        node.nav(return_goal, NavigationGoal.TARGET)
    finally:
        node.stop_carry()
    from .placement import place

    place(node)
    result['passed'] = True
    return result
