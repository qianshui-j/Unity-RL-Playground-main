#!/usr/bin/env python3
"""Run delivery once for each operator-started Unity episode."""

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import signal
import time

import rclpy
from .readiness import refresh_nav_lifecycle
from eldercare_delivery.msg import NavigationCancel, NavigationStatus
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from x2_grasp.action import Grasp
from ..runtime.local_domain import has_local_dds_environment
from ..workflow.delivery import Delivery, GOALS, run_delivery
from ..runtime.supervisor import health
from ..runtime.paths import detector_config, repository_root
from ..runtime.player_ready import player_is_ready
from ..safety.stability import (
    PhysicalStopObservation,
    failed_control_is_stationary,
    simulator_completed_delivery,
)


PHASE_DETAILS = {
    'ready': '原版完整递送流程就绪，等待开始任务',
    'preparing': '正在准备行走',
    'navigating': '正在导航至目标桌边',
    'arrived': '已到桌边，准备抓取',
    'picking': '正在执行原版抓取',
    'returning': '正在携物返回递送区',
    'releasing': '正在放置到托盘',
    'judging': '等待物品稳定与独立裁判确认',
    'finished': '递送完成',
}


class NavigationPauseRequested(InterruptedError):
    """Yield an in-flight navigation wait to the operator pause handler."""


def task_failure_detail(error, competition, control, received_at, now):
    detail = competition.get('detail')
    same_episode = competition.get('episode_id') is not None and competition.get(
        'episode_id'
    ) == control.get('episode_id')
    if (
        isinstance(error, InterruptedError)
        and competition.get('state') == 'failed'
        and same_episode
        and 0 <= now - received_at < 0.5
        and isinstance(detail, str)
        and detail.strip()
    ):
        return f'仿真裁判失败：{detail}；{error}'
    return str(error)


class DeliveryCoordinator(Delivery):
    def __init__(
        self,
        output_root,
        *,
        worker_port=8766,
        grasp_backend='baseline',
        openai_model=None,
        openai_base_url=None,
        openai_key_file=None,
    ):
        output_root.mkdir(parents=True, exist_ok=True)
        super().__init__(
            output_root,
            grasp_backend=grasp_backend,
            openai_model=openai_model,
            openai_base_url=openai_base_url,
            openai_key_file=openai_key_file,
        )
        self.output_root = output_root
        self.output = None
        self.detail = PHASE_DETAILS['ready']
        self.active = False
        self.pending_task = None
        self.reset_pending = False
        self.stop_requested = False
        self.pause_requested = False
        self.paused = False
        self.cleaning_up = False
        self.nav_active = False
        self.children_stopped = False
        self.children_terminated = False
        self.resume_motion_mode = None
        self.idle_stop_observation = PhysicalStopObservation()
        self.map_received = False
        self.declare_parameter('map_name', 'eldercare')
        self.navigation_map_name = self.get_parameter('map_name').value
        self.nav_lifecycle_clients = {
            name: self.create_client(GetState, f'/{name}/get_state')
            for name in ('map_server', 'planner_server', 'controller_server', 'bt_navigator')
        }
        self.nav_lifecycle_futures = {}
        self.nav_lifecycle_requested_at = {}
        self.nav_lifecycle_seen = {}
        self.grasp_client = ActionClient(self, Grasp, '/x2_grasp/grasp')
        self.detector_config = json.loads(detector_config().read_text())
        self.worker_port = worker_port
        self.detector_ready = False
        self.openai_ready = False
        if self.grasp_backend == 'openai':
            from ..workflow.llm_grasp_agent import openai_credentials_available

            self.openai_ready = openai_credentials_available(self.openai_key_file)
        self.task_episode = None
        self.seen_episodes = set()
        self.create_timer(0.1, self.observe_episode)
        self.create_subscription(
            String, '/aima/mc/locomotion/bridge_status', self.receive_locomotion_status, 10
        )
        self.create_subscription(
            OccupancyGrid,
            '/map',
            self.receive_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_timer(1.0, self.refresh_readiness)
        # Build the SDK IK solver while idle. Loading it during a
        # running episode blocks the UI heartbeat and invalidates fresh input.
        from ..workflow.delivery import INITIAL
        from ..workflow.handoff import GraspHandoff

        self.grasp_handoff = GraspHandoff(self, INITIAL)

    def receive_map(self, _message):
        self.map_received = True

    def receive(self, key, message, received_at=None):
        super().receive(key, message, received_at)
        if key == 'control' and hasattr(self, 'idle_stop_observation'):
            self.idle_stop_observation.observe(self.received['control'], message)
        if key in ('competition', 'control') and hasattr(self, 'task_episode'):
            self.observe_episode()

    def physical_stop_ready(self):
        if not self.children_stopped:
            return False
        if self.latest.get('competition', {}).get('state') == 'ready':
            return self.unity_ready()
        return self.idle_stop_observation.confirmed(time.monotonic())

    def unity_ready(self):
        return player_is_ready(
            {
                key: (self.received.get(key, 0.0), self.latest.get(key, {}))
                for key in ('competition', 'control')
            },
            time.monotonic(),
        )

    def receive_locomotion_status(self, message):
        try:
            status = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if isinstance(status, dict):
            self.receive('locomotion', status)

    def refresh_readiness(self):
        refresh_nav_lifecycle(self)
        if getattr(self, 'grasp_backend', 'baseline') == 'openai':
            from ..workflow.llm_grasp_agent import openai_credentials_available

            self.openai_ready = openai_credentials_available(
                getattr(self, 'openai_key_file', None)
            )
            self.detector_ready = self.openai_ready
        else:
            self.detector_ready = health(self.worker_port, self.detector_config)

    def player_ready(self):
        now = time.monotonic()
        return all(
            now - self.received.get(key, 0.0) < 1.0
            for key in ('competition', 'control', 'bench', 'joints')
        )

    def navigation_ready(self):
        now = time.monotonic()
        return (
            self.player_ready()
            and self.map_received
            and now - self.received.get('localization', 0.0) < 1.0
            and self.latest.get('localization', {}).get('state') == 'located'
            and self.latest.get('localization', {}).get('map_name') == self.navigation_map_name
            and now - self.received.get('locomotion', 0.0) < 1.0
            and self.latest.get('locomotion', {}).get('registered') is True
            and self.latest.get('locomotion', {}).get('source') == 'nav2'
            and (
                now - self.received.get('odom', 0.0) < 1.0 or self.paused and 'odom' in self.latest
            )
            and self.nav_pub.get_subscription_count() > 0
            and all(
                self.nav_lifecycle_seen.get(name, (False, 0.0))[0]
                and now - self.nav_lifecycle_seen[name][1] < 2.5
                for name in self.nav_lifecycle_clients
            )
        )

    def manipulation_ready(self):
        if getattr(self, 'grasp_backend', 'baseline') == 'openai':
            return (
                self.player_ready()
                and getattr(self, 'openai_ready', False)
                and self.command.client.server_is_ready()
                and all(
                    key in self.latest
                    for key in ('rgb', 'depth', 'rgb_camera_info', 'depth_camera_info')
                )
            )
        return (
            self.player_ready()
            and self.detector_ready
            and self.grasp_client.server_is_ready()
            and self.command.client.server_is_ready()
            and all(key in self.latest for key in ('rgb', 'depth'))
        )

    def episode_key(self):
        competition = self.latest.get('competition', {})
        control = self.latest.get('control', {})
        episode = competition.get('episode_id')
        session = control.get('session_id')
        if (
            type(episode) is not int
            or not isinstance(session, str)
            or not session
            or control.get('episode_id') != episode
            or competition.get('state') != control.get('state')
            or not all(
                0 <= time.monotonic() - self.received.get(key, 0) < 0.5
                for key in ('competition', 'control')
            )
        ):
            return None
        return session, episode

    def observe_episode(self):
        key = self.episode_key()
        state = self.latest.get('competition', {}).get('state')
        if (
            not self.active
            and state == 'ready'
            and getattr(self, 'children_terminated', False)
            and key is not None
            and key != self.task_episode
            and self.unity_ready()
        ):
            # A reset supplies new physical stop evidence, but never substitutes
            # for cancellation acknowledgements from the old action servers.
            self.children_stopped = True
        if self.active:
            competition = self.latest.get('competition', {})
            control = self.latest.get('control', {})
            same_episode = (
                control.get('session_id'),
                competition.get('episode_id'),
            ) == self.task_episode and control.get('episode_id') == competition.get('episode_id')
            fresh = all(
                0 <= time.monotonic() - self.received.get(name, 0) < 1.0
                for name in ('competition', 'control')
            )
            completing = self.current_phase in ('judging', 'finished') and (
                simulator_completed_delivery(competition)
            )
            if (
                not same_episode
                or not fresh
                or (state not in ('running', 'paused') and not completing)
            ):
                self.stop_requested = True
                self.reset_pending = not same_episode or state == 'resetting'
            self.pause_requested = competition.get('pause_requested') is True or state == 'paused'
            return
        if key is None or state != 'running' or key in self.seen_episodes:
            return
        if not self.children_stopped:
            return
        if self.get_node_names().count('eldercare_delivery') != 1:
            return
        if not self.navigation_ready() or not self.manipulation_ready():
            return
        competition = self.latest['competition']
        target = competition.get('target_index')
        seed = competition.get('seed')
        if type(target) is not int or not 0 <= target < len(GOALS):
            return
        if type(seed) is not int or not 0 <= seed <= 0xFFFFFFFF:
            return
        self.seen_episodes.add(key)
        self.task_episode = key
        self.pending_task = (list(GOALS)[target], seed)
        self.active = True
        self.stop_requested = False
        self.reset_pending = False
        self.pause_requested = False

    def wait(self, predicate, description, timeout=15.0):
        def checked():
            if self.stop_requested and not self.cleaning_up:
                raise InterruptedError('任务已请求终止')
            if self.pause_requested and self.nav_active and not self.cleaning_up:
                raise NavigationPauseRequested('导航已请求暂停')
            return predicate()

        return super().wait(checked, description, timeout)

    def healthy(self):
        self.observe_episode()
        # Unity can reach its local stop condition between two ROS waits.
        # A confirmed operator pause is not a task failure.
        while (
            self.pause_requested
            and self.latest.get('competition', {}).get('state') == 'paused'
            and not self.stop_requested
            and not self.cleaning_up
            and rclpy.ok()
        ):
            rclpy.spin_once(self, timeout_sec=0.03)
        return not self.stop_requested and super().healthy()

    def nav(self, pose, mode=None):
        while True:
            self.nav_active = True
            self.children_stopped = False
            self.children_terminated = False
            try:
                if mode is None:
                    super().nav(pose)
                else:
                    super().nav(pose, mode)
            except NavigationPauseRequested:
                # Cancel and settle before freezing physics. Resume the same
                # absolute goal through the original navigator with a new ID.
                self.detail = '正在停止导航，停稳后暂停'
                self.stop_children()
                self.pause_at_boundary()
                self.detail = PHASE_DETAILS.get(self.current_phase, self.current_phase)
                if getattr(self, 'parking_region', None) is not None:
                    from ..workflow.handoff import PlanningPaused

                    raise PlanningPaused('桌边暂停后重新感知并检查实际停车位置')
                continue
            except Exception:
                # A terminal navigation result can reject the predicted parking
                # region while fresh physical checks still permit the handoff.
                # Preserve active ownership only if cancellation is still needed.
                if (
                    self.nav_status is not None
                    and self.nav_status.request_id == self.request_id
                    and self.nav_status.state >= NavigationStatus.SUCCEEDED
                ):
                    self.nav_active = False
                raise
            self.nav_active = False
            return

    def phase(self, value):
        if self.stop_requested and not self.cleaning_up:
            raise InterruptedError('任务已请求终止')
        if value in ('navigating', 'arrived', 'picking', 'returning', 'releasing'):
            self.pause_at_boundary()
        self.detail = PHASE_DETAILS.get(value, value)
        super().phase(value)

    def pause_at_boundary(self):
        if not self.pause_requested:
            self.restore_motion_after_pause()
            return
        if not self.physical_stop_ready():
            self.stop_children()
        self.paused = True
        while self.pause_requested and not self.stop_requested and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.03)
        self.paused = False
        if self.stop_requested:
            raise InterruptedError('episode ended while paused')
        self.restore_motion_after_pause()

    def restore_motion_after_pause(self):
        mode = getattr(self, 'resume_motion_mode', None)
        self.resume_motion_mode = None
        if mode is not None and not self.stop_requested:
            self.mode(mode)

    def cleanup_episode_changed(self):
        episode = getattr(self, 'task_episode', None)
        if episode is None:
            return False
        competition = self.latest.get('competition', {})
        control = self.latest.get('control', {})
        return (
            competition.get('state') == 'resetting'
            or (control.get('session_id'), competition.get('episode_id')) != episode
        )

    def completion_received(self):
        return (
            self.task_episode is not None
            and not self.stop_requested
            and not self.reset_pending
            and self.episode_key() == self.task_episode
            and simulator_completed_delivery(self.latest.get('competition', {}))
        )

    def stop_children(self):
        if (
            self.pause_requested
            and not self.stop_requested
            and not getattr(self, 'resume_motion_mode', None)
        ):
            self.resume_motion_mode = getattr(self, 'last_motion_mode', None)
        self.cleaning_up = True
        self.children_stopped = False
        self.children_terminated = False
        try:
            if self.nav_active and not getattr(self, 'nav_goal_submitted', True):
                self.nav_active = False
            if self.nav_active:
                self.cancel_pub.publish(NavigationCancel(request_id=self.request_id))
                last_cancel = time.monotonic()

                def navigation_stopped():
                    nonlocal last_cancel
                    if (
                        self.nav_status is not None
                        and self.nav_status.request_id == self.request_id
                        and self.nav_status.state >= NavigationStatus.SUCCEEDED
                    ):
                        return True
                    if time.monotonic() - last_cancel > 0.5:
                        self.cancel_pub.publish(NavigationCancel(request_id=self.request_id))
                        last_cancel = time.monotonic()
                    return False

                self.wait(navigation_stopped, '导航终止确认', 15.0)
                self.nav_active = False
            if self.grasp_pending is not None:
                self.wait(self.grasp_pending.done, '抓取提交确认', 10.0)
                handle = self.grasp_pending.result()
                self.grasp_pending = None
                if handle is not None and handle.accepted:
                    self.grasp_handle = handle
            if self.grasp_handle is not None:
                handle = self.grasp_handle
                if handle.accepted:
                    canceled = handle.cancel_goal_async()
                    self.wait(canceled.done, '抓取取消确认', 10.0)
                    terminal = handle.get_result_async()
                    self.wait(terminal.done, '抓取终止确认', 20.0)
                self.grasp_handle = None
            self.children_terminated = True
            if self.reset_pending or self.cleanup_episode_changed() or self.unity_ready():
                self.children_stopped = True
                return
            competition, control = (
                self.latest.get('competition', {}),
                self.latest.get('control', {}),
            )
            expected_state = competition.get('state')
            expected_episode = competition.get('episode_id')
            now = time.monotonic()
            if expected_state in ('failed', 'paused', 'stopped') and (
                control.get('state') != expected_state
                or not all(
                    0 <= now - self.received.get(key, 0.0) < 0.5
                    for key in ('competition', 'control')
                )
            ):

                def protection_synchronized():
                    current = self.latest.get('competition', {})
                    feedback = self.latest.get('control', {})
                    now = time.monotonic()
                    return (
                        type(expected_episode) is int
                        and current.get('state') == feedback.get('state') == expected_state
                        and current.get('episode_id')
                        == feedback.get('episode_id')
                        == expected_episode
                        and all(
                            0 <= now - self.received.get(key, 0.0) < 0.5
                            for key in ('competition', 'control')
                        )
                    )

                self.wait(protection_synchronized, '暂停或失败控制状态同步', 5.0)
                if self.reset_pending or self.cleanup_episode_changed():
                    self.children_stopped = True
                    return
                competition, control = self.latest['competition'], self.latest['control']
            now = time.monotonic()
            protected_stop = (
                competition.get('state') in ('failed', 'paused', 'stopped')
                and control.get('state') == competition.get('state')
                and type(competition.get('episode_id')) is int
                and type(control.get('episode_id')) is int
                and competition.get('episode_id') == control.get('episode_id')
                and 0 <= now - self.received.get('competition', 0.0) < 0.5
                and 0 <= now - self.received.get('control', 0.0) < 0.5
            )
            if self.pause_requested and not protected_stop:
                # Cancellation acknowledges the goal before the physical gait has
                # settled. Changing MC mode mid-step would cut off that settling.
                self.wait(
                    lambda: self.idle_stop_observation.confirmed(time.monotonic()),
                    '暂停前步态停稳确认',
                    15.0,
                )
            if self.reset_pending or self.cleanup_episode_changed():
                self.children_stopped = True
                return
            # Unity alone admits a standing stop for an upright, unprotected robot.
            # This does not restore task actuation in a terminal or paused state.
            support_stop = protected_stop and control.get('can_hold_stopped_posture') is True
            self.mode('STAND_DEFAULT' if support_stop or not protected_stop else 'DAMPING_DEFAULT')
            stopped = (
                PhysicalStopObservation(failed_control_is_stationary)
                if protected_stop and not support_stop and competition.get('state') == 'failed'
                else PhysicalStopObservation()
            )

            def physical_stop_confirmed():
                now = time.monotonic()
                stopped.observe(self.received.get('control', 0.0), self.latest.get('control', {}))
                return stopped.confirmed(now)

            self.wait(physical_stop_confirmed, '控制权释放与物理停稳确认', 25.0)
            self.children_stopped = True
        finally:
            self.cleaning_up = False

    def execute_pending(self):
        if self.stop_requested:
            self.pending_task = None
            self.active = False
            return
        if (
            self.episode_key() != self.task_episode
            or self.latest['competition']['state'] != 'running'
        ):
            return
        target, seed = self.pending_task
        self.children_terminated = False
        self.resume_motion_mode = None
        self.pending_task = None
        self.stop_requested = False
        self.output = self.output_root / f'{datetime.now():%Y%m%d_%H%M%S_%f}_{target}'
        self.output.mkdir(parents=True, exist_ok=True)
        self.evidence.close()
        self.evidence = (self.output / 'events.jsonl').open('w')
        self.phases = []
        self.feedback = []
        self.grasp_result = None
        self.release_observation = None
        self.collect = False
        for name in (
            'motion',
            'observations',
            'base_observations',
            'hold_contexts',
            'contact_observations',
        ):
            getattr(self, name).clear()
        for name in ('arm_feedforward', 'last_arm_command', 'initial_target_height_m'):
            if hasattr(self, name):
                delattr(self, name)
        result = {
            'passed': False,
            'target': target,
            'seed': seed,
            'grasp_backend': getattr(self, 'grasp_backend', 'baseline'),
            'full_task_evaluated': True,
        }
        try:
            run_delivery(self, target, seed=seed, result=result)
        except Exception as error:
            result['passed'] = False
            detail = task_failure_detail(
                error,
                self.latest.get('competition', {}),
                self.latest.get('control', {}),
                self.received.get('competition', 0.0),
                time.monotonic(),
            )
            result['error'] = detail
            Delivery.phase(self, 'failed')
            self.detail = detail
        finally:
            try:
                self.stop_children()
                if result['passed']:
                    self.wait(
                        self.completion_received,
                        'Unity physical delivery completion',
                        5.0,
                    )
            except Exception as error:
                result['passed'] = False
                result['cleanup_error'] = str(error)
                self.current_phase = 'failed'
                self.detail = f'子动作停止未确认，禁止重置: {error}'
            self.collect = False
            self.evidence.flush()
            result.update(
                competition=self.latest.get('competition'),
                bench=self.latest.get('bench'),
                phases=self.phases,
                grasp_action=self.grasp_result,
                grasp_feedback=self.feedback,
            )
            result['release_observation'] = self.release_observation
            (self.output / 'result.json').write_text(
                json.dumps(result, ensure_ascii=False, indent=2) + '\n'
            )
            self.active = False
            self.get_logger().info(f'Task result: {self.output}/result.json')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--output-root',
        type=Path,
        default=repository_root() / 'validation' / f'delivery_{datetime.now():%Y%m%d_%H%M%S_%f}',
    )
    parser.add_argument('--worker-port', type=int, default=8766)
    parser.add_argument('--grasp-backend', choices=('baseline', 'openai'), default='baseline')
    parser.add_argument('--openai-model', default=None)
    parser.add_argument('--openai-base-url', default=None)
    parser.add_argument('--openai-key-file', default=None)
    args = parser.parse_args()
    if not 1 <= args.worker_port <= 65535:
        parser.error('worker port must be 1..65535')
    if os.getenv('ROS_DOMAIN_ID') != os.getenv(
        'X02_SIM_DOMAIN_ID', '70'
    ) or not has_local_dds_environment(os.environ):
        parser.error(
            'requires the configured simulation ROS domain and loopback-only DDS transport'
        )
    rclpy.init()
    extra_kwargs = {}
    if args.grasp_backend != 'baseline':
        extra_kwargs['grasp_backend'] = args.grasp_backend
    if args.openai_model is not None:
        extra_kwargs['openai_model'] = args.openai_model
    if args.openai_base_url is not None:
        extra_kwargs['openai_base_url'] = args.openai_base_url
    if args.openai_key_file is not None:
        extra_kwargs['openai_key_file'] = args.openai_key_file
    node = DeliveryCoordinator(args.output_root, worker_port=args.worker_port, **extra_kwargs)
    executor = rclpy.get_global_executor()
    executor.add_node(node)
    exiting = False

    def request_stop(_signal, _frame):
        nonlocal exiting
        exiting = True
        node.stop_requested = True

    previous_handlers = {
        kind: signal.signal(kind, request_stop) for kind in (signal.SIGINT, signal.SIGTERM)
    }
    try:
        try:
            node.stop_children()
        except Exception as error:
            node.current_phase = 'failed'
            node.detail = f'初始控制权释放与物理停稳未确认: {error}'
            node.get_logger().warning(node.detail)
        if node.children_stopped:
            node.get_logger().info('Delivery observer ready; waiting for a running Unity episode')
        while rclpy.ok() and not exiting:
            executor.spin_once(timeout_sec=0.03)
            if node.pending_task is not None:
                node.execute_pending()
    finally:
        node.stop_requested = True
        try:
            node.stop_children()
        finally:
            node.evidence.close()
            executor.remove_node(node)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            for kind, handler in previous_handlers.items():
                signal.signal(kind, handler)


if __name__ == '__main__':
    main()
