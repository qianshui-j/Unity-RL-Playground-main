#!/usr/bin/env python3
"""Physical stop and immediate release evidence checks."""

import math
import time


class StabilityError(ValueError):
    pass


def require(condition, description, actual, expected):
    if not condition:
        raise StabilityError(f'{description}: actual={actual!r}; expected={expected}')


def finite_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def control_is_stopped(control):
    return (
        control.get('standing') is True
        and control.get('owner') == ''
        and finite_number(control.get('root_speed_mps'))
        and 0 <= control['root_speed_mps'] < 0.02
        and finite_number(control.get('root_angular_speed_radps'))
        and 0 <= control['root_angular_speed_radps'] < 0.05
    )


def simulator_completed_delivery(competition):
    return competition.get('state') == 'stopped' and competition.get('delivery_completed') is True


def failed_control_is_stationary(control):
    """A protected robot may be tilted, but must be unowned and stationary to reset."""
    return (
        control.get('state') == 'failed'
        and control.get('hardware_ready') is True
        and control.get('owner') == ''
        and finite_number(control.get('root_speed_mps'))
        and 0 <= control['root_speed_mps'] < 0.02
        and finite_number(control.get('root_angular_speed_radps'))
        and 0 <= control['root_angular_speed_radps'] < 0.05
        and finite_number(control.get('root_tilt_deg'))
        and 0 <= control['root_tilt_deg'] <= 180
    )


class PhysicalStopObservation:
    def __init__(self, stopped=control_is_stopped):
        self.started_at = None
        self.received_at = None
        self.episode_id = None
        self.stopped = stopped

    def observe(self, received_at, control):
        episode = control.get('episode_id')
        if not finite_number(received_at) or type(episode) is not int or not self.stopped(control):
            self.started_at = None
            self.received_at = None
            self.episode_id = None
            return
        if self.received_at is not None and received_at == self.received_at:
            return
        if (
            self.received_at is None
            or episode != self.episode_id
            or not 0 < received_at - self.received_at <= 0.5
        ):
            self.started_at = received_at
        self.received_at = received_at
        self.episode_id = episode

    def confirmed(self, now):
        return (
            finite_number(now)
            and self.started_at is not None
            and self.received_at is not None
            and 0 <= now - self.received_at < 0.5
            and self.received_at - self.started_at >= 1.0
        )


def validate_release(metrics):
    if 'gripper_environment_contact_count' in metrics:
        require(
            metrics.get('gripper_environment_monitor_ready') is True,
            'gripper environment monitor',
            metrics.get('gripper_environment_monitor_ready'),
            True,
        )
        require(
            type(metrics['gripper_environment_contact_count']) is int
            and metrics['gripper_environment_contact_count'] == 0,
            'gripper environment contact count',
            metrics['gripper_environment_contact_count'],
            0,
        )
    required_booleans = {
        'target_lifted': True,
        'release_commanded': True,
        'delivery_supported': True,
        'target_held': False,
        'target_jaw_contact': False,
        'delivery_actuation_settled': True,
        'target_displaced_for_delivery': True,
    }
    for field, expected in required_booleans.items():
        require(metrics.get(field) is expected, field, metrics.get(field), expected)
    for field, limit in [
        ('delivery_distance_m', 0.10),
        ('target_speed_mps', 0.10),
        ('target_angular_speed_radps', 0.20),
    ]:
        value = metrics.get(field)
        require(finite_number(value) and value >= 0, field, value, 'finite nonnegative number')
        valid = value < limit if field == 'delivery_distance_m' else value <= limit
        require(valid, field, value, f'{"<" if field == "delivery_distance_m" else "<="} {limit}')


def validate_bench(bench, episode):
    require(
        type(bench.get('episode_id')) is int and bench['episode_id'] == episode,
        'bench episode',
        bench.get('episode_id'),
        episode,
    )
    require(
        type(bench.get('pose_revision')) is int and bench['pose_revision'] == 0,
        'pose_revision',
        bench.get('pose_revision'),
        'integer 0',
    )
    require(bench.get('requested_pose') == [], 'requested_pose', bench.get('requested_pose'), '[]')
    for field in ('root_immovable', 'root_torque_assist_enabled', 'kinematic_base_enabled'):
        require(bench.get(field) is False, field, bench.get(field), False)


class ReleaseObservation:
    maximum_gap_seconds = 0.5

    def __init__(self, episode):
        require(
            type(episode) is int and episode >= 0,
            'expected episode',
            episode,
            'nonnegative integer',
        )
        self.episode = episode
        self.last_stamp = None
        self.first_released_stamp = None
        self.completed_at = None
        self.maximum_gap = 0.0
        self.samples = 0
        self.running_observed = False

    def observe(self, stamp, competition):
        require(finite_number(stamp), 'sample timestamp', stamp, 'finite monotonic timestamp')
        require(
            type(competition.get('episode_id')) is int
            and competition['episode_id'] == self.episode,
            f'episode at {stamp:.6f}',
            competition.get('episode_id'),
            self.episode,
        )
        if self.last_stamp is not None:
            require(stamp > self.last_stamp, 'sample order', stamp, f'> {self.last_stamp}')
            gap = stamp - self.last_stamp
            if self.first_released_stamp is not None:
                require(
                    gap <= self.maximum_gap_seconds, 'physical sample gap', gap, '<= 0.5 seconds'
                )
                self.maximum_gap = max(self.maximum_gap, gap)
        self.last_stamp = stamp
        state = competition.get('state')
        if state == 'ready' and self.first_released_stamp is None and not self.running_observed:
            return False
        require(
            state == 'running' or simulator_completed_delivery(competition),
            f'simulator state at {stamp:.6f}',
            state,
            'running or physically completed',
        )
        self.running_observed |= state == 'running'
        metrics = competition.get('judge_metrics', {})
        for field in (
            'target_lifted',
            'release_commanded',
            'delivery_supported',
            'target_held',
            'target_jaw_contact',
            'delivery_actuation_settled',
            'target_displaced_for_delivery',
            'delivery_distance_m',
            'target_speed_mps',
            'target_angular_speed_radps',
        ):
            require(field in metrics, field, None, 'physical feedback present')
        try:
            validate_release(metrics)
        except StabilityError as error:
            if self.first_released_stamp is None:
                return False
            raise StabilityError(
                f'episode {self.episode}, release sample {stamp:.6f}: {error}'
            ) from error
        if self.first_released_stamp is None:
            self.first_released_stamp = stamp
        self.samples += 1
        if self.completed_at is None:
            self.completed_at = stamp
        return True

    def summary(self):
        observed = (
            None
            if self.first_released_stamp is None
            else self.last_stamp - self.first_released_stamp
        )
        require(
            self.completed_at is not None,
            'release observation incomplete',
            observed,
            'a fresh sample confirming physical release',
        )
        return dict(
            passed=True,
            confirmation_mode='immediate',
            episode_id=self.episode,
            released_samples=self.samples,
            first_released_at=self.first_released_stamp,
            completed_at=self.completed_at,
            observed_seconds=self.completed_at - self.first_released_stamp,
            maximum_sample_gap_seconds=self.maximum_gap,
        )


def release_context_stopped(latest, received, episode, now):
    for channel in ('competition', 'bench', 'control'):
        age = now - received.get(channel, -math.inf)
        require(0 <= age < 1.0, f'{channel} heartbeat age', age, '0 <= age < 1 second')
    validate_bench(latest['bench'], episode)
    control = latest['control']
    require(
        type(control.get('episode_id')) is int and control['episode_id'] == episode,
        'control episode',
        control.get('episode_id'),
        episode,
    )
    require(
        control.get('state') in ('running', 'stopped'),
        'simulator control state',
        control,
        'running or physically completed',
    )
    if control.get('state') == 'stopped' and not simulator_completed_delivery(
        latest['competition']
    ):
        return False
    return control_is_stopped(control)


def wait_for_release_observation(node):
    """Confirm the first valid new physical sample, without a timed observation window."""
    episode = node.latest['competition']['episode_id']
    observation = ReleaseObservation(episode)
    last_received = node.received.get('competition')

    def complete():
        nonlocal last_received
        if not release_context_stopped(node.latest, node.received, episode, time.monotonic()):
            require(
                observation.first_released_stamp is None,
                'release control ownership and motion',
                node.latest['control'],
                'standing, no control owner and physically stopped',
            )
            return False
        received = node.received['competition']
        if received == last_received:
            return False
        last_received = received
        return observation.observe(received, node.latest['competition'])

    node.wait(complete, 'fresh physical release confirmation', 5.0)
    return observation.summary()


def audit_release_records(result, records):
    require(
        result.get('passed') is True and result.get('full_task_evaluated') is True,
        'workflow result',
        result.get('error', result.get('passed')),
        'passed full delivery',
    )
    action = result.get('grasp_action', {})
    require(
        action.get('status') == 4 and action.get('success') is True,
        'original grasp',
        action,
        'status 4 and success true',
    )
    terminal = result.get('competition', {})
    require(
        simulator_completed_delivery(terminal),
        'completed simulator lifecycle',
        terminal.get('state'),
        'stopped with measured delivery completion',
    )
    collisions = terminal.get('navigation_metrics', {}).get('collision_count')
    require(
        type(collisions) is int and collisions == 0,
        'navigation collisions',
        terminal.get('navigation_metrics'),
        'collision_count 0',
    )
    validate_release(terminal.get('judge_metrics', {}))
    observation = ReleaseObservation(terminal['episode_id'])
    physics_samples = 0
    window = result.get('release_observation', {})
    began, ended = window.get('first_released_at'), window.get('completed_at')
    require(
        finite_number(began) and finite_number(ended) and ended >= began,
        'release observation window',
        window,
        'finite ordered timestamps',
    )
    latest, received = {}, {}
    for record in records:
        channel = record['topic']
        latest[channel] = record['value']
        received[channel] = record['wall']
        if record['topic'] == 'bench':
            validate_bench(record['value'], terminal['episode_id'])
            physics_samples += 1
        elif record['topic'] == 'competition' and began <= record['wall'] <= ended:
            require(
                release_context_stopped(latest, received, terminal['episode_id'], record['wall']),
                'release control ownership and motion',
                latest.get('control'),
                'standing, no control owner and physically stopped',
            )
            observation.observe(record['wall'], record['value'])
    require(physics_samples > 100, 'physics evidence count', physics_samples, '> 100')
    summary = observation.summary()
    summary.update(
        passed=True,
        scope='physical release confirmation and unassisted physics evidence',
        physics_samples=physics_samples,
    )
    return summary
