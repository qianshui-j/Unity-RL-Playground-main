"""Start Unity through WebSocket and verify the ROS-owned delivery result."""
import argparse
import json
from pathlib import Path
import time

import rclpy
from aimdk_msgs.msg import HandStateArray, JointStateArray, UpperBodyCommandArray, McLocomotionVelocity
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from std_msgs.msg import String
from operator_client import request_operator

TARGETS = ('cup', 'medicinebottle', 'medicinebox', 'milk')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task-root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--target-index', type=int, choices=range(4), required=True)
    parser.add_argument('--timeout', type=float, default=600.)
    parser.add_argument('--repeat-start', action='store_true')
    parser.add_argument('--cancel-after', type=float)
    parser.add_argument('--operator-url', default='ws://127.0.0.1:8765/operator/')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('x02_complete_delivery_regression')
    latest, phases = {}, []
    peak_base_command = {'forward': 0.0, 'lateral': 0.0, 'angular': 0.0}
    evidence = (args.output / 'observer.jsonl').open('w', buffering=65536)
    node.create_timer(1., evidence.flush)

    def receive(key, message):
        try:
            value = json.loads(message.data)
        except ValueError:
            value = message.data
        latest[key] = value
        evidence.write(json.dumps(dict(wall=time.time(), topic=key, value=value), ensure_ascii=False) + '\n')

    for key, topic in [('competition','/eldercare/competition/status'),
                       ('control','/x2_sim/control/state'),
                       ('localization','/x2_sim/localization/state')]:
        node.create_subscription(String, topic, lambda message,k=key: receive(k,message), 20)

    def record_motion(key, message):
        if key == 'base_command':
            for axis in peak_base_command:
                peak_base_command[axis] = max(
                    peak_base_command[axis], abs(getattr(message, axis + '_velocity'))
                )
        evidence.write(json.dumps(dict(wall=time.time(), topic=key,
            value=message_to_ordereddict(message)), ensure_ascii=False) + '\n')

    node.create_subscription(UpperBodyCommandArray, '/mc/upper_body_command',
        lambda message: record_motion('upper_body_command', message), qos_profile_sensor_data)
    node.create_subscription(JointStateArray, '/aima/hal/joint/arm/state',
        lambda message: record_motion('arm_state', message), qos_profile_sensor_data)
    node.create_subscription(HandStateArray, '/aima/hal/joint/hand/state',
        lambda message: record_motion('hand_state', message), qos_profile_sensor_data)
    node.create_subscription(McLocomotionVelocity, '/aima/mc/locomotion/velocity',
        lambda message: record_motion('base_command', message), qos_profile_sensor_data)

    def wait(predicate, label, timeout):
        end, next_status = time.monotonic() + timeout, 0.
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
            if predicate():
                return
            if time.monotonic() >= next_status:
                print(label, json.dumps(latest.get('competition', {}), ensure_ascii=False), flush=True)
                next_status = time.monotonic() + 10.
        raise TimeoutError(label + ': ' + repr(latest.get('competition')))

    def ready():
        competition, control = latest.get('competition', {}), latest.get('control', {})
        return (competition.get('state') == control.get('state') == 'ready'
                and competition.get('episode_id') == control.get('episode_id'))

    report = {
        'passed': False, 'target': TARGETS[args.target_index], 'phases': phases,
        'peak_base_command': peak_base_command,
    }
    try:
        wait(ready, 'waiting for full production readiness', 180.)
        before = set(args.task_root.glob('*/result.json'))
        before_events = set(args.task_root.glob('*/events.jsonl'))
        results = []

        def result_ready():
            for path in set(args.task_root.glob('*/result.json')) - before:
                try:
                    result = json.loads(path.read_text())
                except (OSError, ValueError):
                    continue
                if result.get('target') == TARGETS[args.target_index] and result.get('seed') == 42:
                    results[:] = [(path, result)]
                    return True
            return False

        episode = latest['competition']['episode_id']
        accepted = request_operator(args.operator_url, 'start', episode_id=episode,
                                    target_index=args.target_index, seed=42)
        assert accepted['success'], accepted['message']
        wait(lambda: latest.get('competition', {}).get('state') == 'running', 'task accepted', 15.)
        wait(lambda: bool(set(args.task_root.glob('*/events.jsonl')) - before_events),
             'ROS task admitted from Unity state', 30.)
        if args.repeat_start:
            duplicate = request_operator(args.operator_url, 'start', episode_id=episode,
                                         target_index=args.target_index, seed=42)
            assert not duplicate['success'], 'Duplicate start was accepted'
            report['duplicate_rejected'] = True
        if args.cancel_after is not None:
            started = time.monotonic()
            wait(lambda: time.monotonic() - started >= args.cancel_after, 'cancellation trigger', args.cancel_after + 2)
            reset = request_operator(args.operator_url, 'reset', episode_id=episode)
            assert reset['success'], reset['message']
            wait(lambda: ready() and latest['competition']['episode_id'] == reset['episode_id'],
                 'reset and renewed readiness', 90.)
            wait(result_ready, 'old child action cleanup', 45.)
            assert not results[0][1].get('cleanup_error'), results[0][1]
            report['cleanup_result_path'] = str(results[0][0])
            report['cancellation_recovered'] = True
            report['passed'] = True
            return
        wait(result_ready, 'full delivery result', args.timeout)
        path, result = results[0]
        report.update(result_path=str(path), result=result)
        assert result.get('passed') is True, result.get('error')
        assert result.get('full_task_evaluated') is True
        assert not result.get('cleanup_error')
        assert result.get('competition', {}).get('state') == 'stopped'
        assert result['competition'].get('delivery_completed') is True
        terminal = request_operator(args.operator_url, 'status')
        assert terminal['state'] == 'stopped' and terminal['delivery_completed'] is True
        terminal_time = terminal['elapsed_sec']
        checked_at = time.monotonic()
        wait(lambda: time.monotonic() - checked_at >= 0.5, 'frozen completion timer', 2.0)
        assert request_operator(args.operator_url, 'status')['elapsed_sec'] == terminal_time
        confirmation = result.get('release_observation') or {}
        assert confirmation.get('passed') is True, 'Missing successful physical release confirmation'
        assert confirmation.get('confirmation_mode') == 'immediate', 'Unexpected release completion policy'
        phases[:] = [entry['phase'] for entry in result.get('phases', [])]
        assert phases and phases[-1] == 'finished'
        assert len(set(args.task_root.glob('*/result.json')) - before) == 1
        report['passed'] = True
        print('PASS complete delivery', TARGETS[args.target_index], flush=True)
    except Exception as error:
        report['error'] = repr(error)
        raise
    finally:
        (args.output / 'result.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
        evidence.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
