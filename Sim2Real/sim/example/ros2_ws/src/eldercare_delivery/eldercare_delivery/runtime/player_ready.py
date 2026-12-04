import argparse
import json
import os
from pathlib import Path
import time


def player_is_ready(latest, now):
    if not all(
        name in latest and 0 <= now - latest[name][0] < 0.5 for name in ('control', 'competition')
    ):
        return False
    control = latest['control'][1]
    competition = latest['competition'][1]
    return (
        control.get('state') == competition.get('state') == 'ready'
        and type(control.get('episode_id')) is int
        and type(competition.get('episode_id')) is int
        and control['episode_id'] == competition['episode_id']
        and isinstance(control.get('session_id'), str)
        and bool(control['session_id'])
        and control.get('hardware_ready') is True
        and control.get('owner') == ''
    )


def main():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String

    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--timeout', type=float, default=60.0)
    options = parser.parse_args()
    if options.timeout <= 0 or options.output.exists():
        parser.error('positive timeout and new evidence path required')
    rclpy.init()
    node = Node('readonly_player_startup_' + str(os.getpid()))
    latest = {}
    records = []

    def receive(message, name):
        latest[name] = (time.monotonic(), json.loads(message.data))

    for topic, name in (
        ('/x2_sim/control/state', 'control'),
        ('/eldercare/competition/status', 'competition'),
    ):
        node.create_subscription(
            String, topic, lambda message, name=name: receive(message, name), 10
        )
    deadline = time.monotonic() + options.timeout
    summary = dict(passed=False, hardware_commands_sent=False, ui_required=False)
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.03)
            now = time.monotonic()
            if not player_is_ready(latest, now):
                continue
            control = latest['control'][1]
            records.append(dict(wall=now, control=control, competition=latest['competition'][1]))
            summary.update(passed=True, observed_seconds=0.0)
            print('Unity confirmed stable Ready; starting delivery observer', flush=True)
            break
        else:
            raise TimeoutError('Unity did not reach Ready; delivery startup forbidden')
    except Exception as error:
        summary['error'] = str(error)
        raise
    finally:
        summary['records'] = records
        options.output.parent.mkdir(parents=True, exist_ok=True)
        with options.output.open('x') as stream:
            json.dump(summary, stream, indent=2)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
