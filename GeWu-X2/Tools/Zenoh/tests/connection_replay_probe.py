"""Coordinate a real bridge outage and verify retained commands cannot resurrect localization."""
import argparse
import json
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--phase-file', type=Path, required=True)
    args = parser.parse_args()
    args.phase_file.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('x02_transport_replay_probe')
    state, samples = {}, []
    node.create_subscription(String, '/x2_sim/localization/state',
        lambda msg: (state.clear(), state.update(json.loads(msg.data))), 10)
    node.create_subscription(Odometry, '/slam/lidar_odom', samples.append, 10)
    command = node.create_publisher(String, '/integrated_command',
        QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL))
    pose = node.create_publisher(Pose, '/relocalization_pose',
        QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    report = {'passed': False}

    def phase(name):
        args.phase_file.write_text(json.dumps(dict(phase=name, state=state), indent=2) + '\n')
        print(name, flush=True)

    def wait(predicate, label, seconds=30):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.03)
            if predicate():
                return
        raise TimeoutError(label + ': ' + repr(state))

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.03)

    def begin():
        old = state.get('generation', -1)
        command.publish(String(data='start_relocalization:1'))
        wait(lambda: state.get('generation', -1) > old and
             state.get('state') == 'waiting_for_pose', 'fresh command')

    def estimate():
        initial = Pose()
        initial.position.x, initial.position.y = 51., 26.
        initial.orientation.w = 1.
        pose.publish(initial)

    try:
        wait(lambda: state.get('state') == 'idle' and command.get_subscription_count() > 0, 'initial session')
        begin()
        spin(1.15)
        estimate()
        wait(lambda: state.get('state') == 'located' and len(samples) >= 5, 'initial localization')
        generation = state['generation']
        report['session_before_outage'] = dict(state)
        phase('ready_for_outage')
        wait(lambda: not node.get_publishers_info_by_topic('/slam/lidar_odom'), 'bridge removed', 60)
        samples.clear()
        phase('outage_observed')
        # The controller keeps the bridge absent for at least three seconds before restarting it.
        wait(lambda: state.get('generation', -1) > generation and state.get('state') != 'located',
             'new invalidated generation after transport returns', 90)
        wait(lambda: state.get('state') == 'waiting_for_pose', 'retained command replayed', 20)
        assert not samples, 'Localization samples appeared during reconnect before a new pose'
        late_samples = []
        late_reader = node.create_subscription(Odometry, '/slam/lidar_odom', late_samples.append,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        spin(3.)
        assert not samples, 'Old pose or old retained localization established success'
        assert not late_samples, 'A late reader received retained localization after transport loss'
        node.destroy_subscription(late_reader)
        assert state['state'] != 'located'
        report['samples_during_reconnect'] = len(samples)
        report['late_samples_after_replay'] = len(late_samples)
        report['retained_command_without_new_pose_is_invalid'] = True
        report['state_after_replay'] = dict(state)
        begin()
        estimate()
        spin(.25)
        assert state['state'] == 'waiting_for_pose'
        spin(1.)
        estimate()
        wait(lambda: state.get('state') == 'located' and samples, 'fresh recovery')
        report['early_pose_ignored'] = True
        report['state_after_recovery'] = dict(state)
        report['passed'] = True
        phase('complete')
        print('PASS bridge outage/reconnect, retained control replay and fresh-pose recovery.', flush=True)
    except Exception as error:
        report['error'] = repr(error)
        phase('failed')
        raise
    finally:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2) + '\n')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
