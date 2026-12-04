"""Measure localization under the running service graph without changing it."""
import argparse
import json
from pathlib import Path
import statistics
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=15.)
    args = parser.parse_args()
    if args.seconds < 10.:
        parser.error('measure for at least ten seconds')
    rclpy.init()
    node = rclpy.create_node('x02_readonly_localization_rate')
    samples, states = [], []
    qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(Odometry, '/slam/lidar_odom',
        lambda message: samples.append((time.monotonic(), message)), qos)
    node.create_subscription(String, '/x2_sim/localization/state',
        lambda message: states.append(json.loads(message.data)), 100)
    report = {'passed': False}
    try:
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
        assert len(samples) >= 2, 'No localization interval'
        wall = [sample[0] for sample in samples]
        stamps = [message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
                  for _, message in samples]
        gaps = [b-a for a, b in zip(wall, wall[1:])]
        hz = (len(wall)-1)/(wall[-1]-wall[0])
        writers = node.get_publishers_info_by_topic('/slam/lidar_odom')
        tf_writers = node.get_publishers_info_by_topic('/tf')
        static_writers = node.get_publishers_info_by_topic('/tf_static')
        report.update(samples=len(samples), hz=hz, median_gap=statistics.median(gaps),
            maximum_gap=max(gaps), writer_count=len(writers),
            tf_writer_count=len(tf_writers), tf_static_writer_count=len(static_writers),
            epochs=list({(state.get('session_id'), state.get('generation')) for state in states}),
            states=list({state.get('state') for state in states}))
        assert states and all(state.get('state') == 'located' for state in states)
        assert len(report['epochs']) == 1, 'Relocalization occurred during rate measurement'
        assert all(a < b for a, b in zip(stamps, stamps[1:])), 'Repeated/reversed sample stamp'
        assert all(message.header.frame_id == 'map' and message.child_frame_id == 'torso_link'
                   for _, message in samples)
        assert len(writers) == 1
        assert len(tf_writers) == 1, 'Multiple robot TF publishers in the running graph'
        assert not static_writers, 'Unexpected static TF authority in the running graph'
        assert writers[0].qos_profile.reliability == ReliabilityPolicy.RELIABLE
        assert writers[0].qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
        assert 9.5 <= hz <= 10.5, f'Observed rate {hz:.4f} Hz'
        report['passed'] = True
    except Exception as error:
        report['error'] = repr(error)
        raise
    finally:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2) + '\n')
        print(json.dumps(report, indent=2), flush=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
