"""Verify the ROS reference graph consumes Unity TF and recovers after localization reset."""
import argparse
import json
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import Pose
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from operator_client import request_operator


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--operator-url', default='ws://127.0.0.1:8765/operator/')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('x02_navigation_localization_probe')
    state, observations = {}, []
    node.create_subscription(String, '/x2_sim/localization/state',
        lambda message: (state.clear(), state.update(json.loads(message.data))), 10)
    node.create_subscription(Odometry, '/odom', observations.append, 10)
    command = node.create_publisher(String, '/integrated_command',
        QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL))
    pose = node.create_publisher(Pose, '/relocalization_pose',
        QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    planner = node.create_client(GetState, '/planner_server/get_state')
    report = {'passed': False, 'lifecycle_states': []}

    def wait(predicate, label, seconds=30):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.03)
            if predicate():
                return
        raise TimeoutError(label + ': ' + repr(state))

    def call(client, request):
        wait(client.service_is_ready, 'service discovery')
        future = client.call_async(request)
        wait(future.done, 'service response')
        return future.result()

    def lifecycle(expected):
        end = time.monotonic() + 35
        while time.monotonic() < end:
            result = call(planner, GetState.Request()).current_state
            report['lifecycle_states'].append(result.id)
            if result.id == expected:
                return
            rclpy.spin_once(node, timeout_sec=.1)
        raise TimeoutError(f'planner lifecycle did not reach {expected}')

    try:
        wait(lambda: state.get('state') == 'located' and observations, 'initialization and root odometry')
        lifecycle(3)
        current = observations[-1]
        assert current.header.frame_id == 'map' and current.child_frame_id == 'base_link'
        assert current.pose.pose.position.z > .5
        assert len(node.get_publishers_info_by_topic('/tf')) == 1
        old = state['generation']
        command.publish(String(data='start_relocalization:99999'))
        wait(lambda: state.get('generation', 0) > old and state.get('state') == 'failed', 'invalid map')
        lifecycle(2)
        command.publish(String(data='start_relocalization:1'))
        wait(lambda: state.get('state') == 'waiting_for_pose', 'new attempt')
        deadline = time.monotonic() + 1.15
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.03)
        initial = Pose()
        initial.position.x, initial.position.y = 51., 26.
        initial.orientation.w = 1.
        pose.publish(initial)
        wait(lambda: state.get('state') == 'located', 'fresh localization')
        lifecycle(3)
        old = state['generation']
        assert request_operator(args.operator_url, 'reset')['success']
        wait(lambda: state.get('generation', 0) > old, 'new reset epoch')
        wait(lambda: state.get('state') == 'located', 'automatic reset initialization')
        lifecycle(3)
        assert len(node.get_publishers_info_by_topic('/tf')) == 1
        report['base_height'] = observations[-1].pose.pose.position.z
        report['state'] = dict(state)
        report['passed'] = True
        print('PASS ROS initialization, Unity-only TF, localization loss pause and reset recovery.', flush=True)
    except Exception as error:
        report['error'] = repr(error)
        raise
    finally:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2) + '\n')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
