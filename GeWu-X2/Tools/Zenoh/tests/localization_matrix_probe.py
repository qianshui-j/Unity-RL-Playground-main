"""Validate real Player poses, map registration, switching and timeout through AIMDK."""
import argparse
import json
import math
import os
from pathlib import Path
import statistics
import time

import rclpy
from aimdk_msgs.srv import GetStoredMapByName
from geometry_msgs.msg import Pose, Pose2D
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_of(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--windows-bridge', action='store_true')
    args = parser.parse_args()
    xml = 'cyclonedds-windows.xml' if args.windows_bridge else 'cyclonedds.xml'
    os.environ['CYCLONEDDS_URI'] = str(
        Path(__file__).resolve().parents[3] / 'Assets/StreamingAssets/ZenohBridge' / xml)
    rclpy.init()
    node = rclpy.create_node('x02_localization_matrix')
    state, bench, samples = {}, {}, []
    buffer = Buffer(node=node)
    listener = TransformListener(buffer, node)
    node.create_subscription(String, '/x2_sim/localization/state',
        lambda msg: (state.clear(), state.update(json.loads(msg.data))), 10)
    node.create_subscription(String, '/x2_sim/bench/state',
        lambda msg: (bench.clear(), bench.update(json.loads(msg.data))), 10)
    node.create_subscription(Odometry, '/slam/lidar_odom',
        lambda msg: samples.append((time.monotonic(), msg)), 100)
    command = node.create_publisher(String, '/integrated_command',
        QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL))
    pose = node.create_publisher(Pose, '/relocalization_pose',
        QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    placement = node.create_publisher(Pose2D, '/x2_sim/bench/initial_pose', 10)
    query = node.create_client(GetStoredMapByName, '/aimdk_5Fmsgs/srv/GetStoredMapByName')
    reset = node.create_client(Trigger, '/x2_sim/bench/reset')
    report = {'passed': False, 'stations': [], 'switches': []}

    def wait(predicate, label, timeout=15):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)
            if predicate():
                return
        raise TimeoutError(label + ': ' + repr(state))

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)

    def call(client, request):
        wait(client.service_is_ready, 'service discovery', 30)
        future = client.call_async(request)
        wait(future.done, 'service response')
        return future.result()

    def tf(parent, child, stamp=None):
        found = []
        def ready():
            try:
                found[:] = [buffer.lookup_transform(parent, child, stamp or Time()).transform]
                return True
            except TransformException:
                return False
        wait(ready, parent + ' <- ' + child)
        return found[0]

    def localize(map_id, u, v, yaw):
        generation = state.get('generation', -1)
        wait(lambda: command.get_subscription_count() > 0, 'command reader')
        command.publish(String(data=f'start_relocalization:{map_id}'))
        wait(lambda: state.get('generation', -1) > generation and
             state.get('state') == 'waiting_for_pose', 'waiting for live estimate')
        first = len(samples)
        spin(1.15)
        estimate = Pose()
        estimate.position.x, estimate.position.y = float(u), float(v)
        estimate.orientation.z, estimate.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        pose.publish(estimate)
        wait(lambda: state.get('state') == 'located' and len(samples) >= first + 10, 'localization')
        return samples[-1][1]

    def expected(x, y, yaw, map_id):
        if map_id == 1:
            return x, y, yaw, 0.
        c, s = math.cos(.65), math.sin(.65)
        return c*x-s*y+1.3, s*x+c*y-.8, yaw+.65, .25

    try:
        wait(lambda: bool(state) and bool(bench), 'diagnostic Player ready', 30)
        first_map = call(query, GetStoredMapByName.Request(map_name='eldercare'))
        second_map = call(query, GetStoredMapByName.Request(map_name='eldercare_registered'))
        assert first_map.code == second_map.code == 0
        assert first_map.map_id == 1 and second_map.map_id == 2
        assert list(first_map.data) == list(second_map.data)
        info = first_map.map_info
        for x, y, heading in ((.508, 1.743, 0.), (.35, 1.55, .7), (-.05, 1.65, -.8)):
            revision = bench.get('pose_revision', 0)
            placement.publish(Pose2D(x=x, y=y, theta=heading))
            wait(lambda: bench.get('pose_revision', 0) > revision, 'bench pose accepted')
            response = call(reset, Trigger.Request())
            assert response.success, response.message
            wait(lambda: state.get('state') == 'idle', 'placement reset')
            spin(1.5)
            u = (x-info.origin.position.x)/info.resolution-.5
            v = info.height-.5-(y-info.origin.position.y)/info.resolution
            row, column = info.height-1-int(math.floor(v)), int(math.floor(u))
            assert first_map.data[row*info.width+column] == 0
            for map_id in (1, 2, 1):
                message = localize(map_id, u, v, heading + (.65 if map_id == 2 else 0))
                actual = tf('map', 'base_link', Time.from_msg(message.header.stamp))
                ex, ey, angle, ground = expected(x, y, heading, map_id)
                error = math.hypot(actual.translation.x-ex, actual.translation.y-ey)
                yaw_error = math.atan2(math.sin(yaw_of(actual.rotation)-angle),
                                       math.cos(yaw_of(actual.rotation)-angle))
                assert error < .06, error
                assert abs(yaw_error) < .08, yaw_error
                assert actual.translation.z > ground + .5
                assert message.pose.pose.position.z > actual.translation.z + .1
                torso = tf('map', 'torso_link', Time.from_msg(message.header.stamp))
                assert math.dist(
                    (torso.translation.x, torso.translation.y, torso.translation.z),
                    (message.pose.pose.position.x, message.pose.pose.position.y, message.pose.pose.position.z)) < 1e-5
                report['stations'].append(dict(map_id=map_id, requested_world=[x,y,heading],
                    actual_map=[actual.translation.x,actual.translation.y,actual.translation.z],
                    position_error=error, yaw_error=yaw_error,
                    torso_height=message.pose.pose.position.z))
            report['switches'].append([1, 2, 1])
        start = len(samples)
        spin(12.)
        recent = samples[start:]
        assert len(recent) > 90
        wall = [stamp for stamp, _ in recent]
        frequency = (len(wall)-1)/(wall[-1]-wall[0])
        report['unloaded_frequency'] = dict(samples=len(wall), hz=frequency,
            median_gap=statistics.median(b-a for a,b in zip(wall,wall[1:])),
            maximum_gap=max(b-a for a,b in zip(wall,wall[1:])))
        assert 9.5 < frequency < 10.5, frequency
        generation = state['generation']
        command.publish(String(data='start_relocalization:1'))
        wait(lambda: state.get('generation', 0) > generation and
             state.get('state') == 'waiting_for_pose', 'timeout attempt')
        count = len(samples)
        wait(lambda: state.get('state') == 'failed', 'estimate timeout', 18)
        assert len(samples) <= count + 1
        assert 'timed out' in state.get('error', '')
        report['timeout_rejected'] = True
        command.publish(String(data='start_mapping'))
        wait(lambda: bool(state.get('last_command_error')), 'unsupported mapping diagnostic')
        assert state['state'] == 'failed'
        assert call(query, GetStoredMapByName.Request(map_name='eldercare')).map_id == 1
        report['mapping_unsupported'] = True
        report['passed'] = True
        print('PASS Player multi-position/orientation, registered map switching, unloaded 10 Hz and timeout.', flush=True)
    except Exception as error:
        report['error'] = repr(error)
        raise
    finally:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2) + '\n')
        listener.unregister()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
