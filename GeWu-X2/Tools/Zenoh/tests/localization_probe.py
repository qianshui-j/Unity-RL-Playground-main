"""Exercise standalone AIMDK localization, Unity TF and invalidation through DDS."""
import argparse
import json
import math
import os
from pathlib import Path
import time

import rclpy
from aimdk_msgs.srv import GetStoredMapByName
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String
from operator_client import request_operator
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--windows-bridge', action='store_true')
    parser.add_argument('--operator-url', default='ws://127.0.0.1:8765/operator/')
    parser.add_argument('--pixel-u', type=float, default=51.)
    parser.add_argument('--pixel-v', type=float, default=26.)
    parser.add_argument('--yaw', type=float, default=0.)
    args = parser.parse_args()
    configuration = 'cyclonedds-windows.xml' if args.windows_bridge else 'cyclonedds.xml'
    os.environ['CYCLONEDDS_URI'] = str(
        Path(__file__).resolve().parents[3] / 'Assets/StreamingAssets/ZenohBridge' / configuration)
    rclpy.init()
    node = rclpy.create_node('x02_localization_probe')
    report = {'passed': False, 'checks': [], 'parents': {}}
    state, samples, images, conflicts = {}, [], [], []
    parents = report['parents']
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
    retained = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    buffer = Buffer(node=node)
    listener = TransformListener(buffer, node)

    def receive_state(message):
        state.clear()
        state.update(json.loads(message.data))

    def receive_tf(message):
        for transform in message.transforms:
            child, parent = transform.child_frame_id, transform.header.frame_id
            if child in parents and parents[child] != parent:
                conflicts.append((child, parents[child], parent))
            parents[child] = parent

    node.create_subscription(String, '/x2_sim/localization/state', receive_state, 10)
    node.create_subscription(Odometry, '/slam/lidar_odom',
        lambda message: samples.append((time.monotonic(), message)), qos)
    node.create_subscription(TFMessage, '/tf', receive_tf,
                             QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT))
    node.create_subscription(Image, '/aima/hal/sensor/rgbd_head_front/rgb_image', images.append,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    command = node.create_publisher(String, '/integrated_command', retained)
    pose = node.create_publisher(Pose, '/relocalization_pose',
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    query = node.create_client(GetStoredMapByName, '/aimdk_5Fmsgs/srv/GetStoredMapByName')

    def wait(predicate, label, seconds=12):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.03)
            if predicate():
                return
        raise TimeoutError(label + ': ' + repr(state))

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.03)

    def call(client, request):
        wait(client.service_is_ready, 'service discovery', 30)
        future = client.call_async(request)
        wait(future.done, 'service response')
        return future.result()

    def begin(text, expected):
        old = state.get('generation', -1)
        wait(lambda: command.get_subscription_count() > 0, 'command reader')
        command.publish(String(data=text))
        wait(lambda: state.get('generation', -1) > old and state.get('state') == expected, text)

    def estimate(valid=True):
        initial = Pose()
        initial.position.x, initial.position.y = args.pixel_u, args.pixel_v
        initial.orientation.z = math.sin(args.yaw / 2) if valid else 0.
        initial.orientation.w = math.cos(args.yaw / 2) if valid else 0.
        spin(1.15)
        wait(lambda: pose.get_subscription_count() > 0, 'initial-pose reader')
        pose.publish(initial)

    def transform(parent, child, stamp=None):
        result = []
        def ready():
            try:
                result[:] = [buffer.lookup_transform(parent, child, stamp or Time())]
                return True
            except TransformException:
                return False
        wait(ready, f'{parent} <- {child}')
        return result[0]

    def no_old_history(label):
        spin(1.2)
        late = []
        subscription = node.create_subscription(Odometry, '/slam/lidar_odom', late.append, retained)
        try:
            spin(1.)
            report[label] = {
                'late_samples': len(late),
                'writer_count': len(node.get_publishers_info_by_topic('/slam/lidar_odom')),
            }
            assert not late, f'{label}: old localization replayed after invalidation'
        finally:
            node.destroy_subscription(subscription)

    try:
        wait(lambda: state.get('state') == 'idle', 'initially unlocalized', 30)
        spin(.7)
        assert not samples
        assert not buffer.can_transform('map', 'torso_link', Time())
        stored = call(query, GetStoredMapByName.Request(map_name='eldercare'))
        assert stored.code == 0 and stored.map_id == 1
        report['checks'].append('map query independent of navigation and no initial localization/root TF')
        begin('start_relocalization:unknown', 'failed')
        estimate()
        spin(.3)
        assert not samples
        begin('start_relocalization:1', 'waiting_for_pose')
        estimate(False)
        wait(lambda: state.get('state') == 'failed', 'invalid quaternion rejected')
        assert not samples
        report['checks'].append('invalid map ID and initial quaternion cannot produce localization')
        begin('start_relocalization:1', 'waiting_for_pose')
        estimate()
        wait(lambda: state.get('state') == 'located' and len(samples) >= 65, 'valid localization', 20)
        times = [wall for wall, _ in samples[-60:]]
        report['measured_hz'] = (len(times) - 1) / (times[-1] - times[0])
        assert 9.5 <= report['measured_hz'] <= 10.5, report['measured_hz']
        message = samples[-1][1]
        assert message.header.frame_id == 'map' and message.child_frame_id == 'torso_link'
        assert message.pose.pose.position.z > .6
        stamp = Time.from_msg(message.header.stamp)
        torso = transform('map', 'torso_link', stamp)
        actual = torso.transform.translation
        expected = message.pose.pose.position
        assert math.dist((actual.x, actual.y, actual.z), (expected.x, expected.y, expected.z)) < 1e-5
        pelvis_from_base = transform('x2_measured/pelvis', 'base_link', stamp).transform
        assert math.sqrt(sum(getattr(pelvis_from_base.translation, a)**2 for a in 'xyz')) < 1e-5
        base = transform('map', 'base_link', stamp).transform
        assert base.translation.z > .5
        report['base_position'] = [base.translation.x, base.translation.y, base.translation.z]
        report['torso_position'] = [expected.x, expected.y, expected.z]
        assert not conflicts, conflicts
        assert all('nav_base' not in name for name in [*parents, *parents.values()])
        assert parents['torso_link'] == 'map'
        assert parents['base_link'] == 'x2_measured/pelvis'
        located_ns = state['located_stamp_sec'] * 10**9 + state['located_stamp_nanosec']
        def localized_images():
            return [image for image in images
                if Time.from_msg(image.header.stamp).nanoseconds > located_ns]
        wait(lambda: bool(localized_images()), 'RGB image captured after localization')
        image = localized_images()[-1]
        report['image_stamp_ns'] = Time.from_msg(image.header.stamp).nanoseconds
        report['located_stamp_ns'] = located_ns
        transform('map', image.header.frame_id, Time.from_msg(image.header.stamp))
        transform('map', 'x2_measured/R_omnipicker_base_link', Time.from_msg(image.header.stamp))
        for side in ('L', 'R'):
            tool = f'x2_measured/{side}_omnipicker_base_link'
            for chain in ('narrow', 'wide'):
                parent = tool
                for segment in range(1, 5):
                    child = f'x2_measured/{side}_hand_{chain}{segment}_Link'
                    assert parents[child] == parent, (child, parents[child], parent)
                    transform('map', child, Time.from_msg(image.header.stamp))
                    parent = child
                assert parents[f'x2_measured/{side}_hand_{chain}_loop_Link'] == tool
        report['mechanical_gripper_frames'] = 20
        report['tf_writer_count'] = len(node.get_publishers_info_by_topic('/tf'))
        assert report['tf_writer_count'] == 1
        writers = node.get_publishers_info_by_topic('/slam/lidar_odom')
        assert len(writers) == 1
        assert writers[0].qos_profile.reliability == ReliabilityPolicy.RELIABLE
        assert writers[0].qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
        readers = node.get_subscriptions_info_by_topic('/integrated_command')
        assert any(r.qos_profile.reliability == ReliabilityPolicy.RELIABLE
                   and r.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for r in readers)
        report['checks'].append('10 Hz map/torso_link, reliable transient-local DDS endpoints and Unity-owned full TF')
        before = len(samples)
        begin('start_relocalization:99999', 'failed')
        no_old_history('invalid_map_history')
        assert len(samples) <= before + 2, 'localization continued after failure'
        begin('start_relocalization:1', 'waiting_for_pose')
        estimate()
        wait(lambda: state.get('state') == 'located' and len(samples) > before + 2, 'recovery')
        response = request_operator(args.operator_url, 'reset')
        assert response['success'], response['message']
        wait(lambda: state.get('state') == 'idle', 'reset invalidates localization')
        no_old_history('reset_history')
        report['checks'].append('failure/reset invalidate retained history, fresh command and pose restore localization')
        report['state'] = dict(state)
        report['passed'] = True
        print('PASS standalone AIMDK localization, full Unity TF, QoS and retained-history invalidation.', flush=True)
    except Exception as error:
        report['error'] = repr(error)
        raise
    finally:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
        listener.unregister()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
