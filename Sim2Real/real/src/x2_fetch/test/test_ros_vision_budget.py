"""Real RGB-D executable and HTTP preview with synthetic images, isolated DDS only."""
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import threading
import time
from urllib.request import urlopen
from urllib.error import HTTPError, URLError

import pytest
rclpy = pytest.importorskip('rclpy')
pytestmark = pytest.mark.skipif(
    os.environ.get('ROS_DOMAIN_ID') != '187' or os.environ.get('ROS_LOCALHOST_ONLY') != '1',
    reason='Isolated localhost ROS domain 187 required')


def wait(predicate, timeout=15):
    deadline = time.monotonic()+timeout
    while not predicate():
        if time.monotonic() > deadline:
            raise AssertionError('timed out')
        time.sleep(.05)


@pytest.mark.parametrize('alignment_mode',['aligned','software'])
def test_vision_sleeps_resumes_and_preview_is_on_demand(tmp_path,alignment_mode):
    import cv2
    import numpy as np
    from ament_index_python.packages import get_package_prefix
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import Image, CameraInfo
    from std_msgs.msg import Bool, String, Header
    from geometry_msgs.msg import PolygonStamped, Point32, PointStamped
    from x2_grasp.msg import PerceptionStatus
    from x2_grasp.grounding_node import GroundingNode

    rclpy.init(args=['--ros-args', '-p', 'vision_gate_topic:=/x2_fetch/vision_enabled',
                     '-p', 'api_key:=isolated-test', '-p', 'base_url:=https://127.0.0.1:1'])
    robot = Node('synthetic_vision_source')
    grounding = GroundingNode()
    executor = SingleThreadedExecutor()
    executor.add_node(robot); executor.add_node(grounding)
    thread = threading.Thread(target=executor.spin, daemon=True)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)
    gate = robot.create_publisher(Bool, '/x2_fetch/vision_enabled', latched)
    status = robot.create_publisher(String, '/x2_fetch/status', latched)
    root = '/aima/hal/sensor/rgbd_head_front/'
    rgb = robot.create_publisher(Image, root+'rgb_image', qos_profile_sensor_data)
    depth = robot.create_publisher(Image, root+'depth_image', qos_profile_sensor_data)
    infos = [robot.create_publisher(CameraInfo, root+x+'_camera_info', qos_profile_sensor_data)
             for x in ('rgb', 'depth')]
    ready, points, debug, xyz = [], [], [], []
    robot.create_subscription(Header, '/x2_rgbd_localizer/frame_ready', ready.append, qos_profile_sensor_data)
    robot.create_subscription(PerceptionStatus, '/x2_rgbd_localizer/status', points.append, 10)
    robot.create_subscription(PointStamped, '/x2_rgbd_localizer/target_point', xyz.append, 10)
    hold = robot.create_publisher(Header, '/x2_grasp/grounding_image_stamp', 10)
    bbox = robot.create_publisher(PolygonStamped, '/x2_rgbd_localizer/detection_bbox', 10)
    active = [False]; heartbeat = [True]
    def state_tick():
        if heartbeat[0]:
            gate.publish(Bool(data=active[0]))
            status.publish(String(data=json.dumps(dict(vision_enabled=active[0],
                web_grasp_enabled=active[0], stage='waiting_for_selection' if active[0] else 'returning'))))
    rgb_data = bytes([100, 120, 140])*(1280*720)
    depth_data = np.full((720, 1280), 1000, dtype=np.uint16).tobytes()
    def images():
        stamp = robot.get_clock().now().to_msg()
        for pub, encoding, step, data in [(rgb, 'rgb8', 3840, rgb_data), (depth, '16UC1', 2560, depth_data)]:
            msg = Image(height=720, width=1280, encoding=encoding, step=step, data=data)
            msg.header = Header(stamp=stamp, frame_id='camera'); pub.publish(msg)
        for pub in infos:
            msg = CameraInfo(width=1280, height=720, distortion_model='plumb_bob')
            msg.header = Header(stamp=stamp, frame_id='camera')
            msg.k = [500., 0., 640., 0., 500., 360., 0., 0., 1.]
            msg.p = [500., 0., 640., 0., 0., 500., 360., 0., 0., 0., 1., 0.]
            if alignment_mode=='software':msg.d=[.01,-.001,.0001,-.0001,0.]
            pub.publish(msg)
    robot.create_timer(.2, state_tick); robot.create_timer(.1, images)
    config = tmp_path/'viewer.yaml'
    config.write_text('x2_grounding:\n  ros__parameters:\n    api_key: isolated-test\n    base_url: https://127.0.0.1:1\nx2_grasp_node:\n  ros__parameters:\n    grasp_plane_z: 0.18\n')
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0)); port = sock.getsockname()[1]
    processes = []; logs = []
    def start(command, filename):
        log = (tmp_path/filename).open('w'); logs.append(log)
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        processes.append(process)
    def get(path):
        try:
            with urlopen(f'http://127.0.0.1:{port}{path}', timeout=2) as response:
                return response.read()
        except (HTTPError, URLError):
            return None
    def info():
        data = get('/status')
        return json.loads(data) if data else {}
    try:
        start([str(Path(get_package_prefix('x2_grasp'))/'lib/x2_grasp/rgbd_localizer'),
               '--ros-args', '-p', 'vision_gate_topic:=/x2_fetch/vision_enabled',
               '-p', 'alignment_mode:='+alignment_mode, '-p','rgb_coordinate_mode:=raw',
               '-p','software_extrinsics_set:=true','-p', 'target_frame:=camera'], 'localizer.log')
        start([sys.executable, '-m', 'x2_fetch.camera_viewer', '--low-cpu',
               '--config', str(config), '--port', str(port)], 'viewer.log')
        thread.start()
        wait(lambda:bool(info()), 30)
        assert get('/frame.jpg') is None
        time.sleep(.4)
        assert rgb.get_subscription_count() == 0 and depth.get_subscription_count() == 0
        assert grounding._latest_image is None

        active[0] = True
        wait(lambda:len(ready)>3 and grounding._latest_image is not None)
        grounding._forced_pixel = (1, 1, 10, 10)
        grounding._forced_at = time.monotonic()
        # Viewer demand expires, while RGB-D and grounding remain ready at the table.
        time.sleep(2.5)
        wait(lambda:rgb.get_subscription_count()==2)
        before = info()['frames']
        time.sleep(.5)
        assert info()['frames'] == before
        assert get('/frame.jpg') is None  # First request wakes a single image subscription.
        wait(lambda:info().get('frames', 0)>before)
        jpeg = get('/frame.jpg')
        assert jpeg is not None
        image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        assert image.shape[:2] == (360, 640)
        status_info = info()
        assert (status_info['raw_width'], status_info['raw_height']) == (1280, 720)
        wait(lambda:info().get('fetch_enabled'))
        assert rgb.get_subscription_count()==3  # No duplicate viewer subscription.

        debug_sub = robot.create_subscription(Image, '/x2_rgbd_localizer/aligned_depth', debug.append, qos_profile_sensor_data)
        wait(lambda:bool(debug))
        assert debug[-1].width==1280 and debug[-1].encoding=='32FC1'
        robot.destroy_subscription(debug_sub)
        pinned = ready[-1]
        hold.publish(pinned)
        time.sleep(.3)
        # Pin survives image-stream pause so an already running grasp can finish.
        active[0] = False
        wait(lambda:rgb.get_subscription_count()==0 and depth.get_subscription_count()==0)
        assert grounding._latest_image is None
        assert get('/frame.jpg') is None
        message = PolygonStamped(header=pinned)
        message.polygon.points = [Point32(x=620., y=340.), Point32(x=660., y=380.)]
        bbox.publish(message)
        wait(lambda:bool(points))
        assert points[-1].success, points[-1].error
        wait(lambda:bool(xyz))
        assert xyz[-1].point.z == pytest.approx(1.)
        ready_count = len(ready)
        time.sleep(.4)
        assert len(ready) == ready_count

        resumed_at=robot.get_clock().now().nanoseconds
        active[0] = True
        wait(lambda:len(ready)>ready_count+2)
        assert all(m.stamp.sec*10**9+m.stamp.nanosec>=resumed_at for m in ready[ready_count:])
        assert grounding._forced_pixel is None and grounding._forced_at is None
        points.clear(); bbox.publish(message)
        wait(lambda:bool(points))
        assert not points[-1].success  # A new session must not reuse old pinned depth.
        heartbeat[0] = False
        wait(lambda:rgb.get_subscription_count()==0 and depth.get_subscription_count()==0, 6)
        assert grounding._latest_image is None
        assert all(p.poll() is None for p in processes)
    finally:
        for process in processes:
            if process.poll() is None: process.send_signal(signal.SIGINT)
        for process in processes:
            try: process.wait(timeout=8)
            except subprocess.TimeoutExpired: process.kill(); process.wait()
        executor.shutdown(timeout_sec=3)
        if thread.is_alive(): thread.join(timeout=3)
        grounding.stop(); grounding.destroy_node(); robot.destroy_node(); rclpy.shutdown()
        for log in logs: log.close()
