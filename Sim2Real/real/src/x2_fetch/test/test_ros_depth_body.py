"""Same-frame bottle depth recovery through the installed C++ localizer."""
import os
import signal
import subprocess
import threading
import time
from types import SimpleNamespace

import pytest

rclpy = pytest.importorskip('rclpy')
pytestmark = pytest.mark.skipif(
    os.environ.get('ROS_DOMAIN_ID') != '187' or os.environ.get('ROS_LOCALHOST_ONLY') != '1',
    reason='Isolated localhost domain 187 required')


@pytest.mark.parametrize('missing', [False, True])
def test_installed_localizer_center_hole(tmp_path, missing):
    import numpy as np
    from ament_index_python.packages import get_package_prefix
    from sensor_msgs.msg import Image, CameraInfo
    from geometry_msgs.msg import PolygonStamped, Point32, Vector3Stamped, TransformStamped
    from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
    from std_msgs.msg import Header
    from x2_grasp.msg import PerceptionStatus
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init()
    node = rclpy.create_node('depth_body_source')
    pub = lambda typ, topic: node.create_publisher(typ, topic, qos_profile_sensor_data)
    transform = TransformStamped()
    transform.header.stamp = node.get_clock().now().to_msg()
    transform.header.frame_id = 'base_link'; transform.child_frame_id = 'camera'
    transform.transform.translation.z = .27
    transform.transform.rotation.x = -.5; transform.transform.rotation.y = .5
    transform.transform.rotation.z = -.5; transform.transform.rotation.w = .5
    broadcaster = StaticTransformBroadcaster(node); broadcaster.sendTransform(transform)
    rgb = pub(Image, '/depth_test/rgb')
    depth = pub(Image, '/depth_test/depth')
    rgb_info = pub(CameraInfo, '/depth_test/rgb_info')
    depth_info = pub(CameraInfo, '/depth_test/depth_info')
    bbox = node.create_publisher(PolygonStamped, '/x2_rgbd_localizer/detection_bbox', 10)
    frames, vectors, statuses = [], [], []
    node.create_subscription(Header, '/x2_rgbd_localizer/frame_ready', frames.append, qos_profile_sensor_data)
    node.create_subscription(Vector3Stamped, '/x2_rgbd_localizer/target_vector', vectors.append, qos_profile_sensor_data)
    node.create_subscription(PerceptionStatus, '/x2_rgbd_localizer/status', statuses.append, 10)
    raw_depth = np.zeros((100, 100), dtype=np.float32)
    if not missing:
        raw_depth[25:33, 47:54] = .6
        raw_depth[68:76, 47:54] = .6
    params = dict(rgb_image_topic='/depth_test/rgb', depth_image_topic='/depth_test/depth',
                  rgb_camera_info_topic='/depth_test/rgb_info', depth_camera_info_topic='/depth_test/depth_info',
                  target_frame='base_link', alignment_mode='aligned', rgb_coordinate_mode='raw')
    command = [get_package_prefix('x2_grasp')+'/lib/x2_grasp/rgbd_localizer', '--ros-args']
    for key, value in params.items():
        command += ['-p', f'{key}:={value}']
    log = (tmp_path/'localizer.log').open('w')
    process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
    try:
        deadline = time.monotonic()+15
        sent = False
        while not statuses and time.monotonic() < deadline:
            header = Header(stamp=node.get_clock().now().to_msg(), frame_id='camera')
            info = CameraInfo(header=header, width=100, height=100,
                k=[100.,0.,50.,0.,100.,50.,0.,0.,1.],
                p=[100.,0.,50.,0.,0.,100.,50.,0.,0.,0.,1.,0.],
                distortion_model='plumb_bob', d=[0.]*5)
            rgb_info.publish(info); depth_info.publish(info)
            rgb.publish(Image(header=header, width=100, height=100, encoding='bgr8', step=300, data=bytes(30000)))
            depth.publish(Image(header=header, width=100, height=100, encoding='32FC1', step=400, data=raw_depth.tobytes()))
            rclpy.spin_once(node, timeout_sec=.05)
            if frames and not sent:
                box = PolygonStamped(header=frames[-1])
                box.polygon.points = [Point32(x=30.,y=10.), Point32(x=70.,y=90.)]
                bbox.publish(box); sent = True
        assert statuses, (tmp_path/'localizer.log').read_text()
        status = statuses[-1]
        assert status.success == (not missing), status.error
        if missing:
            assert not vectors and 'center or body' in status.error
        else:
            deadline = time.monotonic()+2
            while not vectors and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.05)
            assert vectors and vectors[-1].header.stamp == box.header.stamp
            target = vectors[-1]
            assert target.vector.x == pytest.approx(.6)
            assert target.vector.y == pytest.approx(0.)
            assert target.vector.z == pytest.approx(.27)
            # The real recovered target reaches the existing correction branch.
            from x2_fetch.node import FetchNode
            stamp = target.header.stamp.sec*10**9+target.header.stamp.nanosec
            fetch = SimpleNamespace(lock=threading.RLock(), vector_history={stamp:target},
                depth_status_history={}, forced_ready_stamp=stamp, selected_id='selected',
                cfg=dict(approach_backend='rgbd_odom_mc', base_frame='base_link',
                         grasp_target_x_min=.24, grasp_target_x_max=.48,
                         grasp_target_y_min=-.60, grasp_target_y_max=-.10),
                stage=lambda value: None, check=lambda: None,
                get_logger=lambda: SimpleNamespace(info=lambda message: None),
                reacquire_at_destination=lambda: ({'id':'selected','stamp_ns':stamp}, (.6,0.,.27)),
                get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=stamp+100_000_000)))
            assert FetchNode.finalize_selection(fetch) is target
            assert 'method=body_fallback' in (tmp_path/'localizer.log').read_text()
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            process.kill(); process.wait()
        log.close(); node.destroy_node(); rclpy.shutdown()


@pytest.mark.parametrize('matching', [False, True])
def test_final_depth_error_belongs_to_requested_frame(matching):
    from x2_fetch.node import FetchNode
    from x2_grasp.msg import PerceptionStatus
    from builtin_interfaces.msg import Time
    stamp = 9_000_000_000
    node = SimpleNamespace(lock=threading.RLock(), depth_status_history={}, vector_history={},
        cfg={'approach_backend':'rgbd_odom_mc'}, selected_id='selected',
        stage=lambda value: None, check=lambda: None,
        reacquire_at_destination=lambda: ({'id':'selected','stamp_ns':stamp}, (0.,0.,0.)),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=11_000_000_000)))
    status = PerceptionStatus(image_stamp=Time(sec=9 if matching else 8),
        source='rgbd', stage='depth_localization', success=False,
        error='no valid depth in detection center or body: invalid=100 out_of_range=0')
    FetchNode.on_depth_status(node, status)
    with pytest.raises(RuntimeError, match='DEPTH_LOCALIZATION' if matching else '未同步确认'):
        FetchNode.finalize_selection(node)


@pytest.mark.parametrize('y', [-.144, .108, -.68])
def test_latest_target_replaces_old_prediction_without_delta_gate(y):
    from x2_fetch.node import FetchNode
    from geometry_msgs.msg import Vector3Stamped
    from std_msgs.msg import Header
    from builtin_interfaces.msg import Time
    stamp = 9_000_000_000
    target = Vector3Stamped(header=Header(stamp=Time(sec=9), frame_id='base_link'))
    target.vector.x, target.vector.y, target.vector.z = .370, y, .161
    node = SimpleNamespace(lock=threading.RLock(), vector_history={stamp:target},
        depth_status_history={}, forced_ready_stamp=stamp, selected_id='selected',
        cfg=dict(approach_backend='rgbd_odom_mc', base_frame='base_link',
                 grasp_target_x_min=.24, grasp_target_x_max=.48,
                 grasp_target_y_min=-.60, grasp_target_y_max=-.10),
        stage=lambda value: None, check=lambda: None,
        get_logger=lambda: SimpleNamespace(info=lambda message: None),
        reacquire_at_destination=lambda: ({'id':'selected','stamp_ns':stamp}, (.55,-.17,.2767103871)),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=stamp+100_000_000)))
    result = FetchNode.finalize_selection(node)
    assert result is (None if y==-.144 else target)
