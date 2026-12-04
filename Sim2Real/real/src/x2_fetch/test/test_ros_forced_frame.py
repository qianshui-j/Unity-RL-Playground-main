"""A final box must pin its own RGB frame, including cross-topic reordering."""
import os
import pytest
rclpy = pytest.importorskip('rclpy')
pytestmark = pytest.mark.skipif(
    os.environ.get('ROS_DOMAIN_ID') != '187' or os.environ.get('ROS_LOCALHOST_ONLY') != '1',
    reason='Isolated localhost domain 187 required')


def test_forced_frame_is_exact_fresh_and_single_use(monkeypatch):
    from sensor_msgs.msg import Image
    from geometry_msgs.msg import PolygonStamped, Point32
    from std_msgs.msg import Header
    from x2_grasp.msg import GroundingCommand
    from x2_grasp.grounding_node import GroundingNode
    # Leave the queue available for inspection; no cloud worker/network call.
    monkeypatch.setattr(GroundingNode, '_worker_loop', lambda self: None)
    rclpy.init(args=['--ros-args','-p','api_key:=isolated-test',
        '-p','require_forced_bbox:=true','-p','require_forced_frame:=true'])
    node = GroundingNode()
    acks, errors = [], []
    monkeypatch.setattr(node._forced_ready_publisher,'publish',acks.append)
    monkeypatch.setattr(node,'_publish_error',lambda *args:errors.append(args))
    try:
        image = Image(width=40,height=40,encoding='bgr8',step=120,data=bytes([100])*4800)
        image.header = Header(stamp=node.get_clock().now().to_msg(),frame_id='camera')
        box = PolygonStamped(header=image.header)
        box.polygon.points = [Point32(x=5.,y=5.),Point32(x=25.,y=30.)]
        node._on_forced_bbox(box)
        assert not acks and node._forced_image is None
        node._on_image(image)
        assert acks == [image.header] and node._forced_image is image
        newer = Image(width=40,height=40,encoding='bgr8',step=120,data=bytes([200])*4800)
        newer.header = Header(stamp=node.get_clock().now().to_msg(),frame_id='camera')
        node._on_image(newer)
        node._on_target(GroundingCommand(request_id='selected',target='bottle'))
        request = node._requests.get_nowait();node._requests.task_done()
        assert (request.stamp_sec,request.stamp_nanosec) == (image.header.stamp.sec,image.header.stamp.nanosec)
        assert request.forced_pixel == (5,5,25,30)
        node._on_target(GroundingCommand(request_id='replay',target='bottle'))
        assert errors and node._requests.empty()
        box.header.stamp.sec -= 3
        node._on_forced_bbox(box)
        assert len(acks)==1 and node._forced_image is None
    finally:
        node.stop();node.destroy_node();rclpy.shutdown()
