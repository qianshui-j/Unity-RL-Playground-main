import json
import time

import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import String

from eldercare_delivery.runtime.observation import SensorState


def test_generation_reset_clears_geometry_and_rejects_old_or_relabelled_odometry():
    rclpy.init()
    node = SensorState(use_bench_time=True)
    try:

        def state(generation, phase, stamp):
            node.receive_localization(
                String(
                    data=json.dumps(
                        dict(
                            session_id='player',
                            generation=generation,
                            state=phase,
                            map_name='eldercare',
                            located_stamp_sec=stamp,
                            located_stamp_nanosec=0,
                        )
                    )
                )
            )

        state(1, 'located', 100)
        message = Odometry()
        message.header.frame_id = 'map'
        message.header.stamp.sec = 101
        message.child_frame_id = 'base_link'
        message.pose.pose.position.z = 0.7
        message.pose.pose.orientation.w = 1.0
        node.receive('odom', message)
        assert node.latest['odom'].pose.pose.position.z == 0.7
        image = Image()
        image.header.stamp.sec = 101
        node.receive('rgb', image)
        node.receive('depth', image)
        assert node.rgbd_frames
        state(2, 'waiting_for_pose', 0)
        assert 'odom' not in node.latest and 'rgb' not in node.latest
        assert not node.rgbd_frames
        state(2, 'located', 200)
        node.receive('odom', message)
        assert 'odom' not in node.latest
        message.header.stamp.sec = 201
        message.child_frame_id = 'torso_link'
        node.receive('odom', message)
        assert 'odom' not in node.latest
        message.child_frame_id = 'base_link'
        node.receive('odom', message)
        assert node.latest['odom'] is message
        node.received['localization'] = time.monotonic() - 2
        node.latest.pop('odom')
        node.receive('odom', message)
        assert 'odom' not in node.latest
    finally:
        node.listener.unregister()
        node.destroy_node()
        rclpy.shutdown()
