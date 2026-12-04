"""The display projection must preserve XY/yaw without changing the real TF."""
import math

import pytest
pytest.importorskip("rclpy")
from geometry_msgs.msg import TransformStamped
from x2_fetch.robot_marker import make_markers


def test_negative_robot_height_remains_visible_on_map():
    tf = TransformStamped()
    tf.header.frame_id = "map"
    tf.transform.translation.x = 2.0
    tf.transform.translation.y = -3.0
    tf.transform.translation.z = -0.35
    # 90-degree yaw and 20-degree roll: rendering deliberately uses yaw only.
    tf.transform.rotation.x = math.sin(math.radians(10)) / math.sqrt(2)
    tf.transform.rotation.y = math.sin(math.radians(10)) / math.sqrt(2)
    tf.transform.rotation.z = math.cos(math.radians(10)) / math.sqrt(2)
    tf.transform.rotation.w = math.cos(math.radians(10)) / math.sqrt(2)
    footprint = [[.15,.25],[.15,-.25],[-.15,-.25],[-.15,.25]]
    outline, arrow, label = make_markers(tf, footprint, tf.header.stamp).markers
    assert outline.header.frame_id == "map"
    assert outline.pose.position.x == 2.0
    assert outline.pose.position.y == -3.0
    assert outline.pose.position.z > 0
    assert outline.points[0] == outline.points[-1]
    assert len(outline.points) == 5
    assert arrow.pose.orientation.z == pytest.approx(math.sqrt(.5))
    assert arrow.pose.orientation.x == arrow.pose.orientation.y == 0
    assert tf.transform.translation.z == -.35
    assert tf.transform.rotation.x != 0
    assert 0 < arrow.lifetime.nanosec < 1_000_000_000
    assert label.text == "X2"
