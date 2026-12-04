"""Show a planar navigation symbol from live TF without publishing any TF."""
import json
import math
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Point
from tf2_ros import Buffer, TransformListener, TransformException
from visualization_msgs.msg import Marker, MarkerArray
import yaml


def make_markers(transform, footprint, stamp):
    """Project the navigation pose onto the map display plane, not the TF tree."""
    p, q = transform.transform.translation, transform.transform.rotation
    yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
    markers = []
    for identifier, kind in enumerate((Marker.LINE_STRIP, Marker.ARROW, Marker.TEXT_VIEW_FACING)):
        marker = Marker()
        marker.header.frame_id = transform.header.frame_id
        marker.header.stamp = stamp
        marker.ns = "x2_navigation_pose"
        marker.id, marker.type, marker.action = identifier, kind, Marker.ADD
        marker.pose.position.x, marker.pose.position.y = p.x, p.y
        marker.pose.position.z = 0.08
        marker.pose.orientation.z = math.sin(yaw / 2)
        marker.pose.orientation.w = math.cos(yaw / 2)
        marker.lifetime.nanosec = 600_000_000
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.0, 0.85, 0.25, 1.0
        markers.append(marker)
    outline, arrow, label = markers
    outline.scale.x = 0.04
    outline.points = [Point(x=float(x), y=float(y), z=0.0) for x, y in footprint + [footprint[0]]]
    arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.7, 0.12, 0.16
    arrow.color.r, arrow.color.g, arrow.color.b = 1.0, 0.35, 0.0
    label.text, label.scale.z = "X2", 0.25
    label.pose.position.y += 0.4
    label.pose.position.z = 0.12
    label.color.r, label.color.g, label.color.b = 0.0, 0.35, 1.0
    return MarkerArray(markers=markers)


class RobotMarker(Node):
    def __init__(self):
        super().__init__("x2_fetch_robot_marker")
        params_path = self.declare_parameter("nav2_params", "").value
        config = yaml.safe_load(Path(params_path).read_text())
        params = config["global_costmap"]["global_costmap"]["ros__parameters"]
        footprint = params["footprint"]
        self.footprint = json.loads(footprint) if isinstance(footprint, str) else footprint
        if len(self.footprint) < 3 or any(len(p) != 2 or not all(math.isfinite(v) for v in p)
                                         for p in self.footprint):
            raise ValueError("Nav2 footprint must contain at least three finite XY points")
        self.map_frame = params.get("global_frame", "map")
        self.base_frame = params.get("robot_base_frame", "base_link")
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(MarkerArray, "/x2_fetch/robot_marker", 1)
        self.create_timer(0.1, self.publish_pose)

    def publish_pose(self):
        try:
            tf = self.buffer.lookup_transform(self.map_frame, self.base_frame, Time())
            now = self.get_clock().now()
            age = (now - Time.from_msg(tf.header.stamp)).nanoseconds / 1e9
            if not 0 <= age <= 0.5:
                return  # Existing markers expire; never show a stale robot pose.
            self.publisher.publish(make_markers(tf, self.footprint, now.to_msg()))
        except TransformException:
            pass


def main():
    rclpy.init()
    node = RobotMarker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
