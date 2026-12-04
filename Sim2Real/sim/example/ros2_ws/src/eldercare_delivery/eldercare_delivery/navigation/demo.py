#!/usr/bin/env python3
"""Replaceable ROS-side target selection for the ElderCare navigation task."""

import copy
import json
import math
import secrets
import time
from eldercare_delivery.navigation.pause_clock import PauseClock

import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String, UInt32
from std_srvs.srv import Trigger

from eldercare_delivery.msg import (
    NavigationCancel,
    NavigationGoal,
    NavigationStatus,
)


def quaternion_from_yaw(yaw):
    orientation = Pose().orientation
    orientation.z = math.sin(yaw * 0.5)
    orientation.w = math.cos(yaw * 0.5)
    return orientation


def select_docking_pose(target, robot_pose, stand_off, target_lateral_offset=0.0):
    """Place the base near the target with its pose in the arm workspace."""
    if stand_off <= 0.0 or not math.isfinite(stand_off):
        raise ValueError('stand_off must be finite and positive')
    if not math.isfinite(target_lateral_offset) or abs(target_lateral_offset) >= stand_off:
        raise ValueError('target_lateral_offset must be finite and inside stand_off')

    dx = target.pose.position.x - robot_pose.position.x
    dy = target.pose.position.y - robot_pose.position.y
    distance = math.hypot(dx, dy)
    if distance < 1e-6:
        raise ValueError('robot and target positions are coincident')

    result = copy.deepcopy(target)
    result.pose.position.x = target.pose.position.x - stand_off * dx / distance
    result.pose.position.y = target.pose.position.y - stand_off * dy / distance
    result.pose.position.z = 0.0
    target_bearing = math.atan2(dy, dx)
    local_forward = math.sqrt(stand_off * stand_off - target_lateral_offset * target_lateral_offset)
    result.pose.orientation = quaternion_from_yaw(
        target_bearing - math.atan2(target_lateral_offset, local_forward)
    )
    return result


def home_pose(frame_id, x, y, yaw):
    result = PoseStamped()
    result.header.frame_id = frame_id
    result.pose.position.x = x
    result.pose.position.y = y
    result.pose.orientation = quaternion_from_yaw(yaw)
    return result


def footprint_is_free(grid, x, y, radius):
    """Require the complete circular base footprint to be in known free cells."""
    resolution = grid.info.resolution
    if resolution <= 0.0:
        return False
    origin = grid.info.origin.position
    low_x = math.floor((x - radius - origin.x) / resolution)
    high_x = math.floor((x + radius - origin.x) / resolution)
    low_y = math.floor((y - radius - origin.y) / resolution)
    high_y = math.floor((y + radius - origin.y) / resolution)
    for row in range(low_y, high_y + 1):
        for column in range(low_x, high_x + 1):
            # Distance to the cell rectangle avoids missing obstacle corners.
            cell_x = origin.x + column * resolution
            cell_y = origin.y + row * resolution
            dx = max(cell_x - x, 0.0, x - cell_x - resolution)
            dy = max(cell_y - y, 0.0, y - cell_y - resolution)
            if dx * dx + dy * dy > radius * radius:
                continue
            if not (0 <= column < grid.info.width and 0 <= row < grid.info.height):
                return False
            value = grid.data[row * grid.info.width + column]
            if value < 0 or value >= 50:
                return False
    return True


def select_map_docking_pose(
    target,
    robot_pose,
    stand_off,
    grid,
    radius,
    target_lateral_offset=0.0,
    preferred_approach_angle=None,
    docking_yaw=None,
):
    """Choose a shelf approach with base clearance, preferring the robot side."""
    radial = select_docking_pose(target, robot_pose, stand_off, target_lateral_offset)
    target_x, target_y = target.pose.position.x, target.pose.position.y
    preferred = math.atan2(robot_pose.position.y - target_y, robot_pose.position.x - target_x)
    if preferred_approach_angle is not None:
        preferred = preferred_approach_angle
    candidates = []
    for step in range(72):
        angle = preferred + step * 2.0 * math.pi / 72.0
        x = target_x + stand_off * math.cos(angle)
        y = target_y + stand_off * math.sin(angle)
        if footprint_is_free(grid, x, y, radius):
            distance = math.hypot(x - robot_pose.position.x, y - robot_pose.position.y)
            angle_cost = (
                abs(math.remainder(angle - preferred, 2 * math.pi))
                if preferred_approach_angle is not None
                else 0.0
            )
            candidates.append((angle_cost, distance, x, y))
    if not candidates:
        raise ValueError('No footprint-clear docking pose exists around this target.')
    _, _, x, y = min(candidates)
    radial.pose.position.x, radial.pose.position.y = x, y
    target_bearing = math.atan2(target_y - y, target_x - x)
    local_forward = math.sqrt(stand_off * stand_off - target_lateral_offset * target_lateral_offset)
    radial.pose.orientation = quaternion_from_yaw(
        target_bearing - math.atan2(target_lateral_offset, local_forward)
    )
    if docking_yaw is not None:
        if not math.isfinite(docking_yaw):
            raise ValueError('docking_yaw must be finite')
        radial.pose.orientation = quaternion_from_yaw(docking_yaw)
    return radial


def pose_from_array(message, index):
    if index >= len(message.poses):
        raise ValueError(f'target index {index} is outside {len(message.poses)} poses')
    result = PoseStamped()
    result.header = copy.deepcopy(message.header)
    result.pose = copy.deepcopy(message.poses[index])
    return result


def parse_target_types(payload):
    """Return competition target types indexed by their published index."""
    try:
        value = json.loads(payload)
    except (TypeError, json.JSONDecodeError) as error:
        raise ValueError(f'invalid target metadata: {error}') from error
    targets = value.get('targets') if isinstance(value, dict) else None
    if not isinstance(targets, list):
        raise ValueError('target metadata must contain a targets array')
    result = {}
    for target in targets:
        if not isinstance(target, dict):
            raise ValueError('target metadata entries must be objects')
        index = target.get('index')
        target_type = target.get('type')
        if (
            not isinstance(index, int)
            or isinstance(index, bool)
            or not isinstance(target_type, str)
            or not target_type.strip()
        ):
            raise ValueError('target metadata requires integer index and string type')
        if index in result:
            raise ValueError(f'duplicate target metadata index {index}')
        result[index] = target_type.replace('_', '').lower()
    return result


class NavigationSession:
    """Track one replaceable request using a monotonic time source."""

    def __init__(self, timeout):
        if timeout <= 0.0 or not math.isfinite(timeout):
            raise ValueError('timeout must be finite and positive')
        self.timeout = timeout
        self.next_request_id = 1
        self.active_request_id = 0
        self.active_since = 0.0

    def begin(self, now):
        previous = self.active_request_id
        request_id = self.next_request_id
        self.next_request_id = 1 if request_id == 0xFFFFFFFF else request_id + 1
        self.active_request_id = request_id
        self.active_since = now
        return previous, request_id

    def complete(self, request_id):
        if request_id != self.active_request_id:
            return False
        self.active_request_id = 0
        self.active_since = 0.0
        return True

    def overdue(self, now):
        return self.active_request_id != 0 and now - self.active_since > self.timeout


class ElderCareNavigationDemo(Node):
    """Turn task facts and operator requests into executor navigation goals."""

    def __init__(self):
        super().__init__('eldercare_navigation_demo')
        self.declare_parameter('target_pose_topic', '/eldercare/task/target_pose')
        self.declare_parameter('target_poses_topic', '/eldercare/competition/target_poses')
        self.declare_parameter('target_metadata_topic', '/eldercare/competition/target_metadata')
        self.declare_parameter('target_index_topic', '/eldercare/navigation_demo/target_index')
        self.declare_parameter('competition_status_topic', '/eldercare/competition/status')
        self.declare_parameter('manual_goal_topic', '/eldercare/navigation_demo/goal_pose')
        self.declare_parameter('direct_goal_topic', '/eldercare/navigation_demo/direct_goal_pose')
        self.declare_parameter(
            'grasp_adjust_goal_topic', '/eldercare/navigation_demo/grasp_adjust_goal_pose'
        )
        self.declare_parameter('status_topic', '/eldercare/navigation_demo/status')
        self.declare_parameter('executor_goal_topic', '/eldercare/navigation_executor/goal')
        self.declare_parameter('executor_cancel_topic', '/eldercare/navigation_executor/cancel')
        self.declare_parameter('executor_status_topic', '/eldercare/navigation_executor/status')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('goal_frame', 'map')
        self.declare_parameter('target_stand_off', 0.46)
        profile_stand_offs = {
            'cup': 0.55,
            'medicinebottle': 0.53,
            'medicinebox': 0.55,
            'milk': 0.53,
        }
        profile_lateral_offsets = {
            'cup': -0.23,
            'medicinebottle': -0.30,
            'medicinebox': 0.0,
            'milk': -0.30,
        }
        for profile, stand_off in profile_stand_offs.items():
            self.declare_parameter(f'profiles.{profile}.target_stand_off', stand_off)
            self.declare_parameter(
                f'profiles.{profile}.target_lateral_offset', profile_lateral_offsets[profile]
            )
        self.declare_parameter('profiles.medicinebottle.target_approach_angle', 1.16)
        self.declare_parameter('odometry_timeout', 0.75)
        self.declare_parameter('target_facts_timeout', 1.0)
        self.declare_parameter('navigation_timeout', 180.0)
        self.declare_parameter('docking_clearance_radius', 0.30)
        self.declare_parameter('home_x', 0.50)
        self.declare_parameter('home_y', 1.93)
        self.declare_parameter('home_yaw', 0.0)

        def parameter(name):
            return self.get_parameter(name).value

        self.goal_frame = str(parameter('goal_frame'))
        self.target_stand_off = float(parameter('target_stand_off'))
        self.profile_stand_offs = {
            profile: float(parameter(f'profiles.{profile}.target_stand_off'))
            for profile in profile_stand_offs
        }
        self.profile_lateral_offsets = {
            profile: float(parameter(f'profiles.{profile}.target_lateral_offset'))
            for profile in profile_lateral_offsets
        }
        self.bottle_target_approach_angle = float(
            parameter('profiles.medicinebottle.target_approach_angle')
        )
        self.odometry_timeout = float(parameter('odometry_timeout'))
        self.target_facts_timeout = float(parameter('target_facts_timeout'))
        self.navigation_timeout = float(parameter('navigation_timeout'))
        self.docking_clearance_radius = float(parameter('docking_clearance_radius'))
        self.home = home_pose(
            self.goal_frame,
            float(parameter('home_x')),
            float(parameter('home_y')),
            float(parameter('home_yaw')),
        )
        if (
            not self.goal_frame
            or self.target_stand_off <= 0.0
            or any(
                value <= 0.0 or not math.isfinite(value)
                for value in self.profile_stand_offs.values()
            )
            or any(not math.isfinite(value) for value in self.profile_lateral_offsets.values())
            or self.odometry_timeout <= 0.0
            or self.target_facts_timeout <= 0.0
            or not math.isfinite(self.bottle_target_approach_angle)
            or self.navigation_timeout <= 0.0
            or not math.isfinite(self.docking_clearance_radius)
            or self.docking_clearance_radius <= 0.0
        ):
            raise ValueError('navigation demo parameters must be positive')

        self.goal_publisher = self.create_publisher(
            NavigationGoal, str(parameter('executor_goal_topic')), 10
        )
        self.cancel_publisher = self.create_publisher(
            NavigationCancel, str(parameter('executor_cancel_topic')), 10
        )
        self.status_publisher = self.create_publisher(
            NavigationStatus, str(parameter('status_topic')), 10
        )
        self.create_subscription(
            PoseStamped, str(parameter('target_pose_topic')), self.receive_target_pose, 10
        )
        self.create_subscription(
            PoseArray, str(parameter('target_poses_topic')), self.receive_target_poses, 10
        )
        self.create_subscription(
            String, str(parameter('target_metadata_topic')), self.receive_target_metadata, 10
        )
        self.create_subscription(
            UInt32, str(parameter('target_index_topic')), self.receive_target_index, 10
        )
        self.create_subscription(
            String, str(parameter('competition_status_topic')), self.receive_competition_status, 10
        )
        self.create_subscription(
            PoseStamped, str(parameter('manual_goal_topic')), self.receive_manual_goal, 10
        )
        self.create_subscription(
            PoseStamped, str(parameter('direct_goal_topic')), self.receive_direct_goal, 10
        )
        self.create_subscription(
            PoseStamped,
            str(parameter('grasp_adjust_goal_topic')),
            self.receive_grasp_adjust_goal,
            10,
        )
        self.create_subscription(
            PoseStamped,
            '/eldercare/navigation_demo/retreat_goal_pose',
            self.receive_retreat_goal,
            10,
        )
        self.create_subscription(
            NavigationStatus,
            str(parameter('executor_status_topic')),
            self.receive_executor_status,
            10,
        )
        self.create_subscription(Odometry, str(parameter('odom_topic')), self.receive_odometry, 10)
        self.latest_map = None
        self.create_subscription(
            OccupancyGrid,
            '/map',
            self.receive_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_service(Trigger, '/eldercare/navigation_demo/cancel', self.cancel)
        self.create_service(Trigger, '/eldercare/navigation_demo/return_home', self.return_home)

        self.latest_odometry = None
        self.latest_odometry_at = 0.0
        self.latest_target_poses = None
        self.latest_target_poses_at = 0.0
        self.latest_target_types = {}
        self.competition_running = False
        self.execution_clock = PauseClock()
        self.session = NavigationSession(self.navigation_timeout)
        # A restarted producer must not reuse the executor's completed IDs.
        self.session.next_request_id = secrets.randbelow(0xFFFFFFFE) + 1
        self.timed_out = set()
        self.create_timer(0.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def receive_odometry(self, message):
        self.latest_odometry = message
        self.latest_odometry_at = time.monotonic()

    def receive_map(self, message):
        if message.header.frame_id == self.goal_frame:
            self.latest_map = message

    def receive_target_poses(self, message):
        self.latest_target_poses = message
        self.latest_target_poses_at = time.monotonic()

    def receive_target_metadata(self, message):
        try:
            self.latest_target_types = parse_target_types(message.data)
        except ValueError as error:
            self.latest_target_types = {}
            self.get_logger().warning(str(error))

    def receive_competition_status(self, message):
        try:
            status = json.loads(message.data)
        except (TypeError, json.JSONDecodeError):
            self.competition_running = False
            return
        self.competition_running = isinstance(status, dict) and status.get('state') == 'running'
        if isinstance(status, dict):
            self.execution_clock.set_paused(status.get('state') == 'paused')

    def receive_target_index(self, message):
        if not self.competition_running:
            return
        now = time.monotonic()
        if (
            self.latest_target_poses is None
            or now - self.latest_target_poses_at > self.target_facts_timeout
        ):
            self.publish_local_failure('Fresh target poses are required.')
            return
        try:
            target = pose_from_array(self.latest_target_poses, message.data)
        except ValueError as error:
            self.publish_local_failure(str(error))
            return
        profile = self.latest_target_types.get(int(message.data))
        stand_off = self.profile_stand_offs.get(profile, self.target_stand_off)
        lateral_offset = self.profile_lateral_offsets.get(profile, 0.0)
        # Prefer the approach sectors of the measured successful free-base
        # workstation grasps. The occupancy map still rejects blocked poses.
        # The west side of the medicine-box table is disconnected from the
        # home corridor on this static map. Dock on the east side facing the
        # target, then let visual alignment move to the measured right-arm
        # grasp stance south of the box.
        preferred_angles = {
            'medicinebottle': self.bottle_target_approach_angle,
            'medicinebox': 6.4,
            'milk': 2.18,
        }
        self.receive_target_pose(
            target,
            stand_off,
            lateral_offset,
            preferred_angles.get(profile),
            (
                math.pi
                if profile == 'medicinebox'
                else -1.31
                if profile == 'medicinebottle'
                else None
            ),
        )

    def receive_target_pose(
        self,
        message,
        stand_off=None,
        lateral_offset=0.0,
        preferred_approach_angle=None,
        docking_yaw=None,
    ):
        now = time.monotonic()
        if self.latest_odometry is None or now - self.latest_odometry_at > self.odometry_timeout:
            self.publish_local_failure('Fresh odometry is required for docking.')
            return
        if message.header.frame_id != self.goal_frame:
            self.publish_local_failure(f"Target frame must be '{self.goal_frame}'.")
            return
        try:
            if self.latest_map is None:
                raise ValueError('Static map is required to check docking clearance.')
            if stand_off is None:
                stand_off = self.target_stand_off
            goal = select_map_docking_pose(
                message,
                self.latest_odometry.pose.pose,
                stand_off,
                self.latest_map,
                self.docking_clearance_radius,
                lateral_offset,
                preferred_approach_angle,
                docking_yaw,
            )
        except ValueError as error:
            self.publish_local_failure(str(error))
            return
        self.send_goal(goal, NavigationGoal.TARGET)

    def receive_manual_goal(self, message):
        if message.header.frame_id != self.goal_frame:
            self.publish_local_failure(f"Goal frame must be '{self.goal_frame}'.")
            return
        self.send_goal(message, NavigationGoal.TARGET)

    def receive_direct_goal(self, message):
        if message.header.frame_id != self.goal_frame:
            self.publish_local_failure(f"Goal frame must be '{self.goal_frame}'.")
            return
        self.send_goal(message, NavigationGoal.DIRECT)

    def receive_grasp_adjust_goal(self, message):
        if message.header.frame_id != self.goal_frame:
            self.publish_local_failure(f"Goal frame must be '{self.goal_frame}'.")
            return
        self.send_goal(message, NavigationGoal.GRASP_ADJUST)

    def receive_retreat_goal(self, message):
        if message.header.frame_id != self.goal_frame:
            self.publish_local_failure(f"Goal frame must be '{self.goal_frame}'.")
            return
        self.send_goal(message, NavigationGoal.RETREAT)

    def send_goal(self, pose, mode):
        previous_id, request_id = self.session.begin(self.execution_clock.now())
        if previous_id:
            self.publish_cancel(previous_id)
            status = NavigationStatus()
            status.request_id = previous_id
            status.state = NavigationStatus.CANCELED
            status.detail = f'Navigation was superseded by request {request_id}.'
            self.status_publisher.publish(status)
        message = NavigationGoal()
        message.request_id = request_id
        message.mode = mode
        message.pose = copy.deepcopy(pose)
        self.goal_publisher.publish(message)
        status = NavigationStatus()
        status.request_id = request_id
        status.state = NavigationStatus.ACCEPTED
        status.detail = 'Navigation request forwarded to the executor.'
        self.status_publisher.publish(status)

    def cancel(self, _request, response):
        if not self.session.active_request_id:
            response.success = False
            response.message = 'No navigation request is active.'
            return response
        request_id = self.session.active_request_id
        self.publish_cancel(request_id)
        response.success = True
        response.message = f'Cancel requested for navigation {request_id}.'
        return response

    def return_home(self, _request, response):
        self.send_goal(self.home, NavigationGoal.TARGET)
        response.success = True
        response.message = f'Return-home navigation {self.session.active_request_id} requested.'
        return response

    def publish_cancel(self, request_id):
        message = NavigationCancel()
        message.request_id = request_id
        self.cancel_publisher.publish(message)

    def receive_executor_status(self, message):
        if message.request_id in self.timed_out:
            if message.state in (
                NavigationStatus.SUCCEEDED,
                NavigationStatus.CANCELED,
                NavigationStatus.FAILED,
            ):
                self.timed_out.discard(message.request_id)
            return
        if message.request_id != self.session.active_request_id:
            return
        self.status_publisher.publish(message)
        if message.state in (
            NavigationStatus.SUCCEEDED,
            NavigationStatus.CANCELED,
            NavigationStatus.FAILED,
        ):
            self.session.complete(message.request_id)

    def tick(self):
        if self.execution_clock.paused:
            return
        now = self.execution_clock.now()
        if not self.session.overdue(now):
            return
        request_id = self.session.active_request_id
        self.publish_cancel(request_id)
        self.timed_out.add(request_id)
        self.session.complete(request_id)
        status = NavigationStatus()
        status.request_id = request_id
        status.state = NavigationStatus.FAILED
        status.detail = 'Navigation demo timed out and canceled the executor.'
        self.status_publisher.publish(status)

    def publish_local_failure(self, detail):
        status = NavigationStatus()
        status.request_id = 0
        status.state = NavigationStatus.FAILED
        status.detail = detail
        self.status_publisher.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = ElderCareNavigationDemo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
