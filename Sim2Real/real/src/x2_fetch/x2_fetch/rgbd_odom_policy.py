"""Operating limits for a user-cleared approach area, NOT a measured calibration."""
import math

from .workflow import Pose


class RGBDOdomPolicy:
    # These are explicit operating thresholds, not measured stopping guarantees.
    grid = None
    odom_topic = '/aima/mc/leg_odometry'
    odom_frame = 'leg_odom'
    odom_noise = .005
    vision_noise = .015
    position_tolerance = .02
    odom_speed_limit = None  # Count measured travel without an inferred-speed rejection.
    tilt_tolerance = None  # Project body pose to XY/yaw without a lean-angle gate.
    feedback_max_age = .5
    vision_max_age = .8
    command_lease = .12
    input_timeout_ms = 300
    stop_hold = .35  # Zero-command delivery window, not a stationary confirmation.
    priority = 40
    distance_reserve = .03

    def __init__(self, cfg):
        self.speed = cfg['approach_mc_speed']
        if not math.isfinite(self.speed) or not 0 < self.speed <= .3:
            raise ValueError('approach_mc_speed 必须在 (0,0.3] m/s')
        self.lateral_speed = cfg.get('approach_mc_lateral_speed', .35)
        if not math.isfinite(self.lateral_speed) or not 0 < self.lateral_speed <= .8:
            raise ValueError('approach_mc_lateral_speed 必须在 (0,0.8] m/s')

    def direction(self, dx, dy, speed_cap, *, lateral=False):
        if not all(math.isfinite(v) for v in (dx, dy, speed_cap)) or dx < 0 or math.hypot(dx, dy) <= 0:
            raise RuntimeError('APPROACH_DIRECTION: 只支持有限的前进或侧移目标')
        lateral = lateral or dx == 0.
        speed = min(self.lateral_speed if lateral else self.speed, speed_cap)
        if speed <= 0:
            raise ValueError('微调速度上限必须为正数')
        return dict(speed=speed, min_distance=0., constant_speed=lateral)

    def stopping_margin(self, direction):
        # Compatibility with search geometry: a budget reserve, not a brake model.
        return self.distance_reserve


def clearance_target(xyz, cfg):
    """Fixed forward clearance from the configured body-front plane; no IK.

    Keep the current lateral position when inside the right-hand region, and
    otherwise make only the lateral correction needed to enter that region.
    """
    x, y, z = xyz
    if not all(math.isfinite(v) for v in xyz) or not (.10 <= x <= 1.5 and abs(y) <= .8 and -.10 <= z <= .60):
        raise RuntimeError('TARGET_INVALID: 物品不在局部接近范围内')
    goal_x = cfg['approach_body_front'] + cfg['approach_target_clearance']
    if x < cfg['grasp_target_x_min']:
        raise RuntimeError('TARGET_TOO_CLOSE: 物品已经过近，不能继续前进')
    margin = cfg['approach_grasp_margin']
    yl, yh = cfg['grasp_target_y_min']+margin, cfg['grasp_target_y_max']-margin
    if yl >= yh:
        raise ValueError('抓取横向范围不足以容纳边缘余量')
    goal_y = min(yh, max(yl, y))
    # Do not back away if already inside the requested clearance.
    return (min(x, goal_x), goal_y, z)


def correction_target(xyz, cfg):
    """Reuse the grasp envelope; keep forward distance when already reachable."""
    x, y, z = clearance_target(xyz, cfg)
    if cfg['grasp_target_x_min'] <= xyz[0] <= cfg['grasp_target_x_max']:
        x = xyz[0]
    if cfg['grasp_target_y_min'] <= xyz[1] <= cfg['grasp_target_y_max']:
        y = xyz[1]
    return x, y, z


def clearance_segment(xyz, target, profile, cfg, remaining):
    dx, dy = xyz[0]-target[0], xyz[1]-target[1]
    length = math.hypot(dx, dy)
    if length <= profile.position_tolerance:
        return None
    reserve = profile.distance_reserve+2*profile.odom_noise
    if not math.isfinite(remaining):
        raise RuntimeError('DISTANCE_BUDGET: 剩余路程预算无效')
    cap = min(cfg['approach_step_limit'], remaining)-reserve
    if cap <= profile.position_tolerance:
        raise RuntimeError('DISTANCE_BUDGET: 没有剩余单段路程预算')
    # Plan only the next segment within the remaining travel allowance. A fresh
    # RGB-D observation can change the destination after stopping; requiring
    # the whole predicted route to fit would reject useful bounded movement.
    # Balance segments so a capped first step doesn't leave a tiny final step.
    # Include the existing early-stop tolerance: otherwise each stop can add
    # another segment and exhaust the four-step limit near the distance cap.
    tolerance = profile.position_tolerance
    count = max(1, math.ceil((length-tolerance)/(cap-tolerance)))
    amount = (length+(count-1)*tolerance)/count
    profile.direction(dx, dy, cfg['approach_max_speed'])  # Validate direction/speed only.
    return dx*amount/length, dy*amount/length


def interpolate_pose(samples, stamp, max_gap=.15, nearest_tolerance=.06):
    """Match RGB-D capture time to odometry; never substitute current pose for old images."""
    if not samples:
        raise RuntimeError('VISION_ODOM_SYNC: 尚无图像时刻的里程计')
    for (ta, a), (tb, b) in zip(samples, samples[1:]):
        if ta <= stamp <= tb:
            if tb-ta > max_gap:
                raise RuntimeError('VISION_ODOM_SYNC: 图像时刻里程计存在断档')
            k = (stamp-ta)/(tb-ta)
            yaw_delta = math.atan2(math.sin(b.yaw-a.yaw), math.cos(b.yaw-a.yaw))
            return Pose(a.x+k*(b.x-a.x), a.y+k*(b.y-a.y), a.yaw+k*yaw_delta)
    t, pose = min(samples, key=lambda entry: abs(entry[0]-stamp))
    if abs(t-stamp) > nearest_tolerance:
        raise RuntimeError('VISION_ODOM_SYNC: 缺少与图像时间匹配的里程计')
    return pose


def target_in_odom(xyz, pose):
    if not all(math.isfinite(v) for v in (*xyz, pose.x, pose.y, pose.yaw)):
        raise RuntimeError('TARGET_INVALID: 水瓶位置无效')
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return (pose.x+c*xyz[0]-s*xyz[1], pose.y+s*xyz[0]+c*xyz[1], xyz[2])


def target_in_body(xyz, pose):
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    dx, dy = xyz[0]-pose.x, xyz[1]-pose.y
    return (c*dx+s*dy, -s*dx+c*dy, xyz[2])
