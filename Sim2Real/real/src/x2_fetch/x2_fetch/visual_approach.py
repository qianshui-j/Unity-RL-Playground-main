"""Bottle-relative candidate geometry; no hardware commands in this module."""
import math

from .workflow import Pose


def may_approach(result, *, enabled, outbound, distance, limit):
    return (enabled and outbound and result.status == 'failure'
            and getattr(result, 'vendor_status', None) in (13, 31)
            and distance is not None and math.isfinite(distance)
            and 0 <= distance <= limit)


def approach_goal(pose, xyz, cfg):
    """Nearest interior grasp region, clipped to a single translation segment."""
    if not all(math.isfinite(v) for v in (pose.x,pose.y,pose.yaw)):
        raise RuntimeError('微调定位无效')
    dx, dy, _ = approach_candidates(xyz, cfg)[0]
    length = math.hypot(dx, dy)
    if length < .02:
        raise RuntimeError('微调量过小但抓取条件仍未满足')
    scale = min(1., cfg['approach_step_limit'] / length)
    dx, dy = dx * scale, dy * scale
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return Pose(pose.x + c*dx - s*dy, pose.y + s*dx + c*dy, pose.yaw)


def approach_candidates(xyz, cfg):
    """Return (body dx, dy, predicted bottle xyz), shortest candidates first."""
    x, y, z = xyz
    if not all(math.isfinite(v) for v in xyz):
        raise RuntimeError('微调目标或定位无效')
    if not .10 <= x <= 1.5 or abs(y) > .8 or not -.10 <= z <= .60:
        raise RuntimeError('水瓶不在局部接近范围内')
    margin = cfg.get('approach_grasp_margin', .05)
    if not math.isfinite(margin) or margin <= 0:
        raise ValueError('抓取边缘余量必须为有限正数')
    xl, xh = cfg['grasp_target_x_min']+margin, cfg['grasp_target_x_max']-margin
    yl, yh = cfg['grasp_target_y_min']+margin, cfg['grasp_target_y_max']-margin
    if xl >= xh or yl >= yh:
        raise ValueError('抓取范围不足以容纳边缘余量')
    if x < xl:
        raise RuntimeError('微调需要后退，请重新选择站位')
    xs = {min(x,xh), *(xl+(xh-xl)*i/4 for i in range(5))}
    ys = {min(yh,max(yl,y)), *(yl+(yh-yl)*i/4 for i in range(5))}
    candidates = [(x-a,y-b,(a,b,z)) for a in xs for b in ys if a <= x]
    return sorted(candidates, key=lambda c: math.hypot(c[0],c[1]))


def short_stop_target(predicted, dx, dy, stopping_window, cfg):
    """Worst early stop must also leave the bottle inside the grasp envelope."""
    length = math.hypot(dx,dy)
    if length <= stopping_window:
        raise RuntimeError('STEP_TOO_SMALL: 停车范围大于所需调整距离')
    xyz = (predicted[0]+dx/length*stopping_window,
           predicted[1]+dy/length*stopping_window,predicted[2])
    if not (cfg['grasp_target_x_min']<=xyz[0]<=cfg['grasp_target_x_max']
            and cfg['grasp_target_y_min']<=xyz[1]<=cfg['grasp_target_y_max']):
        raise RuntimeError('STOPPING_RANGE: 最坏提前停车位置仍在抓取范围外')
    return xyz


def region_error(xyz, cfg):
    """Distance to the interior region, avoiding an arbitrary center target."""
    candidates = approach_candidates(xyz, cfg)
    return math.hypot(*candidates[0][:2])


class MeasuredTravel:
    """Stamp-aware path accounting; max_speed=None disables inferred-speed rejection."""
    def __init__(self, noise, max_speed):
        self.noise, self.max_speed = noise, max_speed
        self.anchor = self.previous = None
        self.stamp = None
        self.travelled = 0.

    def update(self, pose, stamp):
        if self.stamp is not None and stamp <= self.stamp:
            return
        if not all(math.isfinite(v) for v in (pose.x,pose.y,pose.yaw,stamp)):
            raise RuntimeError('ODOMETRY_INVALID: 微调里程计无效')
        if self.previous is not None and self.max_speed is not None:
            delta = math.hypot(pose.x-self.previous.x,pose.y-self.previous.y)
            if delta > self.max_speed*(stamp-self.stamp)+2*self.noise:
                raise RuntimeError('ODOMETRY_JUMP: 微调里程计跳变')
        if self.anchor is None:
            self.anchor = pose
        delta = math.hypot(pose.x-self.anchor.x,pose.y-self.anchor.y)
        if delta > self.noise:
            self.travelled += delta
            self.anchor = pose
        self.previous, self.stamp = pose, stamp


class ApproachBudget:
    """Count actual travelled distance, including backtracking, not net motion."""
    def __init__(self, pose, limit):
        self.previous, self.limit, self.travelled = pose, limit, 0.

    def update(self, pose):
        delta = math.hypot(pose.x-self.previous.x, pose.y-self.previous.y)
        if not math.isfinite(delta):
            raise RuntimeError('微调位移无效')
        self.travelled += delta
        self.previous = pose
        if self.travelled > self.limit:
            raise RuntimeError('微调已达到累计位移上限')

