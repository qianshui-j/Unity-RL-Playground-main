"""Validated, explicitly measured motion/observation contract. No guessed profile."""
import math
from pathlib import Path
import yaml


def positive(data, key, maximum=None):
    v = data.get(key)
    if isinstance(v, bool) or not isinstance(v, (float,int)) or not math.isfinite(v) or v <= 0:
        raise ValueError(f'标定字段 {key} 必须为有限正数')
    if maximum is not None and v > maximum:
        raise ValueError(f'标定字段 {key} 超过允许上限 {maximum}')
    return float(v)


class ApproachProfile:
    def __init__(self, path):
        if not path:
            raise RuntimeError('CALIBRATION_REQUIRED: 缺少微调起停/侧移及障碍覆盖标定文件')
        self.data = yaml.safe_load(Path(path).expanduser().read_text())
        d = self.data
        if not isinstance(d,dict) or d.get('version') != 1 or d.get('verified') is not True:
            raise RuntimeError('CALIBRATION_REQUIRED: 微调标定尚未验收')
        if not isinstance(d.get('evidence'),str) or not d['evidence'].strip():
            raise ValueError('标定文件必须记录实测证据')
        for key, maximum in [('odom_noise',.03),('vision_noise',.03),('position_tolerance',.06),
                ('max_measured_speed',1.),('yaw_tolerance',.15),('cross_track_tolerance',.08),
                ('feedback_max_age',.5),('vision_max_age',.8),('grid_max_age',.5),('command_lease',.12),
                ('input_timeout_ms',500),('startup_timeout',5.),('stop_hold',2.)]:
            setattr(self,key,positive(d,key,maximum))
        if self.position_tolerance < 2*self.odom_noise:
            raise ValueError('停车容差必须覆盖里程计噪声')
        if self.stop_hold < self.input_timeout_ms/1000:
            raise ValueError('零速保持时间必须覆盖输入源超时')
        self.priority = int(positive(d,'priority',100))
        self.odom_speed_limit = self.max_measured_speed
        if d['priority']!=self.priority or d['input_timeout_ms']!=int(self.input_timeout_ms):
            raise ValueError('输入源优先级和毫秒超时必须为整数')
        self.footprint = tuple(positive(d['footprint'],k,1.) for k in ('front','rear','half_width'))
        self.grid = d['grid']
        if (self.grid.get('type') not in ('occupancy','grid_map')
                or self.grid.get('frame') != 'map' or not self.grid.get('topic')
                or self.grid.get('coverage_verified') is not True):
            raise ValueError('必须提供已验证覆盖脚步/身体高度的实时 map 栅格')
        self.free_min, self.free_max = [float(self.grid[k]) for k in ('free_min','free_max')]
        if not all(math.isfinite(x) for x in (self.free_min,self.free_max)) or self.free_min > self.free_max:
            raise ValueError('障碍图 free 范围无效')
        if self.grid['type'] == 'occupancy' and not 0 <= self.free_min <= self.free_max < 100:
            raise ValueError('占据栅格不能把未知或全占据标为自由')
        if self.grid['type'] == 'grid_map' and not self.grid.get('layer'):
            raise ValueError('必须指定经过验证的障碍图层')
        self.odom_topic = d.get('odom_topic','/aima/mc/leg_odometry')
        self.odom_frame = d.get('odom_frame','leg_odom')
        self.directions = d.get('directions',[])
        if not self.directions:
            raise ValueError('没有已标定的移动方向')
        for direction in self.directions:
            lo, hi = float(direction['angle_min']), float(direction['angle_max'])
            if not math.isfinite(lo+hi) or not -math.pi/2 <= lo <= hi <= math.pi/2:
                raise ValueError('仅支持已标定的前进/侧移方向角区间')
            for k,m in [('speed',.8),('min_distance',.25),('stop_distance',.25),('stop_duration',2.)]:
                positive(direction,k,m)
            if direction['speed'] > self.max_measured_speed:
                raise ValueError('实测最大速度不能低于指令速度')
            if direction['stop_duration'] > self.stop_hold:
                raise ValueError('零速保持时间必须覆盖最坏停车延迟')

    def direction(self, dx, dy, speed_cap):
        angle = math.atan2(dy,dx)
        for d in self.directions:
            if d['angle_min'] <= angle <= d['angle_max'] and d['speed'] <= speed_cap:
                return d
        raise RuntimeError('DIRECTION_UNCALIBRATED: 此方向/速度尚无有效微调标定')

    def stopping_margin(self, direction):
        # Includes both command renewal loss and MC timeout/transport response.
        return (direction['stop_distance'] + self.max_measured_speed *
                (self.command_lease+self.input_timeout_ms/1000+self.feedback_max_age)
                + 2*self.odom_noise)
