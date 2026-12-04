"""Pre-selection search geometry and recognition contract, without commands."""
import math


def forward_search_translation(profile, cfg, remaining):
    """A bounded body-forward search step, independent of global map/navigation."""
    if not math.isfinite(remaining) or remaining <= 0:
        raise RuntimeError('SEARCH_NO_ROOM: 搜索实际路程预算已用尽')
    direction = profile.direction(1., 0., cfg['approach_max_speed'])
    length = min(cfg['approach_step_limit'], remaining)-profile.distance_reserve-2*profile.odom_noise
    if length < max(direction['min_distance'], profile.position_tolerance):
        raise RuntimeError('SEARCH_NO_ROOM: 剩余路程不足以完成一段搜索')
    return length, 0.


def search_translation(current, destination, profile, cfg, remaining):
    values=(current.x,current.y,current.yaw,destination.x,destination.y)
    if not all(math.isfinite(v) for v in values):
        raise RuntimeError('SEARCH_POSE_INVALID: 搜索站位无效')
    mx,my=destination.x-current.x,destination.y-current.y
    distance=math.hypot(mx,my)
    if distance>cfg['approach_entry_distance']:
        raise RuntimeError('SEARCH_TOO_FAR: 当前不在桌前局部搜索范围')
    c,s=math.cos(current.yaw),math.sin(current.yaw)
    dx,dy=c*mx+s*my,-s*mx+c*my
    if dx<0:
        raise RuntimeError('SEARCH_DIRECTION: 桌前站位在身后，需要重新确定朝向')
    direction=profile.direction(dx,dy,cfg['approach_max_speed'])
    length=min(distance,cfg['approach_step_limit'],remaining)-2*profile.odom_noise
    length -= getattr(profile, 'distance_reserve', 0.)
    if length<max(direction['min_distance'],profile.stopping_margin(direction)+profile.position_tolerance):
        raise RuntimeError('SEARCH_NO_ROOM: 剩余站位空间不足以完成可控接近')
    return dx*length/distance,dy*length/distance


def validate_scan(result, session, request_id, after_ns):
    if not isinstance(result,dict) or result.get('session')!=session or result.get('id')!=request_id:
        raise RuntimeError('SEARCH_SESSION: 识别结果不属于本次搜索')
    if result.get('ok') is not True:
        raise RuntimeError('SEARCH_RECOGNITION_FAILED: '+str(result.get('error','识别失败')))
    stamp,count=result.get('stamp_ns'),result.get('bottle_count')
    if type(stamp) is not int or stamp<=after_ns or type(count) is not int or count<0:
        raise RuntimeError('SEARCH_RESULT_INVALID: 识别结果缺少新的图像时间戳或目标数量')
    return count>0
