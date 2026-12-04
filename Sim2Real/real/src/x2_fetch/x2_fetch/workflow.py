"""ROS-independent task state machine and waypoint/keyword contract."""
from dataclasses import dataclass, field
import math
from pathlib import Path
import re
import yaml
from .navigation_parameters import validate_navigation


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float


def target_is_grasp_ready(message, cfg, age):
    """Check a fresh base-frame target against the calibrated right-hand envelope."""
    if message is None or not 0 <= age <= 1.0 or (message.header.frame_id or "") != cfg["base_frame"]:
        return False
    x, y, z = (float(message.vector.x), float(message.vector.y), float(message.vector.z))
    return (all(math.isfinite(value) for value in (x, y, z))
            and cfg["grasp_target_x_min"] <= x <= cfg["grasp_target_x_max"]
            and cfg["grasp_target_y_min"] <= y <= cfg["grasp_target_y_max"]
            and -0.10 <= z <= 0.60)


def matches_fetch(text, destination_keywords=("厨房",), verbs=("拿", "取", "带"), objects=("水",)):
    text = re.sub(r"[\s，。！？、,.!?]", "", str(text)).lower()
    # Negative instructions must never become positive commands by substring matching.
    return (not any(word in text for word in ("不要", "别", "不用", "不需要", "取消", "停止", "不去", "不拿", "不取", "不带"))
            and all(any(word in text for word in group)
                    for group in (destination_keywords, verbs, objects)))


@dataclass(frozen=True)
class Destination:
    key: str
    name: str
    pose: Pose
    navigation: dict = field(default_factory=dict)


def select_location_name(text, names, aliases=None):
    normalized = re.sub(r"[\s，。！？、,.!?]", "", str(text)).lower()
    mentions = []
    for index, name in enumerate(names):
        if not isinstance(name, str) or not name.strip():
            continue
        label = re.sub(r"[\s，。！？、,.!?]", "", name).lower()
        if not label:
            continue
        for match in re.finditer(re.escape(label), normalized):
            mentions.append((index, match.start(), match.end()))
        for alias in aliases[index] if aliases is not None else []:
            alternate = re.sub(r"[\s，。！？、,.!?]", "", alias).lower()
            if not alternate:
                continue
            # Explicit spoken aliases must begin a location phrase, so e.g.
            # 桌上 cannot silently match an unknown 餐桌上 or 办公桌上.
            for match in re.finditer(r"(?:^|(?<=[去到在]))" + re.escape(alternate), normalized):
                mentions.append((index, match.start(), match.end()))
    mentions = [m for m in mentions if not any(
        other[1] <= m[1] and other[2] >= m[2] and other[2]-other[1] > m[2]-m[1]
        for other in mentions)]
    selected = {m[0] for m in mentions}
    if len(selected) != 1:
        raise ValueError("未找到唯一地点，请配置地点名称，并且一次只说一个地点")
    return selected.pop()


def interaction_reply(text, names):
    if not matches_fetch(text, ("去", "到")):
        return None
    name = names[select_location_name(text, names)]
    return f"好嘞，我这就去{name}帮你拿"


def resolve_fetch_destination(text, path, frame="map", verbs=("拿", "取", "带"), objects=("水",)):
    """Resolve one saved editor waypoint; never let a language model invent poses."""
    if not matches_fetch(text, ("去", "到"), verbs, objects):
        return None
    document = yaml.safe_load(Path(path).expanduser().read_text(encoding="utf-8"))
    if not isinstance(document, dict) or document.get("frame_id", "map") != frame:
        raise ValueError("点位文件的 frame_id 必须与当前导航地图一致")
    waypoints = document.get("waypoints", [])
    if not isinstance(waypoints, list):
        raise ValueError("地图点位 waypoints 必须为列表")
    names = [point.get("name") or point.get("id") if isinstance(point, dict) else None
             for point in waypoints]
    aliases = [point.get("aliases", []) if isinstance(point, dict) else [] for point in waypoints]
    if any(not isinstance(group, list) or any(not isinstance(a,str) or not a.strip() for a in group)
           for group in aliases):
        raise ValueError("地点 aliases 必须是非空字符串列表")
    index = select_location_name(text, names, aliases)
    point, name = waypoints[index], names[index]
    values = [point.get(k) for k in ("x", "y", "yaw")]
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in values):
        raise ValueError(f"地点{name}的 x/y/yaw 必须为有限数值")
    return Destination(str(point.get("id") or name), name, Pose(*(float(v) for v in values)),
                       validate_navigation(point.get('navigation', {})))


def run_navigation(io, destination):
    io.stage("outbound")
    io.navigate(destination)
    io.stage("arrived")
    io.wait_stopped()
    io.stage("completed")


def read_destination(path, key, frame="map"):
    document = yaml.safe_load(Path(path).expanduser().read_text(encoding="utf-8"))
    if not isinstance(document, dict) or document.get("frame_id", "map") != frame:
        raise ValueError("点位文件的 frame_id 必须与当前导航地图一致")
    matches = [w for w in document.get("waypoints", [])
               if isinstance(w, dict) and (str(w.get("id")) == key or w.get("name") == key)]
    if len(matches) != 1:
        raise ValueError(f"请用地图编辑器保存唯一的厨房点位：{key!r}（含 x/y/yaw）")
    values = [matches[0].get(k) for k in ("x", "y", "yaw")]
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in values):
        raise ValueError("厨房点位 x/y/yaw 必须为有限数值")
    return Pose(*(float(value) for value in values))


def run_task(io, destination):
    """Fetch, back away at the direct retreat speed, then return to A."""
    home = io.capture_home()
    io.stage("outbound")
    io.navigate(destination)
    if getattr(io, 'cfg', {}).get('confirm_stopped', True):
        io.stage("settling")
        io.wait_stopped()
    io.mode("STAND_DEFAULT")
    if getattr(io,'cfg',{}).get('search_before_selection',False):
        io.search_for_object(destination)
    io.stage("waiting_for_selection")
    io.wait_web_grasp()  # Returns only after successful right-hand holding return.
    io.stage("holding_return")
    io.mode("STAND_DEFAULT")
    io.retreat_after_grasp()
    io.say("已经拿到啦，我来递给你。")
    io.stage("returning")
    io.navigate(home)
    io.stage("arrived")
    io.mode("STAND_DEFAULT")
    io.stage("handover")
    io.handover()
    io.stage("completed")
