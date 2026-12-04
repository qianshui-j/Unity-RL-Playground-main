"""Transport-independent rules for grasping followed by official PNC navigation."""

from dataclasses import dataclass
import math


NAVIGATION_RECOVERY_STATUSES = {
    17: "LOCAL_OPTIMAL_FAILED", 20: "RECOVERY_GLOBAL", 21: "RECOVERY_LOCAL",
}


@dataclass(frozen=True)
class Destination:
    map_id: int
    point_id: int
    x: float
    y: float
    yaw: float
    saved_task_id: int = 0
    site_name: str = ""


def task_query_result(reply: dict, request_id: int):
    """Match the installed task engine's JSON read-only query response."""
    if reply.get("id") != request_id:
        return None
    code = reply.get("code")
    if code in (2, "CODE_IN_PROC"):
        return None
    if code not in (0, "CODE_SUCCESS"):
        raise RuntimeError(f"Official task query failed: {reply.get('error_message', code)}")
    result = reply.get("get_fix_line_intro_task_list_with_map_id_rsp", {}).get("list")
    if not isinstance(result, list):
        raise ValueError("Official task response is missing its task list")
    return result


def select_saved_task(profiles: list, map_id: int, task_name: str) -> dict:
    matches = [p for p in profiles if int(p.get("map_id", 0)) == map_id
               and p.get("params_name") == task_name]
    if len(matches) != 1:
        available = [(p.get("params_name"), p.get("params_id")) for p in profiles]
        raise ValueError(f"Expected one saved task {task_name!r} on map {map_id}; found {available}")
    if int(matches[0].get("params_id", 0)) <= 0:
        raise ValueError("Saved task ID is invalid")
    return matches[0]


def task_site_destination(profile: dict, map_id: int, site_name: str) -> Destination:
    if map_id <= 0 or int(profile.get("map_id", 0)) != map_id:
        raise ValueError("Saved task belongs to a different map")
    if int(profile.get("params_id", 0)) <= 0:
        raise ValueError("Saved task ID is invalid")
    # A visible site name such as '1' is NOT its zero-based comment_id.
    sites = profile.get("comment_sites_info", [])
    matches = [s for s in sites if s.get("site_name") == site_name]
    if len(matches) != 1:
        raise ValueError(f"Expected one site named {site_name!r}; available: {[s.get('site_name') for s in sites]}")
    site = matches[0]
    pose = site["pose"]
    position, orientation = pose["position"], pose["orientation"]
    xyz = [float(position.get(k, 0.0)) for k in ("x", "y", "z")]
    quat = [float(orientation.get(k, 0.0)) for k in ("x", "y", "z", "w")]
    if not all(math.isfinite(v) for v in xyz + quat):
        raise ValueError("Saved task pose is not finite")
    norm = math.sqrt(sum(v*v for v in quat))
    if not 0.99 <= norm <= 1.01:
        raise ValueError("Saved task quaternion is not normalized")
    x, y, z, w = [v / norm for v in quat]
    yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
    point_id = int(site.get("comment_id", 0))
    if point_id < 0:
        raise ValueError("Saved site ID is invalid")
    return Destination(map_id, point_id, xyz[0], xyz[1], yaw,
                       int(profile["params_id"]), site_name)


def stored_destination(reply, point_id: int) -> Destination:
    if reply.code != 0 or reply.map_id <= 0:
        raise RuntimeError(f"GetStoredMapByName failed: code={reply.code}")
    matches = [p for p in reply.navi_points if p.point_id == point_id]
    if len(matches) != 1:
        available = [p.point_id for p in reply.navi_points]
        raise ValueError(f"Expected one navigation point {point_id}; available IDs: {available}")
    pose = matches[0].navi_point
    if not all(math.isfinite(v) for v in (pose.x, pose.y, pose.theta)):
        raise ValueError("Saved navigation point contains a non-finite pose")
    return Destination(reply.map_id, point_id, pose.x, pose.y, pose.theta)


def check_localization(state, map_id: int, *, idle: bool) -> None:
    if state.slam_state != 3 or state.loc_map_id != map_id:
        raise RuntimeError("Robot is not localized in the destination map")
    if idle and state.main_state != 0:
        raise RuntimeError("Official task engine is busy; finish its current task first")
    if not idle and state.main_state not in (0, 5):
        raise RuntimeError("Another official task took control during navigation")


def navigation_status(reply, task_id: int, map_id: int, task_type: int = 2):
    """Ignore latched/foreign responses; only FINISHED means success."""
    if (reply.task_type, reply.task_id, reply.map_id) != (task_type, task_id, map_id):
        return None
    if reply.task_status in (0, 1) or reply.task_status in NAVIGATION_RECOVERY_STATUSES:
        return False
    if reply.task_status == 4:
        return True
    raise RuntimeError(f"Official navigation failed/interrupted: status={reply.task_status}")


def run_sequence(io, *, execute: bool, start_stage: str = "grasp") -> None:
    """No navigation may follow a preview, failed grasp, or failed handoff."""
    if start_stage not in ("grasp", "navigation"):
        raise ValueError("start_stage must be grasp or navigation")
    destination = io.prepare()
    if start_stage == "grasp":
        if execute:
            io.switch_mode("STAND_DEFAULT")
            io.switch_mode("UPPERBODY_REMOTE_SPLIT")
            initial_joints = io.read_joints()
        io.grasp()
    elif execute:
        initial_joints = io.read_joints()
    if not execute:
        message = ("Grasp preview complete" if start_stage == "grasp"
                   else "Navigation preflight complete; existing grasp was not repeated")
        io.log(message + "; execute=false, no navigation was sent")
        return
    io.wait_for_return(initial_joints)
    io.switch_mode("STAND_DEFAULT")
    io.check_ready(destination)
    with io.walking_session():
        io.retreat(destination)
        io.check_ready(destination)
        io.navigate(destination)
