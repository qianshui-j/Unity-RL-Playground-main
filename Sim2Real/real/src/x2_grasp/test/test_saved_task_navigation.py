import math

import pytest

from x2_grasp.grasp_navigation import task_query_result, select_saved_task, task_site_destination


MAP_ID = 1790758963334
TASK_ID = 1877746888050999296


def profile():
    return {
        "map_id": str(MAP_ID), "map_name": "301", "params_id": str(TASK_ID), "params_name": "test",
        "comment_sites_info": [
            {"site_name": "1", "comment_id": "0", "pose": {
                "position": {"x": 1.1612440692289396, "y": 0.8910366783964448, "z": 0.061497193657364724},
                "orientation": {"x": 0.020053420523506702, "y": 0.03971748805189917,
                                "z": -0.6196371140918578, "w": 0.7836263320665459}}},
            {"site_name": "2", "comment_id": "1", "pose": {
                "position": {"x": 2.63, "y": 1.55}, "orientation": {"w": 1.0}}},
        ],
    }


def test_visible_point_one_resolves_to_internal_zero_and_retains_large_task_id():
    dest = task_site_destination(profile(), MAP_ID, "1")
    assert dest.point_id == 0
    assert dest.saved_task_id == TASK_ID
    assert dest.site_name == "1"
    assert dest.x == pytest.approx(1.1612440692289396)
    assert dest.y == pytest.approx(0.8910366783964448)
    # Project the stored 3D quaternion to yaw; pixel_pose.angle differs slightly.
    assert dest.yaw == pytest.approx(-1.3389055268169519)


def test_numeric_site_name_is_not_interpreted_as_internal_id():
    dest = task_site_destination(profile(), MAP_ID, "2")
    assert dest.point_id == 1
    with pytest.raises(ValueError):
        task_site_destination(profile(), MAP_ID, "0")


@pytest.mark.parametrize("bad", ["old_map", "duplicate_site", "missing_site", "nan", "quaternion", "task_zero"])
def test_invalid_task_site_blocks_navigation(bad):
    data = profile()
    if bad == "old_map": data["map_id"] = "1789719267203"
    if bad == "duplicate_site": data["comment_sites_info"] *= 2
    if bad == "missing_site": data["comment_sites_info"] = []
    if bad == "nan": data["comment_sites_info"][0]["pose"]["position"]["x"] = math.nan
    if bad == "quaternion": data["comment_sites_info"][0]["pose"]["orientation"] = {}
    if bad == "task_zero": data["params_id"] = "0"
    with pytest.raises(ValueError):
        task_site_destination(data, MAP_ID, "1")


def test_task_name_and_map_must_both_match_uniquely():
    data = profile()
    assert select_saved_task([data], MAP_ID, "test") is data
    for tasks, map_id, name in (([data, data], MAP_ID, "test"), ([data], 10, "test"), ([data], MAP_ID, "301")):
        with pytest.raises(ValueError):
            select_saved_task(tasks, map_id, name)


def test_task_query_ignores_old_response_and_in_progress_status():
    assert task_query_result({"id": 2, "code": "CODE_SUCCESS"}, 1) is None
    assert task_query_result({"id": 1, "code": "CODE_IN_PROC"}, 1) is None
    with pytest.raises(RuntimeError):
        task_query_result({"id": 1, "code": "CODE_FAIL", "error_message": "missing task"}, 1)
    with pytest.raises(ValueError):
        task_query_result({"id": 1, "code": "CODE_SUCCESS"}, 1)
    assert task_query_result({"id": 1, "code": "CODE_SUCCESS",
                              "get_fix_line_intro_task_list_with_map_id_rsp": {"list": []}}, 1) == []
