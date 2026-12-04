import pytest
from x2_fetch.workflow import Pose, matches_fetch, read_destination, run_task


@pytest.mark.parametrize("text", ["去厨房给我拿一瓶水", "去 厨房 给我 取 水", "帮我去厨房带瓶水"])
def test_fetch_keywords(text):
    assert matches_fetch(text)


@pytest.mark.parametrize("text", ["不要去厨房拿水", "厨房在哪里", "给我拿水", "去厨房", "取消去厨房取水"])
def test_other_or_negative_speech_does_not_start_task(text):
    assert not matches_fetch(text)


def test_editor_waypoints_and_current_file_reloaded(tmp_path):
    path = tmp_path / "points.yaml"
    path.write_text("frame_id: map\nwaypoints:\n- {id: kitchen, name: 厨房, x: 1, y: 2, yaw: 0.5}\nroute: []\n")
    assert read_destination(path, "kitchen") == Pose(1, 2, 0.5)
    assert all(isinstance(value, float) for value in vars(read_destination(path, "kitchen")).values())
    assert read_destination(path, "厨房") == Pose(1, 2, 0.5)
    path.write_text("frame_id: other\nwaypoints: []\n")
    with pytest.raises(ValueError, match="frame_id"):
        read_destination(path, "kitchen")


@pytest.mark.parametrize("content", ["waypoints: []", "waypoints: [{id: kitchen, x: .nan, y: 0, yaw: 0}]",
                                     "waypoints: [{id: kitchen}, {name: kitchen}]"])
def test_unknown_ambiguous_or_invalid_points_rejected(tmp_path, content):
    path = tmp_path / "points.yaml"
    path.write_text(content)
    with pytest.raises(ValueError):
        read_destination(path, "kitchen")


class IO:
    def __init__(self, fail=None):
        self.events, self.fail = [], fail
    def event(self, name, arg=None):
        self.events.append((name, arg))
        if name == self.fail:
            raise RuntimeError("injected failure")
    def capture_home(self):
        self.event("home")
        return Pose(8, 9, 1)
    def stage(self, v): self.event("stage", v)
    def navigate(self, p): self.event("navigate", p)
    def wait_stopped(self): self.event("stopped")
    def mode(self, m): self.event("mode", m)
    def wait_web_grasp(self): self.event("web_grasp")
    def verify_arm_return(self): self.event("verify")
    def retreat_after_grasp(self): self.event("retreat")
    def handover(self): self.event("handover")
    def release_right(self): self.event("release")
    def say(self, text): self.event("say", text)


def test_return_standing_and_release_boundaries():
    io = IO()
    run_task(io, Pose(1, 2, 0))
    events = io.events
    assert [arg for name, arg in events if name == "navigate"] == [Pose(1, 2, 0), Pose(8, 9, 1)]
    grasp = events.index(("web_grasp", None))
    assert events[grasp + 2] == ("mode", "STAND_DEFAULT")
    assert events[grasp + 3] == ("retreat", None)
    announcement = events.index(("say", "已经拿到啦，我来递给你。"))
    assert announcement == grasp + 4
    assert events[announcement + 1] == ("stage", "returning")
    handover = events.index(("handover", None))
    assert events[handover-2:handover] == [("mode", "STAND_DEFAULT"), ("stage", "handover")]
    assert grasp < handover


@pytest.mark.parametrize("fail", ["navigate", "stopped", "mode", "web_grasp", "retreat"])
def test_any_failed_boundary_prevents_release(fail):
    io = IO(fail=fail)
    with pytest.raises(RuntimeError):
        run_task(io, Pose(1, 2, 0))
    assert ("handover", None) not in io.events
    assert ("say", "已经拿到啦，我来递给你。") not in io.events
    if fail in ("web_grasp", "verify"):
        assert sum(name == "navigate" for name, _ in io.events) == 1

from x2_fetch.workflow import resolve_fetch_destination, run_navigation


@pytest.fixture
def named_points(tmp_path):
    path = tmp_path / 'named.yaml'
    path.write_text('frame_id: map\nwaypoints:\n'
                    '- {id: kitchen, name: 厨房, x: 1, y: 2, yaw: 0.5}\n'
                    '- {id: living, name: 客厅, x: 3, y: 4, yaw: 1}\n'
                    '- {id: door, name: 厨房门口, x: 5, y: 6, yaw: 2}\n')
    return path


@pytest.mark.parametrize('text,name,pose', [
    ('去厨房帮我拿一瓶水', '厨房', Pose(1, 2, 0.5)),
    ('到客厅给我取瓶水', '客厅', Pose(3, 4, 1)),
    ('去厨房门口给我拿水', '厨房门口', Pose(5, 6, 2)),
])
def test_spoken_name_resolves_saved_pose(named_points, text, name, pose):
    selected = resolve_fetch_destination(text, named_points)
    assert selected.name == name and selected.pose == pose


@pytest.mark.parametrize('text', ['去卧室拿水', '去厨房和客厅拿水', '去厨房门口或者厨房拿水'])
def test_unknown_and_multiple_destinations_not_guessed(named_points, text):
    with pytest.raises(ValueError, match='唯一地点'):
        resolve_fetch_destination(text, named_points)


@pytest.mark.parametrize('text', ['不要去客厅拿水', '别到厨房拿水', '到客厅看看', '厨房在哪里'])
def test_negative_or_unrelated_commands_not_accepted(named_points, text):
    assert resolve_fetch_destination(text, named_points) is None


def test_duplicate_names_invalid_coordinates_and_map_frame_rejected(named_points):
    named_points.write_text('waypoints: [{name: 客厅, x: 1, y: 2, yaw: 0}, {name: 客厅, x: 3, y: 4, yaw: 0}]')
    with pytest.raises(ValueError, match='唯一地点'):
        resolve_fetch_destination('去客厅拿水', named_points)
    named_points.write_text('waypoints: [{name: 客厅, x: .nan, y: 2, yaw: 0}]')
    with pytest.raises(ValueError, match='有限数值'):
        resolve_fetch_destination('去客厅拿水', named_points)
    named_points.write_text('frame_id: other\nwaypoints: []')
    with pytest.raises(ValueError, match='frame_id'):
        resolve_fetch_destination('去客厅拿水', named_points)


def test_navigation_only_stops_at_destination():
    io = IO()
    run_navigation(io, Pose(1, 2, 0))
    assert io.events == [('stage', 'outbound'), ('navigate', Pose(1, 2, 0)),
                         ('stage', 'arrived'), ('stopped', None), ('stage', 'completed')]


@pytest.mark.parametrize('text', ['帮我去桌上拿瓶水', '去桌子上帮我拿一瓶水', '到桌上取水'])
def test_explicit_spoken_alias_uses_same_saved_table_pose(tmp_path,text):
    path=tmp_path/'points.yaml'
    path.write_text('frame_id: map\nwaypoints: [{id: table, name: 桌子, aliases: [桌上], x: 5.275, y: 2.364, yaw: 0.369}]\n')
    result=resolve_fetch_destination(text,path)
    assert result.name=='桌子' and result.key=='table'
    assert result.pose==Pose(5.275,2.364,.369)
    assert resolve_fetch_destination('不要去桌上拿水',path) is None
    with pytest.raises(ValueError): resolve_fetch_destination('去餐桌上拿水',path)


def test_shared_alias_and_malformed_aliases_are_rejected(tmp_path):
    path=tmp_path/'points.yaml'
    path.write_text('waypoints: [{id: a, name: 桌子, aliases: [桌上], x: 1, y: 2, yaw: 0}, {id: b, name: 餐桌, aliases: [桌上], x: 3, y: 4, yaw: 0}]\n')
    with pytest.raises(ValueError,match='唯一地点'): resolve_fetch_destination('去桌上拿水',path)
    path.write_text('waypoints: [{id: a, name: 桌子, aliases: 桌上, x: 1, y: 2, yaw: 0}]\n')
    with pytest.raises(ValueError,match='aliases'): resolve_fetch_destination('去桌上拿水',path)
