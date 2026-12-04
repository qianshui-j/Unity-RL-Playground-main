import math
import threading
from types import SimpleNamespace as NS
import pytest
import yaml
from approach_fixtures import profile_data
from x2_fetch.approach_profile import ApproachProfile
from x2_fetch.visual_search import search_translation,validate_scan
from x2_fetch.workflow import Pose,run_task


def test_search_runs_before_selection_without_stationary_gate():
    from test_workflow import IO
    io=IO();io.cfg=dict(confirm_stopped=False,search_before_selection=True)
    io.search_for_object=lambda pose:io.events.append(('search',pose))
    goal=Pose(.8,0,0);run_task(io,goal)
    assert io.events.index(('search',goal))<io.events.index(('web_grasp',None))
    assert ('stage','settling') not in io.events


def test_search_target_is_toward_saved_pose_and_never_past_it(tmp_path):
    p=tmp_path/'profile.yaml';p.write_text(yaml.safe_dump(profile_data()));profile=ApproachProfile(p)
    cfg=dict(approach_entry_distance=1.,approach_max_speed=.3,approach_step_limit=.25)
    dx,dy=search_translation(Pose(1,2,math.pi/2),Pose(1,2.8,0),profile,cfg,.5)
    assert 0<dx<.25 and abs(dy)<1e-6
    for target in (Pose(1,3.1,0),Pose(1,1.5,0),Pose(1,2.01,0)):
        with pytest.raises(RuntimeError):search_translation(Pose(1,2,math.pi/2),target,profile,cfg,.5)
    with pytest.raises(RuntimeError):search_translation(Pose(1,2,math.pi/2),Pose(1,2.8,0),profile,cfg,.03)


@pytest.mark.parametrize('change',[{'ok':False,'error':'HTTP timeout'},{'id':'old'},
    {'session':'old'},{'stamp_ns':100},{'bottle_count':False},{'bottle_count':-1}])
def test_failed_stale_or_other_request_is_never_absence(change):
    result=dict(ok=True,session='s',id='r',stamp_ns=101,bottle_count=0)
    with pytest.raises(RuntimeError):validate_scan(result|change,'s','r',100)


def test_valid_absence_and_visibility_are_distinct():
    r=dict(ok=True,session='s',id='r',stamp_ns=101,bottle_count=0)
    assert not validate_scan(r,'s','r',100)
    assert validate_scan(r|{'bottle_count':2},'s','r',100)


def test_search_budget_stop_rescans_before_disabling_grasp():
    pytest.importorskip('rclpy')
    from x2_fetch.node import FetchNode
    from x2_fetch.visual_approach import MeasuredTravel

    class Profile:
        odom_noise=.01
        odom_speed_limit=.5
        distance_reserve=0.
        position_tolerance=.03

        @staticmethod
        def direction(dx,dy,speed_cap):
            return {'min_distance':.02}

    class Controller:
        profile=Profile()
        registered=False
        purpose=''

        def __init__(self):
            self.travel=MeasuredTravel(.01,.5)

        def prepare(self,deadline):
            return None

        def move(self,*args):
            self.travel.travelled=.21
            raise RuntimeError('DISTANCE_BUDGET: 接近实际路程达到边界')

    class Logger:
        def info(self,*args):
            pass

        def warning(self,*args):
            pass

    node=FetchNode.__new__(FetchNode)
    node.cfg=dict(approach_backend='rgbd_odom_mc',execute=True,
                  approach_distance_limit=.8,approach_step_limit=.25,
                  approach_max_speed=.3,search_timeout=5.)
    node.approach_controller=None
    node.search_session=''
    node.search_travelled=0.
    node.approach_progress={}
    node.search_request_id=''
    node.search_result=None
    node.lock=threading.Lock()
    controller=Controller()
    scans=iter((False,True))
    node.approach_handoff=lambda deadline: None
    node.check=lambda: None
    node.stage=lambda value: None
    node.get_logger=lambda: Logger()
    node.get_approach_controller=lambda: controller
    node.scan_for_bottle=lambda deadline: next(scans)

    node.search_for_object(NS())

    assert node.search_travelled == .21
    assert controller.purpose == 'align'
