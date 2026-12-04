from types import SimpleNamespace
import math
import threading
import pytest
from x2_fetch.workflow import Pose
from x2_fetch.visual_approach import may_approach, approach_goal, ApproachBudget


CFG = dict(grasp_target_x_min=.24, grasp_target_x_max=.48,
           grasp_target_y_min=-.60, grasp_target_y_max=-.10, approach_step_limit=.25)


@pytest.mark.parametrize('status,expected', [(13, True), (31, True), (2, False), (4, False),
                                          (18, False), (22, False), (None, False)])
def test_only_nearby_outbound_blockage_transfers(status, expected):
    result = SimpleNamespace(status='failure', vendor_status=status)
    args = dict(enabled=True, outbound=True, distance=.745, limit=1.)
    assert may_approach(result, **args) == expected
    for change in ({'enabled':False}, {'outbound':False}, {'distance':1.01},
                   {'distance':None}, {'distance':float('nan')}):
        assert not may_approach(result, **(args | change))


def test_local_goal_rotates_into_map_and_limits_each_step():
    start = Pose(2., 3., math.pi/2)
    goal = approach_goal(start, (.86, -.35, .2), CFG)
    assert goal.x == pytest.approx(2.)
    assert goal.y == pytest.approx(3.25)
    assert goal.yaw == start.yaw
    close = approach_goal(Pose(0,0,0), (.5,-.35,.2), CFG)
    assert close.x == pytest.approx(.07)  # nearest interior point x=.43, not center=.36


@pytest.mark.parametrize('xyz', [(.05,-.2,.2), (2.,-.2,.2), (.7,1.,.2),
                                (.7,-.2,1.), (.7,-.2,float('nan')), (.2,-.2,.2)])
def test_unknown_geometry_and_backward_motion_rejected(xyz):
    with pytest.raises(RuntimeError):
        approach_goal(Pose(0,0,0), xyz, CFG)


def test_budget_counts_backtracking_and_localization_jumps():
    budget = ApproachBudget(Pose(0,0,0), .8)
    budget.update(Pose(.3,0,0)); budget.update(Pose(0,0,0))
    with pytest.raises(RuntimeError, match='累计'):
        budget.update(Pose(.3,0,0))


def test_post_grasp_retreat_uses_direct_reverse_speed_without_geometry_guard():
    pytest.importorskip('aimdk_msgs.msg')
    from x2_fetch.visual_approach_controller import VisualApproachController
    c=VisualApproachController.__new__(VisualApproachController)
    c.node=SimpleNamespace(cfg={'execute':True},
                           get_logger=lambda:SimpleNamespace(info=lambda text:None))
    c.lock=threading.RLock();c.profile=SimpleNamespace(command_lease=.12)
    c.purpose='align';c.deadline=123.;c.motion_guard='old-guard';c.owned=True
    c.lease=(0.,0.,0.);c.registered=False;c.cleanup_error='';c.fault=''
    leases=[];finished=[]
    c.begin_motion=lambda:None
    c.command_health=lambda:leases.append(c.lease)
    c.finish_motion=lambda error:finished.append(error)
    c.retreat(.03,.3)
    active=[(vx,vy,expiry) for vx,vy,expiry in leases if vx or vy]
    assert active and all(vx<0 and vy==0. for vx,vy,_ in active)
    assert all(abs(vx)==pytest.approx(.3) for vx,_,_ in active)
    assert finished==[None] and c.purpose=='align' and c.motion_guard=='old-guard'


def test_tracker_moves_and_scales_the_same_object_and_rejects_loss():
    import cv2
    import numpy as np
    from x2_fetch.selection_tracker import SelectionTracker
    rng = np.random.default_rng(4)
    patch = rng.integers(0,256,(60,30,3),dtype=np.uint8)
    first = np.zeros((200,300,3),dtype=np.uint8)
    first[50:110,100:130] = patch
    tracker = SelectionTracker(first, (100,50,130,110))
    second = np.zeros_like(first)
    second[54:114,105:135] = patch
    assert tracker.update(second) == (105,54,135,114)
    third = np.zeros_like(first)
    third[55:122,108:142] = cv2.resize(patch,(34,67))
    assert tracker.update(third) == (108,55,142,122)
    with pytest.raises(RuntimeError, match='丢失'):
        tracker.update(np.zeros_like(first))


def test_textureless_selection_rejected():
    import numpy as np
    from x2_fetch.selection_tracker import SelectionTracker
    with pytest.raises(RuntimeError, match='纹理'):
        SelectionTracker(np.zeros((100,100,3),dtype=np.uint8), (10,10,60,80))


def test_fetch_can_skip_stationary_confirmation():
    from test_workflow import IO
    from x2_fetch.workflow import run_task
    io = IO()
    io.cfg = dict(confirm_stopped=False)
    run_task(io, Pose(1,2,0))
    before_selection = io.events[:io.events.index(('web_grasp',None))]
    assert ('stopped',None) not in before_selection
    assert ('stage','settling') not in before_selection


def test_arrival_chooses_current_largest_bottle_without_old_pixel():
    from x2_fetch.selection_tracker import current_bottle
    small=dict(target='bottle',x_min=10,y_min=20,x_max=20,y_max=40)
    large=dict(target='bottle',x_min=70,y_min=30,x_max=100,y_max=90)
    cup=dict(target='cup',x_min=0,y_min=0,x_max=200,y_max=200)
    assert current_bottle([small,cup,large]) is large
    assert current_bottle([small,dict(small)]) is small
    assert current_bottle([large]) is large
    with pytest.raises(RuntimeError,match='未识别到水瓶'):
        current_bottle([cup])
