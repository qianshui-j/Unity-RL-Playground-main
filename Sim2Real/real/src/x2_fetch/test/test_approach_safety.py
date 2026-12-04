import math
from types import SimpleNamespace as NS
import numpy as np
import pytest
import yaml
from approach_fixtures import profile_data
from x2_fetch.approach_profile import ApproachProfile
from x2_fetch.approach_clearance import LiveGrid
from x2_fetch.visual_approach import approach_candidates, MeasuredTravel, short_stop_target
from x2_fetch.workflow import Pose


@pytest.fixture
def profile(tmp_path):
    path=tmp_path/'profile.yaml';path.write_text(yaml.safe_dump(profile_data()))
    return ApproachProfile(path)


def test_missing_or_unverified_calibration_never_enables_motion(tmp_path):
    with pytest.raises(RuntimeError,match='CALIBRATION_REQUIRED'):ApproachProfile('')
    path=tmp_path/'p.yaml';path.write_text('version: 1\nverified: false\n')
    with pytest.raises(RuntimeError,match='CALIBRATION_REQUIRED'):ApproachProfile(path)


@pytest.mark.parametrize('field,value',[('odom_noise',float('nan')),('command_lease',.5),
    ('input_timeout_ms',1000),('position_tolerance',.001),('stop_hold',.02)])
def test_invalid_timing_or_noise_profile_rejected(tmp_path,field,value):
    d=profile_data();d[field]=value
    path=tmp_path/'p.yaml';path.write_text(yaml.safe_dump(d))
    with pytest.raises(ValueError):ApproachProfile(path)


def test_left_bottle_uses_nearest_interior_within_total_budget():
    cfg=dict(grasp_target_x_min=.24,grasp_target_x_max=.48,
             grasp_target_y_min=-.60,grasp_target_y_max=-.10)
    dx,dy,xyz=approach_candidates((.994,.212,.237),cfg)[0]
    assert .6<math.hypot(dx,dy)<.8
    assert dy>0 and xyz[1]<0
    assert math.hypot(.994-.36,.212+.35)>.8


def test_final_candidate_includes_early_braking_in_grasp_reachability():
    cfg=dict(grasp_target_x_min=.24,grasp_target_x_max=.48,
             grasp_target_y_min=-.60,grasp_target_y_max=-.10)
    candidates=approach_candidates((.994,.212,.237),cfg)
    dx,dy,xyz=candidates[0]
    with pytest.raises(RuntimeError,match='STOPPING_RANGE'):
        short_stop_target(xyz,dx,dy,.095,cfg)
    feasible=[]
    for dx,dy,xyz in candidates:
        if math.hypot(dx,dy)>.8:continue
        try:feasible.append(short_stop_target(xyz,dx,dy,.095,cfg))
        except RuntimeError:pass
    assert feasible


def test_repeated_stamps_stationary_noise_and_jump(profile):
    t=MeasuredTravel(.01,.3)
    for i in range(100):t.update(Pose((i%2)*.004,0,0),i*.05)
    assert t.travelled==0
    t.update(Pose(.2,0,0),4.95)  # same stamp ignored
    assert t.travelled==0
    with pytest.raises(RuntimeError,match='JUMP'):t.update(Pose(.8,0,0),5.)


def grid(cells=None,stamp=10.,yaw=0.):
    return LiveGrid(stamp,.05,-2.,-2.,yaw,np.zeros((80,80)) if cells is None else cells)


def test_swept_area_checks_intermediate_and_side_obstacles(profile):
    g=grid();g.require_clear(Pose(0,0,0),.25,.2,profile,10.01)
    for x,y in ((.3,0),(.1,.35),(.45,.2)):
        cells=np.zeros((80,80));cells[int((y+2)/.05),int((x+2)/.05)]=100
        with pytest.raises(RuntimeError,match='BLOCKED'):
            grid(cells).require_clear(Pose(0,0,0),.25,.2,profile,10.01)


@pytest.mark.parametrize('cause',['unknown','edge','stale','future'])
def test_missing_coverage_and_bad_time_block(profile,cause):
    cells=np.zeros((80,80));pose=Pose(0,0,0);now=10.01
    if cause=='unknown':cells[40,42]=np.nan
    if cause=='edge':pose=Pose(1.8,0,0)
    if cause=='stale':now=11.
    if cause=='future':now=9.
    with pytest.raises(RuntimeError):grid(cells).require_clear(pose,.25,0,profile,now)


def test_rotated_grid_checks_world_coordinates(profile):
    # origin chosen so rotated grid still covers the origin
    cells=np.zeros((80,80));g=LiveGrid(10,.05,2.,-2.,math.pi/2,cells)
    g.require_clear(Pose(0,0,0),.2,0,profile,10.01)
    cells[36,40]=100
    with pytest.raises(RuntimeError,match='BLOCKED'):
        g.require_clear(Pose(0,0,0),.2,0,profile,10.01)


def test_grid_map_column_major_circular_buffer(profile):
    profile.grid=dict(profile.grid,type='grid_map',layer='obstacles')
    # logical [x,y] indices run from positive map coordinates toward negative.
    logical=np.arange(12).reshape(3,4)
    stored=np.roll(logical,(1,2),axis=(0,1))
    q=NS(x=0.,y=0.,z=0.,w=1.)
    msg=NS(header=NS(frame_id='map',stamp=NS(sec=10,nanosec=0)),
        info=NS(resolution=.05,length_x=.15,length_y=.2,pose=NS(
            position=NS(x=0.,y=0.),orientation=q)),layers=['obstacles'],
        data=[NS(layout=NS(dim=[NS(label='column_index',size=4,stride=12),
                               NS(label='row_index',size=3,stride=3)],data_offset=0),
                 data=stored.flatten(order='F').tolist())],outer_start_index=1,inner_start_index=2)
    g=LiveGrid.from_message(msg,profile)
    np.testing.assert_array_equal(g.cells,logical[::-1,::-1].T)
    assert g.origin_x==pytest.approx(-.075)
    msg.data[0].layout.dim[1].stride=99
    with pytest.raises(ValueError,match='布局'):LiveGrid.from_message(msg,profile)


def test_grasp_preview_only_exposes_solver_and_reuses_grasp_configuration(tmp_path,monkeypatch):
    import sys
    from types import ModuleType
    native=ModuleType('x2_arm.native_solver')
    native.create_ik_solver=lambda cfg,backend:'readonly-solver'
    monkeypatch.setitem(sys.modules,'x2_arm.native_solver',native)
    from x2_fetch.approach_grasp_preview import GraspPreview
    import x2_grasp.grasp_planner as planner
    path=tmp_path/'grasp.yaml'
    path.write_text(yaml.safe_dump({'x2_grasp_node':{'ros__parameters':{
        'execute':True,'grasp_plane_z':.18223,'arm_side':'auto','gripper_reach':.02}}}))
    preview=GraspPreview(NS(),path)
    called=[]
    def plan(facade,current,xyz,args,source,cancel):
        assert set(vars(facade))=={'node','solver'}
        assert facade.solver=='readonly-solver' and not args.execute
        assert args.arm_side=='right' and args.hold_after_grasp
        assert args.grasp_plane_z==.18223 and args.gripper_reach==.02
        called.append(xyz)
    monkeypatch.setattr(planner,'plan_grasp',plan)
    preview.check((.4,-.3,.2),[0.]*14,lambda:False)
    assert called==[(.4,-.3,.2)]
