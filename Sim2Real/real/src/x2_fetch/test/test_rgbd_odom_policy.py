import math
import pytest

from x2_fetch.rgbd_odom_policy import RGBDOdomPolicy, interpolate_pose, target_in_odom, target_in_body
from x2_fetch.visual_search import search_translation, forward_search_translation
from x2_fetch.workflow import Pose
from x2_fetch.rgbd_odom_policy import clearance_target, clearance_segment


def clearance_cfg():
    return dict(approach_body_front=.15,approach_target_clearance=.20,
                approach_grasp_margin=.05,grasp_target_x_min=.24,grasp_target_x_max=.48,
                grasp_target_y_min=-.60,grasp_target_y_max=-.10,
                approach_step_limit=.25,approach_max_speed=.3)


def test_clearance_is_from_body_front_and_does_not_stop_at_old_grasp_boundary():
    cfg=clearance_cfg()
    assert clearance_target((.48,-.35,.2),cfg)==pytest.approx((.35,-.35,.2))
    assert clearance_target((.8,.2,.2),cfg)==pytest.approx((.35,-.15,.2))
    # Already closer than requested: don't command reverse motion.
    assert clearance_target((.30,-.35,.2),cfg)==pytest.approx((.30,-.35,.2))


@pytest.mark.parametrize('xyz',[(.23,-.2,.2),(float('nan'),-.2,.2),(1.6,-.2,.2),(.8,-.2,.7)])
def test_invalid_or_too_close_clearance_target_rejected(xyz):
    with pytest.raises(RuntimeError):clearance_target(xyz,clearance_cfg())


def test_clearance_segments_cover_distance_without_tiny_final_step():
    cfg=clearance_cfg();p=RGBDOdomPolicy({'approach_mc_speed':.1})
    xyz=(.8,-.35,.2);target=clearance_target(xyz,cfg)
    dx,dy=clearance_segment(xyz,target,p,cfg,.79)
    assert (dx,dy)==pytest.approx(((.45+2*p.position_tolerance)/3,0.))
    assert dx+p.distance_reserve+2*p.odom_noise<=cfg['approach_step_limit']
    assert clearance_segment((.36,-.35,.2),target,p,cfg,.5) is None
    assert clearance_segment(xyz,target,p,cfg,.4)==pytest.approx((dx,dy))
    assert clearance_segment((.39,-.35,.2),target,p,cfg,.5)==pytest.approx((.04,0.))


@pytest.mark.parametrize('remaining', [.30, .15, .061])
def test_recorded_correction_can_take_next_step_without_budget_for_whole_route(remaining):
    from x2_fetch.rgbd_odom_policy import correction_target
    cfg=clearance_cfg();p=RGBDOdomPolicy({'approach_mc_speed':.3})
    xyz=(.5802042908633644,.15205920195276895,.2654319334909091)
    target=correction_target(xyz,cfg)
    required=math.hypot(xyz[0]-target[0],xyz[1]-target[1])
    assert required>remaining
    dx,dy=clearance_segment(xyz,target,p,cfg,remaining)
    assert p.position_tolerance<math.hypot(dx,dy)<required
    assert math.hypot(dx,dy)+p.distance_reserve+2*p.odom_noise<=min(.25,remaining)+1e-9
    assert dx/dy==pytest.approx((xyz[0]-target[0])/(xyz[1]-target[1]))


@pytest.mark.parametrize('remaining', [0., -.1, .059, float('nan'), float('inf')])
def test_next_segment_stops_when_no_usable_travel_allowance_remains(remaining):
    with pytest.raises(RuntimeError,match='DISTANCE_BUDGET'):
        clearance_segment((.58,.15,.26),(.35,-.15,.26),
                          RGBDOdomPolicy({'approach_mc_speed':.3}),clearance_cfg(),remaining)


def test_clearance_four_steps_include_early_stop_tolerance():
    cfg=clearance_cfg();p=RGBDOdomPolicy({'approach_mc_speed':.1})
    xyz=(.994,.212,.2);target=clearance_target(xyz,cfg);remaining=.79
    for _ in range(4):
        segment=clearance_segment(xyz,target,p,cfg,remaining)
        if segment is None:break
        length=math.hypot(*segment)
        assert length+p.distance_reserve+2*p.odom_noise <= .25+1e-9
        travelled=length-p.position_tolerance
        xyz=(xyz[0]-segment[0]*travelled/length,xyz[1]-segment[1]*travelled/length,xyz[2])
        remaining-=travelled
    assert math.hypot(xyz[0]-target[0],xyz[1]-target[1]) <= p.position_tolerance+1e-9


def test_old_rgbd_is_compensated_by_capture_time_not_receipt_time():
    history = [(10., Pose(0., 0., 0.)), (10.1, Pose(.01, 0., 0.))]
    captured = interpolate_pose(history, 10.05)
    world = target_in_odom((.995, -.2, .25), captured)
    current = target_in_body(world, Pose(.08, 0., 0.))
    assert current == pytest.approx((.92, -.2, .25))


def test_capture_pose_interpolates_wraparound_yaw():
    p = interpolate_pose([(1., Pose(0, 0, math.pi-.01)),
                          (1.1, Pose(0, 0, -math.pi+.01))], 1.05)
    assert abs(abs(p.yaw)-math.pi) < 1e-6
    xyz = (.5, -.2, .3)
    assert target_in_body(target_in_odom(xyz, p), p) == pytest.approx(xyz)


@pytest.mark.parametrize('samples,stamp', [([], 1.),
    ([(1., Pose(0, 0, 0))], 1.4),
    ([(1., Pose(0, 0, 0)), (2., Pose(.1, 0, 0))], 1.5)])
def test_missing_or_gapped_capture_odometry_rejected(samples, stamp):
    with pytest.raises(RuntimeError, match='VISION_ODOM_SYNC'):
        interpolate_pose(samples, stamp)


@pytest.mark.parametrize('speed', [0., -.1, .31, float('nan'), float('inf')])
def test_invalid_operating_speed_rejected(speed):
    with pytest.raises(ValueError):
        RGBDOdomPolicy({'approach_mc_speed': speed})


def test_no_profile_needed_and_search_reserves_distance_budget():
    p = RGBDOdomPolicy({'approach_mc_speed': .1})
    cfg = dict(approach_entry_distance=1., approach_step_limit=.25, approach_max_speed=.3)
    dx, dy = search_translation(Pose(0, 0, 0), Pose(.7, .1, 0), p, cfg, .5)
    assert p.grid is None
    assert math.hypot(dx, dy)+p.distance_reserve+2*p.odom_noise <= .25+1e-9
    assert p.direction(dx, dy, .05)['speed'] == .05
    with pytest.raises(RuntimeError, match='APPROACH_DIRECTION'):
        p.direction(-.1, 0., .1)


def test_forward_search_needs_no_map_destination_and_respects_remaining_budget():
    p = RGBDOdomPolicy({'approach_mc_speed': .1})
    cfg = dict(approach_step_limit=.25, approach_max_speed=.3)
    dx, dy = forward_search_translation(p, cfg, .5)
    assert (dx, dy) == pytest.approx((.21, 0.))
    dx, dy = forward_search_translation(p, cfg, .14)
    assert dx+p.distance_reserve+2*p.odom_noise <= .14+1e-9
    assert dy == 0.
    for remaining in [0., -.1, .04, float('nan'), float('inf')]:
        with pytest.raises(RuntimeError, match='SEARCH_NO_ROOM'):
            forward_search_translation(p, cfg, remaining)


def test_direct_travel_counts_fast_changes_without_inferred_speed_gate():
    from x2_fetch.visual_approach import MeasuredTravel
    p=RGBDOdomPolicy({'approach_mc_speed':.1})
    travel=MeasuredTravel(p.odom_noise,p.odom_speed_limit)
    travel.update(Pose(0,0,0),1.)
    travel.update(Pose(.025,0,.15),1.01)
    travel.update(Pose(0,0,0),1.02)
    assert travel.travelled==pytest.approx(.05)  # Backtracking still consumes budget.
    with pytest.raises(RuntimeError,match='ODOMETRY_INVALID'):
        travel.update(Pose(float('nan'),0,0),1.03)


def test_point_three_speed_is_supported_and_respects_overall_cap():
    p=RGBDOdomPolicy({'approach_mc_speed':.3})
    assert p.direction(.17,0.,.3)['speed']==pytest.approx(.3)
    assert p.direction(.17,0.,.2)['speed']==pytest.approx(.2)


@pytest.mark.parametrize('xyz,expected', [
    ((.424,.108,.267),(.424,-.15,.267)),
    ((.424,-.70,.267),(.424,-.55,.267)),
    ((.424,-.20,.267),(.424,-.20,.267)),
    ((.60,-.20,.267),(.35,-.20,.267)),
])
def test_correction_keeps_reachable_forward_distance(xyz,expected):
    from x2_fetch.rgbd_odom_policy import correction_target
    assert correction_target(xyz,clearance_cfg())==pytest.approx(expected)


@pytest.mark.parametrize('dy', [-.09, .09])
def test_lateral_speed_above_dead_zone_respects_global_cap(dy):
    p=RGBDOdomPolicy({'approach_mc_speed':.3, 'approach_mc_lateral_speed':.35})
    direction=p.direction(0.,dy,.35)
    assert direction['speed']==pytest.approx(.35) and direction['constant_speed']
    assert p.direction(0.,dy,.2)['speed']==pytest.approx(.2)
    assert p.direction(.1,dy,.35)['speed']==pytest.approx(.3)
    assert not p.direction(.1,dy,.35)['constant_speed']


def test_lateral_intent_survives_odometry_round_trip_and_small_forward_drift():
    p=RGBDOdomPolicy({'approach_mc_speed':.3, 'approach_mc_lateral_speed':.35})
    pose=Pose(1.,2.,.03)
    dx,dy,_=target_in_body(target_in_odom((0.,.25392081033703293,0.),pose),pose)
    assert dx>0.  # A mathematical lateral move is not floating-point zero.
    for forward in (dx,.002):
        d=p.direction(forward,dy,.35,lateral=True)
        assert d['constant_speed'] and d['speed']==pytest.approx(.35)
        assert p.direction(forward,dy,.2,lateral=True)['speed']==pytest.approx(.2)
    assert not p.direction(.1,dy,.35)['constant_speed']

@pytest.mark.parametrize('speed', [0., -.1, .81, float('nan'), float('inf')])
def test_invalid_lateral_speed_rejected(speed):
    with pytest.raises(ValueError):
        RGBDOdomPolicy({'approach_mc_speed':.3, 'approach_mc_lateral_speed':speed})
