from types import SimpleNamespace
import pytest
import numpy as np
pytest.importorskip("pinocchio")
from x2_arm import X2IKConfig, create_ik_solver, native_backend_available
from x2_arm.trajectory import interpolate_arm_pos
from x2_arm.config import ArmSide
from x2_grasp.grasp_parameters import DEFAULTS
from x2_grasp.grasp_planner import plan_grasp

INITIAL = [0.3904886245727539, -0.022338390350341797, -0.009490966796875,
 -1.1758756637573242, 0.011408805847167969, -0.00019073486328125,
 0.01201629638671875, 0.3979668617248535, 0.016969680786132812,
 0.011408805847167969, -1.1689724922180176, 0.001438140869140625,
 0.00133514404296875, -0.00514984130859375]

@pytest.mark.parametrize('backend',['native','python'])
@pytest.mark.parametrize('target', [[.2990615008393468,-.18184124943123428,.24156084989585114],
 [.33,-.18,.24], [.29,-.22,.24]])
def test_recorded_target_with_historical_standing_pose(target,backend):
    if backend=="native" and not native_backend_available():
        pytest.skip("native IK extension not built")
    solver=create_ik_solver(X2IKConfig.default_omnipicker(),backend=backend)
    logger=SimpleNamespace(info=print,warning=print)
    node=SimpleNamespace(solver=solver,node=SimpleNamespace(get_logger=lambda:logger))
    args=SimpleNamespace(**{**DEFAULTS,'arm_side':'right','hold_after_grasp':True,
      'grasp_plane_z':.21223001108115544,'gripper_reach':.11,'grasp_x_offset':.05,
      'post_grasp_lift':.08,'min_post_grasp_lift':.05,'post_grasp_retract':.20})
    plan=plan_grasp(node,INITIAL,target,args,'grounding')
    assert not plan.place_steps
    assert plan.return_segments[-1][1][-1].arm_pos==pytest.approx(solver.clip_arm_pos(INITIAL))

    # Validate the exact smoothstep interpolation used by command execution.
    side=ArmSide.RIGHT
    previous=plan.high_retract_steps[-1].arm_pos if plan.high_retract_steps else plan.post_grasp.arm_pos
    start_xyz=solver.fk_xyz(side,previous)
    prep_xyz=solver.fk_xyz(side,plan.retract_arm_pos)
    tolerance=args.high_retract_position_tolerance
    for stage,results in plan.return_segments:
        for result in results:
            a=solver.fk_xyz(side,previous); b=solver.fk_xyz(side,result.arm_pos)
            floor=args.grasp_plane_z+args.min_post_grasp_lift if stage=='returning_high' else min(a[2],b[2])
            forward=max(start_xyz[0],prep_xyz[0]) if stage=='returning_high' else max(a[0],b[0])
            for waypoint in interpolate_arm_pos(previous,result.arm_pos,duration=1.):
                xyz=solver.fk_xyz(side,waypoint.arm_pos)
                assert waypoint.arm_pos[:7]==pytest.approx(solver.clip_arm_pos(INITIAL)[:7])
                assert np.isfinite(waypoint.arm_pos).all()
                assert xyz[2]>=floor-tolerance
                assert xyz[0]<=forward+tolerance
                assert xyz[1]<=-.10+tolerance
            previous=result.arm_pos
