"""Read-only reuse of the same staged grasp planner and launch configuration."""
from pathlib import Path
from types import SimpleNamespace
import yaml


class GraspPreview:
    def __init__(self, node, config_path):
        from x2_arm.config import X2IKConfig
        from x2_arm.native_solver import create_ik_solver
        from x2_grasp.grasp_parameters import DEFAULTS, validate_parameters
        if not config_path:
            raise RuntimeError('GRASP_CONFIG_REQUIRED: 缺少与后端一致的抓取配置')
        params = yaml.safe_load(Path(config_path).expanduser().read_text())['x2_grasp_node']['ros__parameters']
        values = dict(DEFAULTS)
        values.update({k:v for k,v in params.items() if k in DEFAULTS})
        values.update(execute=False,arm_side='right',hold_after_grasp=True)
        self.args = SimpleNamespace(**values)
        validate_parameters(self.args)
        # No hardware adapter, command publisher, action client, or mode service.
        self.facade = SimpleNamespace(node=node,solver=create_ik_solver(
            X2IKConfig.default_omnipicker(),self.args.ik_backend))

    def check(self, xyz, current_arm, canceled):
        from x2_grasp.grasp_planner import plan_grasp, validate_target
        validate_target(xyz,'base_link','微调预规划')
        plan_grasp(self.facade,current_arm,xyz,self.args,'grounding',canceled)
