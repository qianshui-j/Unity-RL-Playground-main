"""Keep the active launch parameters and duplicate-instance guards."""

import ast
from pathlib import Path

import pytest
import yaml

from eldercare_delivery.runtime import paths, supervisor as runtime


PACKAGE = Path(__file__).resolve().parents[1]


def test_sdk_and_navigation_loading_preserves_execution_bounds_and_retires_fixed_wait():
    config = paths.config_directory()
    baseline = yaml.load((config / 'grasp/baseline.yaml').read_text(), Loader=yaml.FullLoader)[
        '/**'
    ]['ros__parameters']
    override = yaml.safe_load((config / 'grasp/override.yaml').read_text())['/**'][
        'ros__parameters'
    ]
    merged = dict(baseline, **override)
    assert merged['execute'] is True
    assert merged['grasp_plane_z'] == 0.14523001108115546
    assert merged['duration'] == merged['approach_duration'] == 1.0
    assert merged['grip_close_seconds'] == 1.2
    assert merged['initial_close_seconds'] == 0.5
    assert merged['arm_side'] == 'right'
    assert merged['grasp_x_offset'] == 0.0
    navigation = yaml.safe_load((config / 'navigation/override.yaml').read_text())['/**'][
        'ros__parameters'
    ]
    assert navigation['require_physical_stop'] is True
    assert navigation['path_speed_scale'] == 1.0
    assert navigation['docking_max_forward'] == 0.4
    assert navigation['docking_max_lateral'] == 0.3
    assert navigation['docking_position_tolerance'] == 0.12
    assert navigation['docking_yaw_tolerance'] == 0.15
    assert navigation['path_lookahead'] == 0.35
    assert navigation['path_docking_distance'] == 0.30
    assert navigation['path_heading_tolerance'] == 0.35
    assert tuple(
        navigation[name] for name in ('path_max_forward', 'path_max_lateral', 'path_max_angular')
    ) == (0.4, 0.5, 1.0)
    assert navigation['gait_min_angular'] == 0.15
    assert navigation['docking_max_angular'] == 0.6
    assert navigation['docking_near_angular_limit'] == 0.6
    assert navigation['direct_max_forward'] == 0.25
    assert navigation['direct_min_forward'] == 0.20
    assert navigation['retreat_max_forward'] == 0.25
    assert navigation['direct_max_lateral'] == 0.30
    assert navigation['direct_min_lateral'] == 0.30
    assert navigation['direct_max_angular'] == 0.60
    assert navigation['direct_min_angular'] == 0.30
    assert navigation['transit_min_angular'] == 0.30
    assert navigation['direct_yaw_gain'] == 3.0
    assert 'gait_transition_settle' not in navigation
    assert navigation['docking_stable_seconds'] == 1.0
    assert navigation['direct_yaw_tolerance'] == 0.12
    assert navigation['direct_position_tolerance'] == 0.08
    assert navigation['direct_align_before_translation'] is True
    assert navigation['direct_precision_control'] is True
    assert navigation['target_precision_control'] is True


@pytest.mark.parametrize(
    'name',
    [
        '/x2_grasp_node',
        '/x2_rgbd_localizer',
        '/x2_command_publisher',
        '/x2_sim_robot_hal',
        '/local_vision',
        '/portable_local_vision',
    ],
)
def test_starter_rejects_existing_grasp_nodes_without_stopping_them(monkeypatch, name):
    calls = []

    def output(command, **options):
        calls.append((command, options))
        return '/unrelated_node\n' + name + '\n'

    monkeypatch.setattr(runtime.subprocess, 'check_output', output)
    with pytest.raises(RuntimeError, match='complete original UI cleanup'):
        runtime.require_grasp_graph_absent({'ROS_DOMAIN_ID': '70'})
    assert len(calls) == 1
    assert calls[0][0][:3] == ['ros2', 'node', 'list']
    assert '--no-daemon' in calls[0][0]
    assert calls[0][0][calls[0][0].index('--spin-time') + 1] == '5'
    assert calls[0][1]['timeout'] == 15.0
    assert calls[0][1]['env']['ROS_DOMAIN_ID'] == '70'


def test_starter_accepts_unrelated_nodes_and_propagates_discovery_failures(monkeypatch):
    monkeypatch.setattr(
        runtime.subprocess, 'check_output', lambda *args, **kwargs: '/unrelated_node\n'
    )
    runtime.require_grasp_graph_absent({'ROS_DOMAIN_ID': '70'})

    def failed(*args, **kwargs):
        raise runtime.subprocess.TimeoutExpired('node list', 15.0)

    monkeypatch.setattr(runtime.subprocess, 'check_output', failed)
    with pytest.raises(runtime.subprocess.TimeoutExpired):
        runtime.require_grasp_graph_absent({'ROS_DOMAIN_ID': '70'})


def test_nav2_smoothing_preserves_the_executor_forward_speed():
    config = paths.config_directory()
    executor = yaml.safe_load((config / 'navigation/override.yaml').read_text())['/**'][
        'ros__parameters'
    ]
    nav2 = yaml.safe_load((config / 'navigation/nav2.yaml').read_text())
    smoother = nav2['velocity_smoother']['ros__parameters']
    controller = nav2['controller_server']['ros__parameters']['FollowPath']
    cruise = tuple(
        executor[name] for name in ('path_max_forward', 'path_max_lateral', 'path_max_angular')
    )
    limit = cruise[0]
    assert limit >= executor['docking_max_forward']
    assert all(actual >= requested for actual, requested in zip(smoother['max_velocity'], cruise))
    assert all(
        actual <= -requested for actual, requested in zip(smoother['min_velocity'][1:], cruise[1:])
    )
    assert smoother['max_velocity'][0] >= limit
    assert smoother['min_velocity'][0] < 0.0
    assert controller['max_vel_x'] >= limit
    assert controller['max_speed_xy'] >= limit
    assert controller['max_vel_y'] >= cruise[1]
    assert controller['max_vel_theta'] >= cruise[2]
    # Player envelope (formerly read from ElderCareSimulation.unity); keep Nav2 below it.
    unity_max_forward = 1.2
    unity_max_other = 1.0
    assert smoother['max_velocity'][0] <= unity_max_forward, (
        'Nav2 must not request a cruise speed that Unity silently clamps'
    )
    assert smoother['max_velocity'][1] <= unity_max_other
    assert smoother['max_velocity'][2] <= unity_max_other
    assert abs(smoother['min_velocity'][0]) <= unity_max_other


def test_no_runtime_module_imports_retired_tools_or_mutates_module_search_path():
    for filename in (PACKAGE / 'eldercare_delivery').rglob('*.py'):
        tree = ast.parse(filename.read_text(encoding='utf-8'))
        for node in ast.walk(tree):
            if isinstance(node, ast.ImportFrom):
                assert not (node.module or '').startswith(
                    ('x2_sim_adapter', 'x2_portable_', 'x2_grasp_execution_', 'x2_grasp_validate_')
                )
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
                assert ast.unparse(node.func) not in ('sys.path.append', 'sys.path.insert')


def test_navigation_launch_keeps_parameter_file_precedence():
    source = (PACKAGE / 'launch/navigation.launch.py').read_text()
    assert source.index('navigation/baseline.yaml') < source.index('navigation/override.yaml')
    assert source.count("executable='eldercare_navigation_executor'") == 1
    assert 'eldercare_navigation_demo' not in source


def test_runtime_uses_sdk_baseline_then_override_without_default_action_submission():
    source = (PACKAGE / 'eldercare_delivery/runtime/supervisor.py').read_text()
    assert source.index('grasp/baseline.yaml') < source.index('grasp/override.yaml')
    assert 'ros2_humble.bash' not in source
    assert 'send_goal' not in source
    assert 'grasp_nodes.launch.py' in source
