import ast
import json
from pathlib import Path

import pytest
import yaml


PACKAGE_ROOT = Path(__file__).parents[2]
PARAMS_PATH = PACKAGE_ROOT / 'config' / 'navigation' / 'nav2.yaml'
LAUNCH_PATH = PACKAGE_ROOT / 'launch' / 'navigation_stack.launch.py'
REFERENCE_LAUNCH_PATH = PACKAGE_ROOT / 'launch' / 'reference_navigation.launch.py'
MAP_ROOT = PACKAGE_ROOT / 'maps' / 'eldercare_static'


def read_pgm(path):
    raw = path.read_bytes()
    cursor = 0

    def next_token():
        nonlocal cursor
        while cursor < len(raw):
            if raw[cursor] == ord('#'):
                cursor = raw.find(b'\n', cursor) + 1
            elif chr(raw[cursor]).isspace():
                cursor += 1
            else:
                break
        start = cursor
        while cursor < len(raw) and not chr(raw[cursor]).isspace():
            cursor += 1
        return raw[start:cursor]

    magic = next_token()
    width = int(next_token())
    height = int(next_token())
    maximum = int(next_token())
    while cursor < len(raw) and chr(raw[cursor]).isspace():
        cursor += 1
    return magic, width, height, maximum, raw[cursor:]


def test_nav2_uses_static_and_live_unity_obstacles():
    params = yaml.safe_load(PARAMS_PATH.read_text(encoding='utf-8'))
    expected = ['static_layer', 'obstacle_layer', 'inflation_layer']
    costmaps = (
        params['local_costmap']['local_costmap']['ros__parameters'],
        params['global_costmap']['global_costmap']['ros__parameters'],
    )
    for costmap in costmaps:
        assert costmap['plugins'] == expected
        # Preserve the old base circle and cover the raised tools; the shape
        # must retain orientation instead of assuming a 1 m-wide disk.
        footprint = json.loads(costmap['footprint'])
        low_x, high_x = min(p[0] for p in footprint), max(p[0] for p in footprint)
        low_y, high_y = min(p[1] for p in footprint), max(p[1] for p in footprint)
        assert low_x <= -0.35 and high_x >= 0.37
        assert low_y <= -0.35 and high_y >= 0.35
        assert costmap['inflation_layer']['inflation_radius'] == pytest.approx(0.80)
        source = costmap['obstacle_layer']['unity_physics']
        assert source['topic'] == '/unity/obstacles'
        assert source['data_type'] == 'PointCloud2'
        assert source['marking'] is True
        assert source['clearing'] is True
        # ObstacleLayer filters transformed map heights: pelvis-height and
        # tabletop hits must survive, while floor returns remain excluded.
        assert 0.0 < source['min_obstacle_height'] < 0.20
        assert source['max_obstacle_height'] >= 1.30


def test_nav2_path_controller_matches_the_humanoid_gait_contract():
    params = yaml.safe_load(PARAMS_PATH.read_text(encoding='utf-8'))
    controller = params['controller_server']['ros__parameters']
    follow_path = controller['FollowPath']

    assert follow_path['plugin'] == 'dwb_core::DWBLocalPlanner'
    assert follow_path['min_vel_x'] == 0.0
    assert follow_path['min_vel_y'] < 0.0
    assert follow_path['max_vel_y'] > 0.0
    assert follow_path['vy_samples'] > 1
    assert controller['progress_checker']['required_movement_radius'] <= 0.10


def test_launch_uses_eldercare_map_odom_aimdk_and_navigation_demo():
    launch = LAUNCH_PATH.read_text(encoding='utf-8')
    assert "'maps', 'eldercare_static', 'eldercare.yaml'" in launch
    assert "'localization_topic', default_value='/slam/lidar_odom'" in launch
    assert "'base_odom_topic', default_value='/odom'" in launch
    assert "executable='aimdk_velocity_bridge'" in launch
    assert "executable='eldercare_navigation_executor'" in launch
    assert "executable='eldercare_navigation_demo'" in launch
    reference_arguments = [
        node
        for node in ast.walk(ast.parse(launch))
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == 'DeclareLaunchArgument'
        and node.args
        and isinstance(node.args[0], ast.Constant)
        and node.args[0].value == 'reference_navigation'
    ]
    assert len(reference_arguments) == 1
    default = next(
        keyword.value
        for keyword in reference_arguments[0].keywords
        if keyword.arg == 'default_value'
    )
    assert ast.literal_eval(default) == 'true'
    assert launch.count('condition=IfCondition(reference_navigation)') == 2
    for forbidden in ('fast_lio', "'/scan'", 'amcl'):
        assert forbidden not in launch.lower()


def test_no_launch_or_install_entry_starts_retired_odometry_relay():
    for path in (PACKAGE_ROOT / 'launch').glob('*.launch.py'):
        source = path.read_text()
        assert 'navigation_odom_relay' not in source
        assert 'start_odom_relay' not in source
    assert 'navigation_odom_relay' not in (PACKAGE_ROOT / 'CMakeLists.txt').read_text()
    assert not (PACKAGE_ROOT / 'scripts/navigation_odom_relay.py').exists()


def test_executor_owns_base_output_without_subscribing_to_it_or_broadcasting_tf():
    source = (PACKAGE_ROOT / 'eldercare_delivery/navigation/executor.py').read_text()
    assert "Odometry, str(parameter('base_odom_topic'))" in source
    assert "str(parameter('localization_topic'))" in source
    assert 'self.receive_odometry(output)' in source
    assert 'TransformBroadcaster' not in source
    assert 'sendTransform' not in source
    interface = (PACKAGE_ROOT / 'launch/aimdk_interface.launch.py').read_text()
    assert 'eldercare_navigation_executor' not in interface


def test_reference_navigation_can_launch_without_platform_plumbing():
    launch = REFERENCE_LAUNCH_PATH.read_text(encoding='utf-8')
    assert "executable='eldercare_navigation_executor'" in launch
    assert "executable='eldercare_navigation_demo'" in launch
    for platform_node in (
        'ros_tcp_endpoint',
        'map_server',
        'navigation_odom_relay',
        'aimdk_velocity_bridge',
    ):
        assert platform_node not in launch


def test_navigation_consumes_unity_base_tf_without_second_authority():
    parameters = yaml.safe_load(PARAMS_PATH.read_text())
    assert parameters['local_costmap']['local_costmap']['ros__parameters']['global_frame'] == 'map'
    assert (
        parameters['global_costmap']['global_costmap']['ros__parameters']['global_frame'] == 'map'
    )
    launch = LAUNCH_PATH.read_text()
    assert 'static_transform_publisher' not in launch
    assert "executable='robot_state_publisher'" not in launch
    simulation = (LAUNCH_PATH.parent / 'simulation_navigation.launch.py').read_text()
    assert 'nav_base_link' not in simulation


def test_exported_eldercare_map_and_robot_start_are_consistent():
    manifest = json.loads((MAP_ROOT / 'eldercare.unity.json').read_text(encoding='utf-8'))
    metadata = yaml.safe_load((MAP_ROOT / 'eldercare.yaml').read_text(encoding='utf-8'))
    magic, width, height, maximum, pixels = read_pgm(MAP_ROOT / metadata['image'])

    assert manifest['scene'] == 'Assets/Scenes/ElderCareSimulation.unity'
    assert magic == b'P5'
    assert maximum == 255
    assert (width, height) == (manifest['width'], manifest['height'])
    assert len(pixels) == width * height
    assert set(pixels) == {0, 254}
    assert pixels.count(0) > width * height * 0.01
    assert pixels.count(254) > width * height * 0.50
    assert metadata['resolution'] == pytest.approx(manifest['resolution'])
    assert metadata['origin'][:2] == pytest.approx([manifest['originRosX'], manifest['originRosY']])
    assert manifest['robotPoseFound'] is True
    assert manifest['robotCellFree'] is True
    offset = manifest['robotImageRow'] * width + manifest['robotImageColumn']
    assert pixels[offset] == 254
    assert manifest['robotRosX'] == manifest['robotUnityZ']
    assert manifest['robotRosY'] == -manifest['robotUnityX']


def test_old_navmesh_velocity_controller_is_fully_replaced():
    # Route requests and staging belong to the external ROS executor.
    launch = LAUNCH_PATH.read_text(encoding='utf-8')
    assert "executable='eldercare_navigation_executor'" in launch
    assert "executable='aimdk_velocity_bridge'" in launch
    assert 'navmesh' not in launch.lower()


def test_velocity_smoother_allows_reverse_docking_corrections():
    parameters = yaml.safe_load(PARAMS_PATH.read_text())['velocity_smoother']['ros__parameters']
    assert parameters['min_velocity'][0] < 0.0 < parameters['max_velocity'][0]
    assert abs(parameters['min_velocity'][0]) <= 0.20
