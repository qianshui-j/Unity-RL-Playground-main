"""Verify the consolidated interfaces and runtime in source and installed layouts."""

import importlib
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.serialization import deserialize_message, serialize_message
from rclpy.type_support import check_for_type_support
from rosidl_runtime_py.utilities import get_action, get_message
import pytest

from eldercare_delivery.action import NavigateRoute
from eldercare_delivery.msg import NavigationCancel, NavigationGoal, NavigationStatus


PACKAGE = Path(__file__).resolve().parents[1]
RETIRED = ('eldercare_navigation_msgs', 'unity_nav2_bringup')


def test_ros_ui_bridge_is_absent_from_source_and_installation():
    prefix = Path(get_package_prefix('eldercare_delivery'))
    share = Path(get_package_share_directory('eldercare_delivery'))
    assert not (prefix / 'lib/eldercare_delivery/ui_bridge').exists()
    assert not (share / 'launch/ui.launch.py').exists()
    assert not (PACKAGE / 'eldercare_delivery/operator/ui_bridge.py').exists()
    assert importlib.util.find_spec('eldercare_delivery.operator.ui_bridge') is None


@pytest.mark.parametrize('result,expected_status', [(None, 0), (7, 7), (130, 130)])
def test_entry_template_preserves_main_return_status(tmp_path, result, expected_status):
    entry = tmp_path / 'entry'
    entry.write_text(
        (PACKAGE / 'scripts/entry_point.py.in').read_text().replace('@ENTRY_MODULE@', 'fixture')
    )
    command = (
        'import runpy, sys, types\n'
        "module = types.ModuleType('fixture')\n"
        f'module.main = lambda: {result!r}\n'
        "sys.modules['fixture'] = module\n"
        f'runpy.run_path({str(entry)!r}, run_name="__main__")\n'
    )
    assert (
        subprocess.run([sys.executable, '-c', command], check=False).returncode == expected_status
    )


def test_workspace_has_exactly_the_three_reviewed_ros_packages():
    names = {
        ET.parse(path).getroot().findtext('name') for path in PACKAGE.parent.glob('*/package.xml')
    }
    assert names == {'aimdk_msgs', 'x2_grasp', 'eldercare_delivery'}
    for name in RETIRED:
        assert not (PACKAGE.parent / name).exists()
        assert not (Path(get_package_prefix('eldercare_delivery')).parent / name).exists()


@pytest.mark.parametrize('message_type', [NavigationGoal, NavigationCancel, NavigationStatus])
def test_navigation_messages_resolve_and_round_trip_with_new_type_support(message_type):
    assert get_message('eldercare_delivery/msg/' + message_type.__name__) is message_type
    check_for_type_support(message_type)
    message = message_type(request_id=123)
    assert deserialize_message(serialize_message(message), message_type) == message


def test_navigation_action_resolves_and_preserves_route_contract():
    assert get_action('eldercare_delivery/action/NavigateRoute') is NavigateRoute
    check_for_type_support(NavigateRoute)
    goal = NavigateRoute.Goal(target_indices=[0, 2, 3], return_home=True)
    assert deserialize_message(serialize_message(goal), NavigateRoute.Goal) == goal
    assert NavigationGoal.GRASP_ADJUST == 5
    assert NavigationStatus.FAILED == 5


@pytest.mark.parametrize(
    'executable,module',
    [
        ('grasp_runtime', 'runtime.supervisor'),
        ('grasp_adapter', 'workflow.grasp_adapter'),
        ('local_vision', 'perception.local_vision'),
        ('delivery_coordinator', 'operator.coordinator'),
        ('player', 'runtime.player'),
        ('player_ready', 'runtime.player_ready'),
        ('eldercare_navigation_executor', 'navigation.executor'),
        ('eldercare_navigation_demo', 'navigation.demo'),
        ('aimdk_velocity_bridge', 'navigation.velocity_bridge'),
        ('localization_initializer', 'navigation.localization_initializer'),
        ('navigation_startup_gate', 'navigation.startup_gate'),
        ('wasd_teleop', 'navigation.teleop'),
        ('upper_body_teleop', 'workflow.upper_body_teleop'),
    ],
)
def test_installed_entry_points_resolve_to_existing_package_modules(executable, module):
    prefix = Path(get_package_prefix('eldercare_delivery'))
    entry = prefix / 'lib/eldercare_delivery' / executable
    assert os.access(entry, os.X_OK)
    assert 'from eldercare_delivery.' + module + ' import main' in entry.read_text()
    assert callable(importlib.import_module('eldercare_delivery.' + module).main)


def test_installed_navigation_assets_match_their_source_bytes():
    share = Path(get_package_share_directory('eldercare_delivery'))
    paths = list((PACKAGE / 'maps').rglob('*'))
    paths += list((PACKAGE / 'rviz').rglob('*'))
    paths += [PACKAGE / 'config/navigation/nav2.yaml']
    for source in paths:
        if source.is_file():
            assert (share / source.relative_to(PACKAGE)).read_bytes() == source.read_bytes()
