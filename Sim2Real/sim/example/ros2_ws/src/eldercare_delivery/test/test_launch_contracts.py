"""Check launch topology and Ready gating without starting external processes."""

import importlib.util
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace

import pytest


PACKAGE = Path(__file__).resolve().parents[1]
SOURCE = PACKAGE.parent


class Action:
    def __init__(self, *args, **kwargs):
        self.args = args
        self.options = kwargs

    def perform(self, context):
        return context[self.args[0]]


class Description:
    def __init__(self, actions):
        self.actions = actions


@pytest.fixture
def launch_api(monkeypatch):
    modules = {}

    def module(name, **members):
        result = ModuleType(name)
        result.__dict__.update(members)
        modules[name] = result
        monkeypatch.setitem(sys.modules, name, result)

    module('launch', LaunchDescription=Description)
    module(
        'launch.actions',
        DeclareLaunchArgument=Action,
        EmitEvent=Action,
        ExecuteProcess=Action,
        IncludeLaunchDescription=Action,
        RegisterEventHandler=Action,
        OpaqueFunction=Action,
        GroupAction=Action,
    )
    module('launch.event_handlers', OnProcessExit=Action)
    module('launch.events', Shutdown=Action)
    module('launch.substitutions', LaunchConfiguration=Action, PythonExpression=Action)
    module('launch.conditions', IfCondition=Action)
    module('launch.launch_description_sources', PythonLaunchDescriptionSource=Action)
    module('launch_ros', actions=ModuleType('launch_ros.actions'))
    module('launch_ros.actions', Node=Action, SetParameter=Action)
    module('launch_ros.parameter_descriptions', ParameterValue=Action)
    module('ament_index_python', packages=ModuleType('ament_index_python.packages'))

    def package_share(name):
        package = SOURCE / name
        assert (package / 'package.xml').is_file(), f'Unknown ROS package: {name}'
        return str(package)

    module('ament_index_python.packages', get_package_share_directory=package_share)
    return modules


def load(name):
    filename = PACKAGE / 'launch' / (name + '.launch.py')
    spec = importlib.util.spec_from_file_location('delivery_launch_' + name, filename)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result.generate_launch_description()


def test_failed_ready_gate_never_starts_the_ui(launch_api):
    actions = load('delivery').actions
    handler = next(
        action.args[0] for action in actions if action.args and isinstance(action.args[0], Action)
    )
    ready = handler.options['target_action']
    assert ready in actions
    assert ready.options['cmd'][:4] == ['ros2', 'run', 'eldercare_delivery', 'player_ready']
    assert not any(
        action.options.get('cmd', [])[:4]
        == ['ros2', 'run', 'eldercare_delivery', 'delivery_coordinator']
        for action in actions
    )
    failure = handler.options['on_exit'](SimpleNamespace(returncode=1), None)
    assert len(failure) == 1
    assert 'event' in failure[0].options
    bridge = handler.options['on_exit'](SimpleNamespace(returncode=0), None)
    assert len(bridge) == 1
    assert bridge[0].options['cmd'][:4] == [
        'ros2',
        'run',
        'eldercare_delivery',
        'delivery_coordinator',
    ]


def test_platform_explicitly_disables_both_legacy_reference_nodes(launch_api):
    actions = load('platform').actions
    include = next(action for action in actions if 'launch_arguments' in action.options)
    arguments = dict(include.options['launch_arguments'])
    assert arguments['reference_navigation'] == 'false'
    assert arguments['map'].args == ('map',)


def test_navigation_launches_only_one_executor_with_ordered_profiles(launch_api):
    actions = load('navigation').actions
    assert len(actions) == 1
    assert actions[0].options['executable'] == 'eldercare_navigation_executor'
    assert actions[0].options['parameters'] == [
        str(PACKAGE / 'config/navigation/baseline.yaml'),
        str(PACKAGE / 'config/navigation/override.yaml'),
    ]


def test_grasp_forwards_worker_and_execute_to_the_supervisor(launch_api):
    actions = load('grasp').actions
    start = next(action.options['function'] for action in actions if 'function' in action.options)
    process = start(
        {
            'worker_python': '/detector/python',
            'worker_port': '8775',
            'execute': 'true',
            'reuse_worker': 'false',
        }
    )[0]
    command = process.options['cmd']
    assert command[:3] == [sys.executable, '-m', 'eldercare_delivery.runtime.supervisor']
    assert process.options['sigterm_timeout'] == '12'
    assert command[3] == '--worker-python'
    assert command[4] == '/detector/python'
    assert command[command.index('--port') + 1] == '8775'
    assert command[-1] == 'execute:=true'
    assert '--reuse-worker' not in command
    reuse = start(
        {
            'worker_python': '/detector/python',
            'worker_port': '8775',
            'execute': 'false',
            'reuse_worker': 'true',
        }
    )[0].options['cmd']
    assert '--reuse-worker' in reuse
    assert reuse[-1] == 'execute:=false'


def test_services_include_each_production_layer_once_and_keep_startup_probes(launch_api):
    description = load('services')
    includes = [action for action in description.actions if 'launch_arguments' in action.options]
    names = [Path(action.args[0].args[0]).name for action in includes]
    assert names == ['platform.launch.py', 'grasp.launch.py', 'navigation.launch.py']
    handler = next(
        action.args[0]
        for action in description.actions
        if action.args
        and isinstance(action.args[0], Action)
        and 'on_exit' in action.args[0].options
    )
    assert handler.options['on_exit'](SimpleNamespace(returncode=0), None) == []
    failed = handler.options['on_exit'](SimpleNamespace(returncode=1), None)
    assert len(failed) == 1 and 'event' in failed[0].options


def test_every_grasp_provider_receives_the_same_sdk_catalog(launch_api):
    actions = load('grasp_nodes').actions
    group = next(action for action in actions if action.args and isinstance(action.args[0], list))
    nodes = [
        action
        for action in actions + group.args[0]
        if action.options.get('executable') in ('local_vision', 'grounding_node', 'grasp_adapter')
    ]
    assert {node.options['executable'] for node in nodes} == {
        'local_vision',
        'grounding_node',
        'grasp_adapter',
    }
    for node in nodes:
        profile_parameters = [
            value.args[0] for value in node.options['parameters'] if isinstance(value, Action)
        ]
        assert profile_parameters == ['grasp_baseline_file', 'grasp_override_file']
    common_executables = [
        action.options['executable']
        for action in group.args[0]
        if 'executable' in action.options and 'condition' not in action.options
    ]
    assert common_executables == ['rgbd_localizer', 'grasp_adapter', 'x2_command_publisher']
    adapter = next(node for node in nodes if node.options['executable'] == 'grasp_adapter')
    assert adapter.options['package'] == 'eldercare_delivery'
    assert adapter.options['name'] == 'x2_grasp_node'
