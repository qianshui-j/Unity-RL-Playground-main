"""Verify launch wiring with ROS action doubles, without starting any processes."""

import importlib.util
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

from x2_grasp.local_calibration import create_calibration, load_calibration


@pytest.fixture
def launch_module(monkeypatch, tmp_path):
    class Configuration:
        def __init__(self, name):
            self.name = name

        def perform(self, context):
            return context[self.name]

    package_root = Path(__file__).resolve().parents[1]
    exports = {
        "launch": {"LaunchDescription": lambda actions: actions},
        "launch.actions": {
            "DeclareLaunchArgument": lambda name, **kwargs: SimpleNamespace(name=name, **kwargs),
            "OpaqueFunction": lambda **kwargs: SimpleNamespace(**kwargs),
            "TimerAction": lambda **kwargs: SimpleNamespace(**kwargs),
        },
        "launch.conditions": {"IfCondition": lambda expression: expression},
        "launch.substitutions": {
            "LaunchConfiguration": Configuration,
            "PythonExpression": lambda expression: expression,
        },
        "ament_index_python": {},
        "ament_index_python.packages": {
            "get_package_prefix": lambda name: str(tmp_path),
            "get_package_share_directory": lambda name: str(package_root),
        },
        "launch_ros": {},
        "launch_ros.actions": {"Node": Mock(side_effect=lambda **kwargs: SimpleNamespace(**kwargs))},
        "launch_ros.parameter_descriptions": {
            "ParameterValue": lambda value, **kwargs: SimpleNamespace(value=value, **kwargs),
        },
    }
    for name, attributes in exports.items():
        module = ModuleType(name)
        module.__dict__.update(attributes)
        monkeypatch.setitem(sys.modules, name, module)
    spec = importlib.util.spec_from_file_location(
        "calibration_launch_under_test", package_root / "launch/unified_grasp.launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_selected_profile_reaches_all_nodes_and_execute_remains_launch_controlled(
    launch_module, tmp_path
):
    profile = tmp_path / "local profile.yaml"
    create_calibration(profile, grasp_plane_z=0.21)
    config = load_calibration(profile)
    config["/**"]["ros__parameters"]["target_descriptions"][2] = "本机测试瓶"
    config["x2_grasp_node"]["ros__parameters"]["execute"] = True
    profile.write_text(yaml.safe_dump(config), encoding="utf-8")
    publisher = tmp_path / "lib/x2_grasp/x2_command_publisher"
    publisher.parent.mkdir(parents=True)
    publisher.touch()

    actions = launch_module._launch_nodes({"config_file": str(profile), "stagger_nodes": "false"})
    nodes = {action.name: action for action in actions}
    for name in ("x2_rgbd_localizer", "x2_grounding", "x2_apriltag_detector", "x2_command_publisher"):
        assert nodes[name].parameters == [str(profile.resolve())]
    grasp = nodes["x2_grasp_node"].parameters[0]
    assert grasp["grasp_plane_z"] == 0.21
    assert grasp["target_descriptions"][2] == "本机测试瓶"
    assert grasp["execute"].value.name == "execute"
    assert grasp["execute"].value_type is bool
    assert grasp["skip_mode_switch"].value.name == "skip_mode_switch"
    assert grasp["action_name"].name == "grasp_action"
    declared = {
        action.name: action
        for action in launch_module.generate_launch_description()
        if hasattr(action, "name")
    }
    assert declared["execute"].default_value == "false"
    assert Path(declared["config_file"].default_value).name == "unified_grasp.yaml"


def test_invalid_profile_fails_before_nodes_are_created(launch_module, tmp_path):
    profile = tmp_path / "invalid.yaml"
    profile.write_text("x2_grasp_node: {}\n", encoding="utf-8")
    with pytest.raises(ValueError):
        launch_module._launch_nodes({"config_file": str(profile)})
    launch_module.Node.assert_not_called()


def test_staggered_nodes_start_command_server_before_grasp(launch_module, tmp_path):
    profile = create_calibration(tmp_path / "local.yaml")
    publisher = tmp_path / "lib/x2_grasp/x2_command_publisher"
    publisher.parent.mkdir(parents=True)
    publisher.touch()
    actions = launch_module._launch_nodes({"config_file": str(profile), "stagger_nodes": "true"})
    timers = [action for action in actions if hasattr(action, "period")]
    assert [timer.period for timer in timers] == [2.0, 4.0, 6.0, 8.0, 10.0]
    assert timers[0].actions[0].name == "x2_command_publisher"
    assert timers[-1].actions[0].name == "x2_grasp_node"
    assert timers[-1].actions[0].parameters[0]["grasp_plane_z"] == load_calibration(profile)["x2_grasp_node"]["ros__parameters"]["grasp_plane_z"]


def test_preview_disables_native_publisher(launch_module, tmp_path):
    profile = create_calibration(tmp_path / "local.yaml")
    publisher = tmp_path / "lib/x2_grasp/x2_command_publisher"
    publisher.parent.mkdir(parents=True)
    publisher.touch()
    actions = launch_module._launch_nodes({"config_file": str(profile), "stagger_nodes": "false"})
    command = next(action for action in actions if getattr(action, "executable", "") == "x2_command_publisher")
    for execute, backend, expected in [("false", "native", False), ("false", "auto", False),
                                       ("true", "native", True), ("true", "python", False)]:
        context = {"execute": execute, "command_backend": backend}
        expression = "".join(part.perform(context) if hasattr(part, "perform") else part
                             for part in command.condition)
        assert eval(expression, {"__builtins__": {}}, {}) is expected


def test_301_workflow_forwards_selected_profile_and_keeps_grasp_handoff(
    launch_module, monkeypatch, tmp_path
):
    action_module = sys.modules["launch.actions"]
    for name in ("IncludeLaunchDescription", "RegisterEventHandler", "EmitEvent"):
        monkeypatch.setattr(action_module, name, lambda *args, **kwargs: SimpleNamespace(**kwargs), raising=False)
    exports = {
        "launch.event_handlers": {"OnProcessExit": lambda **kwargs: SimpleNamespace(**kwargs)},
        "launch.events": {"Shutdown": lambda **kwargs: SimpleNamespace(**kwargs)},
        "launch.launch_description_sources": {
            "PythonLaunchDescriptionSource": lambda path: SimpleNamespace(path=path),
        },
    }
    for name, attributes in exports.items():
        module = ModuleType(name)
        module.__dict__.update(attributes)
        monkeypatch.setitem(sys.modules, name, module)
    package_root = Path(__file__).resolve().parents[1]
    descriptions = {}
    for name in ("grasp_then_navigate_301", "grasp_then_navigate"):
        spec = importlib.util.spec_from_file_location(name, package_root / "launch" / f"{name}.launch.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        descriptions[name] = module.generate_launch_description()

    preset = descriptions["grasp_then_navigate_301"]
    context = {action.name: action.default_value for action in preset if hasattr(action, "default_value")}
    profile = create_calibration(tmp_path / "selected profile.yaml", grasp_plane_z=0.21)
    context["config_file"] = str(profile)
    assert (context["map_name"], context["task_name"], context["site_name"]) == ("301", "test", "2")
    assert (context["execute"], context["retreat_duration"], context["retreat_speed"]) == ("false", "3.0", "0.8")
    assert context["start_stage"] == "grasp"
    included = dict(next(action for action in preset if hasattr(action, "launch_arguments")).launch_arguments)
    assert included["config_file"].perform(context) == str(profile)
    assert included["destination_source"] == "task_site"
    assert included["site_name"].perform(context) == "2"
    context["site_name"] = "1"
    assert included["site_name"].perform(context) == "1"
    context["site_name"] = "2"
    assert included["start_stage"].perform(context) == "grasp"

    workflow = descriptions["grasp_then_navigate"]
    grasp_arguments = dict(next(action for action in workflow if hasattr(action, "launch_arguments")).launch_arguments)
    assert grasp_arguments["config_file"].perform(context) == str(profile)
    assert grasp_arguments["skip_mode_switch"] == "true"
    assert grasp_arguments["stagger_nodes"] == "true"
    assert grasp_arguments["grasp_action"] == "/x2_grasp/navigation_grasp"
    sequence = next(action for action in workflow if hasattr(action, "period")).actions[0]
    assert sequence.executable == "grasp_navigation_node"
    assert sequence.parameters[0]["grasp_action"] == grasp_arguments["grasp_action"]
    assert sequence.parameters[0]["start_stage"].value.name == "start_stage"
    grasp_include = next(action for action in workflow if hasattr(action, "launch_arguments"))
    timer = next(action for action in workflow if hasattr(action, "period"))
    for stage, should_grasp, delay in (("grasp", True, 12.0), ("navigation", False, 0.0)):
        context["start_stage"] = stage
        expression = "".join(part.perform(context) if hasattr(part, "perform") else part
                             for part in grasp_include.condition)
        assert eval(expression, {"__builtins__": {}}, {}) is should_grasp
        expression = "".join(part.perform(context) if hasattr(part, "perform") else part
                             for part in timer.period)
        assert eval(expression, {"__builtins__": {}}, {}) == delay
    nodes = launch_module._launch_nodes({"config_file": str(profile), "stagger_nodes": "false"})
    grasp = next(action for action in nodes if getattr(action, "executable", "") == "grasp_node")
    assert grasp.parameters[0]["grasp_plane_z"] == 0.21
