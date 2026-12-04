"""Validate guided defaults and controller/BT compatibility without starting nodes."""
from pathlib import Path

import pytest
import yaml

pytest.importorskip("launch_ros")
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from x2_fetch.navigation_profile import guided_profile, validate_controller_tree


def test_guided_navigation_defaults_are_reused():
    declarations, names = guided_profile()
    context = LaunchContext()
    for name in names:
        declarations[name].execute(context)
    assert context.launch_configurations["min_forward_speed"] == "0.0"
    assert context.launch_configurations["max_forward_speed"] == "1.00"
    assert context.launch_configurations["max_angular_speed"] == "0.90"
    assert context.launch_configurations["terminal_speed_activation_distance"] == "3.60"
    assert "nav2_params_robot25_mppi.yaml" in context.launch_configurations["nav2_params"]
    validate_controller_tree(context.launch_configurations["nav2_params"],
                             context.launch_configurations["default_nav_to_pose_bt_xml"])


def test_old_rpp_profile_cannot_silently_use_mppi_tree(tmp_path):
    params = tmp_path / "rpp.yaml"
    params.write_text(yaml.safe_dump({"controller_server": {"ros__parameters": {
        "controller_plugins": ["FollowPath"], "goal_checker_plugins": ["goal_checker"]}}}))
    tree = Path(get_package_share_directory("my_nav2_pointcloud_pkg")) / "behavior_trees/navigate_to_pose_x2_mppi.xml"
    with pytest.raises(RuntimeError, match="FollowPathMPPI"):
        validate_controller_tree(params, tree)


def test_missing_goal_checker_is_rejected(tmp_path):
    params = tmp_path / "params.yaml"
    params.write_text(yaml.safe_dump({"controller_server": {"ros__parameters": {
        "controller_plugins": ["FollowPathMPPI"], "goal_checker_plugins": ["other"]}}}))
    tree = tmp_path / "tree.xml"
    tree.write_text('<root><FollowPath controller_id="FollowPathMPPI" goal_checker_id="terminal_goal_checker"/></root>')
    with pytest.raises(RuntimeError, match="terminal_goal_checker"):
        validate_controller_tree(params, tree)


@pytest.mark.parametrize("execute", [False, True])
@pytest.mark.parametrize("asr_backend", ["external", "doubao"])
@pytest.mark.parametrize("start_nav2", [False, True])
def test_fetch_uses_guided_runtime_and_its_single_bridge(tmp_path, monkeypatch, execute, asr_backend, start_nav2):
    import importlib.util
    import sys
    from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, ExecuteProcess, TimerAction
    from launch.utilities import perform_substitutions
    from launch_ros.actions import Node, SetRemap
    from launch_ros.utilities import evaluate_parameters
    launch_path = Path(__file__).resolve().parents[1] / "launch/fetch_water.launch.py"
    spec = importlib.util.spec_from_file_location("fetch_launch_contract", launch_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    source_root = launch_path.parents[2]
    monkeypatch.setattr(module, "get_package_share_directory", lambda name:
                        str(source_root / name) if name in ("x2_fetch", "x2_grasp")
                        else get_package_share_directory(name))
    context = LaunchContext()
    config = tmp_path / "grasp.yaml"
    config.write_text(yaml.safe_dump({"x2_grounding": {"ros__parameters": {}},
                                      "x2_grasp_node": {"ros__parameters": {}}}))
    scene = tmp_path / "map.yaml"
    scene.write_text("{}")
    points = tmp_path / "points.yaml"
    points.write_text("frame_id: map\nwaypoints: []\nroute: [{wait: 0}]\n")
    context.launch_configurations.update({
        "execute": str(execute).lower(), "grasp_config": str(config),
        "start_nav2": str(start_nav2).lower(),
        "map_yaml": str(scene), "localization_params": str(scene),
        "points_file": str(points), "asr_backend": asr_backend, "raw_python": sys.executable,
        "navigation_timeout": "123.0"})
    description = module.generate_launch_description()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):action.execute(context)
    if execute and not start_nav2:
        with pytest.raises(RuntimeError, match="start_nav2:=true"):
            module._launch(context)
        return
    actions = module._launch(context)
    task, = [node for timer in actions if isinstance(timer, TimerAction)
             for node in timer.actions
             if isinstance(node, Node) and node.node_executable == "fetch_node"]
    params, = evaluate_parameters(context, task._Node__parameters)
    assert params["startup_greeting"] and params["greeting_requires_localization"]
    assert params["listen_requires_localization"]
    assert params["require_navigation_ready"] == execute
    assert params["greeting_wait_for_asr"] == (asr_backend != "external")
    assert params["navigation_timeout"] == 123.0
    assert params["navigation_backend"] == "nav2" and params["task_mode"] == "fetch"
    if asr_backend == "doubao":
        commands = [" ".join(perform_substitutions(context, arg) for arg in process.cmd)
                    for timer in actions if isinstance(timer, TimerAction)
                    for process in timer.actions
                    if isinstance(process, ExecuteProcess) and not isinstance(process, Node)]
        for audio_module in ("x2_fetch.raw_wake", "x2_fetch.audio_asr"):
            command, = [cmd for cmd in commands if audio_module in cmd]
            assert "require_localization:=true" in command
    group, = [a for a in actions if isinstance(a, GroupAction)]
    children = group.get_sub_entities()
    remap, = [a for a in children if isinstance(a, SetRemap)]
    remap.execute(context)
    assert context.launch_configurations["ros_remaps"] == [
        ("cmd_vel_to_aima_velocity:/navigation/motion_allowed", "/x2_fetch/motion_allowed")]
    navigation, = [a for a in children if isinstance(a, IncludeLaunchDescription)]
    forwarded = dict(navigation.launch_arguments)
    assert forwarded["start_cmd_bridge"] == str(execute).lower()
    assert forwarded["start_nav2"] == str(start_nav2).lower()
    assert forwarded["map"] == str(scene)
    assert forwarded["min_forward_speed"] == "0.0"
    assert forwarded["terminal_speed_activation_distance"] == "3.60"
    assert forwarded["nav2_params"].endswith("nav2_params_robot25_mppi.yaml")
    assert points.read_text() == "frame_id: map\nwaypoints: []\nroute: [{wait: 0}]\n"

    # Exercise a real asynchronous launch callback after the containing group
    # has returned. Constructing descriptions alone misses scope-pop failures.
    # Replace only the included runtime: no sensors, processes or robot nodes.
    from launch import LaunchDescription, LaunchService
    from launch.actions import OpaqueFunction, EmitEvent
    from launch.events import Shutdown
    from launch.substitutions import LaunchConfiguration
    observed = []
    def late_callback(ctx):
        observed.append((LaunchConfiguration("start_nav2").perform(ctx),
                         LaunchConfiguration("start_cmd_bridge").perform(ctx)))
    fake_runtime = LaunchDescription([
        TimerAction(period=0.02, actions=[OpaqueFunction(function=late_callback)])])
    monkeypatch.setattr(navigation.launch_description_source, "get_launch_description",
                        lambda ctx: fake_runtime)
    service = LaunchService()
    service.context.launch_configurations.update(context.launch_configurations)
    service.include_launch_description(LaunchDescription([
        group, TimerAction(period=0.10, actions=[EmitEvent(event=Shutdown(reason="test done"))])]))
    assert service.run() == 0
    assert observed == [(str(start_nav2).lower(), str(execute).lower())]
