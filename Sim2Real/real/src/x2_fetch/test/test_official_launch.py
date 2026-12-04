import importlib.util
import json
from pathlib import Path

import pytest
import yaml
pytest.importorskip('launch_ros')
from launch import LaunchContext
from launch.utilities import perform_substitutions
from launch.actions import DeclareLaunchArgument, GroupAction, TimerAction, ExecuteProcess
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters


@pytest.mark.parametrize("automatic", [True, False])
@pytest.mark.parametrize("map_name", ["test", "301"])
def test_official_fetch_has_only_official_runtime_dependencies(tmp_path,monkeypatch,map_name,automatic):
    path=Path(__file__).resolve().parents[1]/'launch/fetch_water_official.launch.py'
    spec=importlib.util.spec_from_file_location('official_fetch_launch_contract',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    def share(name):
        assert name in ('x2_fetch','x2_grasp'), 'Unexpected navigation package dependency'
        return str(path.parents[2]/name)
    monkeypatch.setattr(module,'get_package_share_directory',share)
    config=tmp_path/'grasp.yaml'
    config.write_text(yaml.safe_dump({'x2_grounding':{'ros__parameters':{}},'x2_grasp_node':{'ros__parameters':{}}}))
    manifest=tmp_path/'official_map.json'
    manifest.write_text(json.dumps(dict(backend='aimdk',map_id=42,map_name=map_name,map_sha256='a')))
    points=tmp_path/'points.yaml'
    points.write_text('frame_id: map\nofficial_map_id: 42\nofficial_map_sha256: a\nwaypoints: []\nroute: [{wait: 0}]\n')
    ctx=LaunchContext()
    ctx.launch_configurations.update(scene_dir=str(tmp_path),execute='true',
        grasp_config=str(config),asr_backend='doubao')
    if not automatic:ctx.launch_configurations['startup_destination']=''
    for action in module.generate_launch_description().entities:
        if isinstance(action,DeclareLaunchArgument):action.execute(ctx)
    actions=module._start(ctx)
    assert not any(isinstance(action,GroupAction) for action in actions)
    nodes=[a for a in actions if isinstance(a,Node)]
    assert len(nodes)==1
    assert nodes[0].node_executable=='official_slam'

    parameters=evaluate_parameters(ctx,nodes[0]._Node__parameters)
    assert parameters[0]['map_name']==map_name
    delayed=[item for a in actions if isinstance(a,TimerAction) for item in a.actions]
    task=next(a for a in delayed if isinstance(a,Node) and a.node_executable=='fetch_node')
    settings=evaluate_parameters(ctx,task._Node__parameters)[0]
    assert settings['startup_destination']==('桌子' if automatic else '')
    assert settings['startup_greeting']==(not automatic)
    commands=[' '.join(perform_substitutions(ctx,part) for part in a.cmd) for a in delayed
              if isinstance(a,ExecuteProcess) and not isinstance(a,Node)]
    assert any('audio_asr' in cmd for cmd in commands)==(not automatic)
    if automatic:
        assert not any('raw_audio' in cmd or 'wake_audio' in cmd for cmd in commands)


def test_standalone_slam_numeric_map_name_remains_string():
    path=Path(__file__).resolve().parents[1]/'launch/official_slam.launch.py'
    spec=importlib.util.spec_from_file_location('official_slam_numeric_launch',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    ctx=LaunchContext()
    ctx.launch_configurations.update(map_name='301',mode='export')
    for action in module.generate_launch_description().entities:
        if isinstance(action,DeclareLaunchArgument):action.execute(ctx)
    node=module._start(ctx)[0]
    assert evaluate_parameters(ctx,node._Node__parameters)[0]['map_name']=='301'
