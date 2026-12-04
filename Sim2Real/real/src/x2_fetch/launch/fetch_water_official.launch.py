"""Standalone AimDK SLAM/PNC + automatic table task + right-hand web grasp."""
from pathlib import Path
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            TimerAction, ExecuteProcess, RegisterEventHandler, EmitEvent)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from x2_fetch.official_map import load_binding
from x2_fetch.wake_launch import defaults as audio_defaults, process as audio_process


def _start(context):
    def value(k): return LaunchConfiguration(k).perform(context)
    def enabled(k): return value(k) == 'true'
    def vector(k): return [float(item.strip()) for item in value(k).split(',')]
    automatic = bool(value('startup_destination').strip())
    search_enabled=enabled('search_before_selection') and value('task_mode')=='fetch'
    if search_enabled and (not enabled('start_web') or not enabled('visual_approach')):
        raise ValueError('选瓶前搜索需要 start_web:=true 和 visual_approach:=true')
    scene = Path(value('scene_dir')).expanduser().resolve()
    manifest_path, points = scene/'official_map.json', scene/'points.yaml'
    if not manifest_path.is_file():
        raise ValueError(f'场景文件不存在：{manifest_path}。已有官方地图请先运行 official_slam.launch.py mode:=export map_name:=地图名称，导出并标点；无需重新建图。')
    manifest = load_binding(manifest_path, points)
    grasp_share = Path(get_package_share_directory('x2_grasp'))
    config = yaml.safe_load(Path(value('grasp_config')).expanduser().read_text())
    config['x2_grounding']['ros__parameters']['require_forced_bbox'] = True
    config['x2_grounding']['ros__parameters']['require_forced_frame'] = enabled('visual_approach')
    if enabled('low_cpu'):
        for name in ('x2_grounding', 'x2_rgbd_localizer'):
            config.setdefault(name, {}).setdefault('ros__parameters', {})['vision_gate_topic'] = '/x2_fetch/vision_enabled'
    config['x2_grasp_node']['ros__parameters'].update(grounding_retry_attempts=1, hold_after_grasp=True)
    with tempfile.NamedTemporaryFile(mode='w', prefix='x2_official_', suffix='.yaml', delete=False) as f:
        yaml.safe_dump(config, f, allow_unicode=True, sort_keys=False)
        grasp_config = f.name
    slam = Node(package='x2_fetch', executable='official_slam', output='screen', parameters=[dict(
        mode='localization', map_name=ParameterValue(str(manifest['map_name']), value_type=str),
        scene_dir=str(scene), start_editor=enabled('start_editor'), editor_port=int(value('editor_port')))])
    task = Node(package='x2_fetch', executable='fetch_node', output='screen', parameters=[dict(
        execute=enabled('execute'), navigation_backend='official', official_map_id=int(manifest['map_id']),
        official_manifest=str(manifest_path), points_file=str(points), text_topic=value('text_topic'),
        official_max_speed=float(value('official_max_speed')), official_target_radius=float(value('official_target_radius')),
        official_use_point_navigation=enabled('official_use_point_navigation'),
        official_return_max_speed=float(value('official_return_max_speed')),
        official_return_target_radius=float(value('official_return_target_radius')),
        target_vector_topic='/x2_rgbd_localizer/target_vector',
        grasp_ready_timeout=8.0,
        confirm_stopped=False, visual_approach=enabled('visual_approach'),
        approach_entry_distance=float(value('approach_entry_distance')),
        approach_step_limit=float(value('approach_step_limit')),
        approach_distance_limit=float(value('approach_distance_limit')),
        approach_timeout=float(value('approach_timeout')),
        approach_max_speed=float(value('approach_max_speed')),
        approach_backend=value('approach_backend'), approach_mc_speed=float(value('approach_mc_speed')),
        approach_mc_lateral_speed=float(value('approach_mc_lateral_speed')),
        approach_body_front=float(value('approach_body_front')),
        approach_target_clearance=float(value('approach_target_clearance')),
        approach_profile=value('approach_profile'), approach_grasp_config=grasp_config,
        search_before_selection=search_enabled,
        search_frame_wait_timeout=float(value('search_frame_wait_timeout')),
        search_frame_retries=int(value('search_frame_retries')),
        grasp_target_x_min=0.24, grasp_target_x_max=0.48,
        grasp_target_y_min=-0.60, grasp_target_y_max=-0.10,
        handover_enabled=enabled('handover_enabled'),
        handover_target_xyz=vector('handover_target_xyz'),
        handover_target_rpy=vector('handover_target_rpy'),
        handover_fixed_right_arm=vector('handover_fixed_right_arm'),
        handover_preserve_orientation=enabled('handover_preserve_orientation'),
        handover_pre_distance=float(value('handover_pre_distance')),
        handover_pre_lift=float(value('handover_pre_lift')),
        handover_orientation_weight=float(value('handover_orientation_weight')),
        handover_orientation_eps=float(value('handover_orientation_eps')),
        handover_position_tolerance=float(value('handover_position_tolerance')),
        handover_ik_backend=value('handover_ik_backend'),
        handover_extend_duration=float(value('handover_extend_duration')),
        handover_release_duration=float(value('handover_release_duration')),
        handover_retract_duration=float(value('handover_retract_duration')),
        handover_settle=float(value('handover_settle')),
        handover_dwell=float(value('handover_dwell')),
        handover_right_hold_position=float(value('handover_right_hold_position')),
        handover_left_position=float(value('handover_left_position')),
        navigation_timeout=float(value('navigation_timeout')), require_navigation_ready=enabled('execute'),
        bridge_required=False, listen_requires_localization=True, startup_greeting=not automatic,
        startup_destination=value('startup_destination').strip(),
        greeting_requires_localization=True,
        greeting_wait_for_asr=value('asr_backend') != 'external',
        greeting_raw_topic='/x2_fetch/raw_vad' if value('audio_source') == 'raw' else '',
        task_mode=value('task_mode'), target='bottle')])
    grasp = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(grasp_share/'launch/unified_grasp.launch.py')),
        launch_arguments=dict(config_file=grasp_config, execute=value('execute'), mode='grounding', arm_side='right',
            ik_backend='native', command_backend='native' if enabled('execute') else 'python',
            hold_after_grasp='true', skip_mode_switch='true', grasp_action='/x2_fetch/backend_grasp',
            stagger_nodes='true').items())
    actions = [slam, TimerAction(period=20., actions=[grasp]), TimerAction(period=32., actions=[task])]
    critical = [slam, task]
    if enabled('start_web'):
        web = ExecuteProcess(cmd=['/usr/bin/python3','-m','x2_fetch.camera_viewer','--config',grasp_config,
            '--port',value('web_port'),'--grasp-action','/x2_fetch/web_grasp']
            + (['--low-cpu'] if enabled('low_cpu') else []), output='both')
        critical.append(web)
        actions.append(TimerAction(period=34., actions=[web]))
    if not automatic and value('asr_backend') != 'external':
        model = Path(value('asr_model')).expanduser().resolve()
        if value('asr_backend') == 'vosk' and not (model/'am/final.mdl').is_file():
            raise ValueError('asr_backend:=vosk 需要 asr_model:=中文模型目录')
        raw = audio_process(value, '/x2_fetch/raw_vad', True, require_localization=True)
        if raw is not None:
            critical.append(raw)
            actions.append(TimerAction(period=38., actions=[raw]))
        params = dict(model_path=str(model), text_topic=value('text_topic'),
            audio_topic='/x2_fetch/raw_vad' if raw is not None else '/agent/process_audio_output',
            require_localization='true', backend=value('asr_backend'), credential_config=grasp_config,
            ark_model=value('ark_model'), stream_id=str(int(value('mic_stream_id'))))
        cmd = [value('asr_python'),'-m','x2_fetch.audio_asr','--ros-args']
        for k,v in params.items(): cmd.extend(['-p',f'{k}:={v}'])
        asr = ExecuteProcess(cmd=cmd, output='screen')
        critical.append(asr)
        actions.append(TimerAction(period=36., actions=[asr]))
    for process in critical:
        actions.append(RegisterEventHandler(OnProcessExit(target_action=process,
            on_exit=[EmitEvent(event=Shutdown(reason='官方取水关键进程退出'))])))
    return actions


def generate_launch_description():
    args = dict(scene_dir='', execute='false', task_mode='fetch', startup_destination='桌子', asr_backend='doubao', start_web='true', web_port='18880',
        visual_approach='true', approach_entry_distance='1.0', approach_step_limit='0.25',
        approach_distance_limit='0.8', approach_timeout='45.0', approach_max_speed='0.35',
        approach_profile='', approach_backend='rgbd_odom_mc', approach_mc_speed='0.30',
        approach_mc_lateral_speed='0.35',
        approach_body_front='0.15', approach_target_clearance='0.20',
        search_before_selection='true',
        search_frame_wait_timeout='5.0', search_frame_retries='3',
        official_max_speed='0.2', official_target_radius='0.25', navigation_timeout='180.0',
        official_use_point_navigation='true', official_return_max_speed='0.2', official_return_target_radius='0.25',
        start_editor='false', low_cpu='true', editor_port='8092', text_topic='/x2_fetch/asr_text', asr_model='',
        asr_python='/usr/bin/python3', ark_model='doubao-seed-2-1-lite-260915', mic_stream_id='-1',
        grasp_config=str(Path(get_package_share_directory('x2_grasp'))/'config/unified_grasp.yaml'),
        handover_enabled='true', handover_target_xyz='0.35,-0.20,0.30',
        handover_target_rpy='-1.5708,0.0,-1.5708', handover_preserve_orientation='false',
        handover_fixed_right_arm='-0.49367111,0.056,0.00311291,-1.47892964,-1.70824913,-0.08954677,-0.39089290',
        handover_pre_distance='0.10', handover_pre_lift='0.05',
        handover_orientation_weight='0.5', handover_orientation_eps='0.05', handover_position_tolerance='0.01',
        handover_ik_backend='auto', handover_extend_duration='3.5',
        handover_release_duration='1.0', handover_retract_duration='3.0',
        handover_settle='0.5', handover_dwell='1.0',
        handover_right_hold_position='0.10', handover_left_position='1.0')
    args.update(audio_defaults())
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v,
        **({'choices':['true','false']} if k in ('execute','start_web','start_editor','low_cpu','official_use_point_navigation','visual_approach','search_before_selection') else
           {'choices':['doubao','vosk','external']} if k=='asr_backend' else
           {'choices':['rgbd_odom_mc','calibrated_mc']} if k=='approach_backend' else
           {'choices':['fetch','navigation_only']} if k=='task_mode' else {}))
        for k,v in args.items()]+[OpaqueFunction(function=_start)])
