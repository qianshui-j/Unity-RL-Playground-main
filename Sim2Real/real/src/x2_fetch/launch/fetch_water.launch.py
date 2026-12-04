"""Localize -> greet/listen -> named point -> web grasp -> A-point release."""
from pathlib import Path
import tempfile
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription,
                            ExecuteProcess, TimerAction, RegisterEventHandler, EmitEvent, LogInfo,
                            GroupAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from x2_fetch.navigation_profile import guided_profile, validate_controller_tree
from x2_fetch.wake_launch import defaults as wake_defaults, process as wake_process


def _launch(context):
    def value(k):
        return LaunchConfiguration(k).perform(context)
    def enabled(k):
        return value(k).lower() == "true"
    def vector(k):
        return [float(item.strip()) for item in value(k).split(",")]
    def required_file(k):
        path = Path(value(k)).expanduser()
        if not path.is_file():
            raise RuntimeError(f"{k} 必须指向当前场景的配置文件：{path}")
        return str(path.resolve())

    execute = enabled("execute")
    official = value("navigation_backend") == "official"
    official_map_id = 0
    start_nav2 = enabled("start_nav2")
    navigation_only = value("task_mode") == "navigation_only"
    grasp_share = Path(get_package_share_directory("x2_grasp"))
    fetch_share = Path(get_package_share_directory("x2_fetch"))
    nav_share = Path(get_package_share_directory("my_nav2_pointcloud_pkg"))
    config = required_file("grasp_config")
    # Task-only overlay preserves the original field calibration and grasp demo.
    with Path(config).open(encoding="utf-8") as stream:
        calibration = yaml.safe_load(stream)
    calibration["x2_grounding"]["ros__parameters"]["require_forced_bbox"] = True
    calibration["x2_grasp_node"]["ros__parameters"]["grounding_retry_attempts"] = 1
    calibration["x2_grasp_node"]["ros__parameters"]["hold_after_grasp"] = True
    with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml", prefix="x2_fetch_", delete=False,
                                     encoding="utf-8") as stream:
        yaml.safe_dump(calibration, stream, allow_unicode=True, sort_keys=False)
        config = stream.name
    points = Path(value("points_file")).expanduser().resolve()
    if official:
        from x2_fetch.official_map import load_binding
        manifest_path = required_file("official_manifest")
        manifest = load_binding(manifest_path, points)
        official_map_id = manifest['map_id']
    if not points.exists():
        points.parent.mkdir(parents=True, exist_ok=True)
        # An empty editor-compatible document, never a fabricated kitchen pose.
        with points.open("x", encoding="utf-8") as stream:
            stream.write((fetch_share / "config/fetch_points.yaml").read_text(encoding="utf-8"))
    if execute and not enabled("start_navigation"):
        raise RuntimeError("execute:=true 需要 start_navigation:=true，由此入口统一管理导航和速度门控")
    if execute and not start_nav2 and not official:
        raise RuntimeError("execute:=true 需要 start_nav2:=true")
    bt = value("navigation_behavior_tree")
    actions = []
    if official:
        slam = Node(package="x2_fetch", executable="official_slam", output="screen", parameters=[{
            "mode": "localization", "map_name": ParameterValue(str(manifest['map_name']), value_type=str),
            "scene_dir": str(Path(manifest_path).parent), "start_editor": False}])
        actions.extend([slam, RegisterEventHandler(OnProcessExit(target_action=slam,
            on_exit=[EmitEvent(event=Shutdown(reason="官方 SLAM 接入进程退出"))]))])
    elif enabled("start_navigation"):
        _, navigation_names = guided_profile()
        owned = {"robot_workspace", "map", "localization_params", "start_nav2", "start_cmd_bridge"}
        navigation_args = {k: value(k) for k in navigation_names if k not in owned}
        navigation_args.update({k: required_file(k) for k in ("localization_params", "nav2_params")})
        for tree in (bt, value("default_nav_to_pose_bt_xml"), value("default_nav_through_poses_bt_xml")):
            validate_controller_tree(navigation_args["nav2_params"], tree)
        navigation_args.update(map=required_file("map_yaml"), robot_workspace=value("navigation_workspace"),
                               start_nav2=str(start_nav2).lower(), start_cmd_bridge=str(execute).lower())
        navigation = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav_share / "launch/localization_navigation.launch.py")),
            launch_arguments=navigation_args.items())
        # Start exactly the same bridge as guided navigation. Only that node's
        # permit input is remapped: the fetch heartbeat combines localization
        # permission with outbound/returning phases, and stays false for grasp.
        # Navigation's TimerAction/lifecycle callbacks resolve launch arguments
        # after this group returns. Keep those arguments in the parent context.
        # The remap is already restricted to the bridge by its node-name prefix.
        actions.append(GroupAction(scoped=False, actions=[
            SetRemap(src="cmd_vel_to_aima_velocity:/navigation/motion_allowed",
                     dst="/x2_fetch/motion_allowed"),
            navigation,
        ]))
        actions.append(Node(package="x2_fetch", executable="robot_marker", output="screen",
                            parameters=[{"nav2_params": navigation_args["nav2_params"]}]))
        if execute:
            actions.append(RegisterEventHandler(OnProcessExit(
                target_action=lambda action: isinstance(action, Node) and
                    action.node_executable == "cmd_to_aimavel",
                on_exit=[EmitEvent(event=Shutdown(reason="取水导航速度桥退出，停止本次组合启动"))])))
    grasp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(grasp_share / "launch/unified_grasp.launch.py")),
        launch_arguments=dict(config_file=config, execute=str(execute).lower(),
                              mode="grounding", arm_side="right", ik_backend="native",
                              command_backend="native" if execute else "python",
                              hold_after_grasp="true", skip_mode_switch="true",
                              grasp_action="/x2_fetch/backend_grasp", stagger_nodes="true").items())
    task = Node(package="x2_fetch", executable="fetch_node", output="screen", parameters=[{
        "execute": execute, "points_file": str(points), "kitchen": value("kitchen"),
        "text_topic": value("text_topic"), "navigation_behavior_tree": bt,
        "navigate_action": value("navigate_action"), "navigate_action_type": value("navigate_action_type"),
        "action_server_timeout": float(value("action_server_timeout")),
        "navigation_timeout": float(value("navigation_timeout")),
        "require_navigation_ready": execute, "bridge_required": execute and not official,
        "listen_requires_localization": True, "startup_greeting": True,
        "greeting_requires_localization": True,
        "greeting_wait_for_asr": value("asr_backend") in ("doubao", "vosk"),
        "greeting_raw_topic": "/x2_fetch/raw_vad" if value("audio_source") == "raw" else "",
        "navigation_backend": value("navigation_backend"), "official_map_id": official_map_id,
        "official_manifest": value("official_manifest"),
        "official_max_speed": float(value("official_max_speed")),
        "official_target_radius": float(value("official_target_radius")),
        "target_vector_topic": "/x2_rgbd_localizer/target_vector",
        "grasp_ready_timeout": 8.0,
        "grasp_target_x_min": 0.24, "grasp_target_x_max": 0.48,
        "grasp_target_y_min": -0.60, "grasp_target_y_max": -0.10,
        "handover_enabled": enabled("handover_enabled"),
        "handover_target_xyz": vector("handover_target_xyz"),
        "handover_target_rpy": vector("handover_target_rpy"),
        "handover_fixed_right_arm": vector("handover_fixed_right_arm"),
        "handover_preserve_orientation": enabled("handover_preserve_orientation"),
        "handover_pre_distance": float(value("handover_pre_distance")),
        "handover_pre_lift": float(value("handover_pre_lift")),
        "handover_orientation_weight": float(value("handover_orientation_weight")),
        "handover_orientation_eps": float(value("handover_orientation_eps")),
        "handover_position_tolerance": float(value("handover_position_tolerance")),
        "handover_ik_backend": value("handover_ik_backend"),
        "handover_extend_duration": float(value("handover_extend_duration")),
        "handover_release_duration": float(value("handover_release_duration")),
        "handover_retract_duration": float(value("handover_retract_duration")),
        "handover_settle": float(value("handover_settle")),
        "handover_dwell": float(value("handover_dwell")),
        "handover_right_hold_position": float(value("handover_right_hold_position")),
        "handover_left_position": float(value("handover_left_position")),
        "target": "bottle", "task_mode": value("task_mode"),
    }])
    # Existing viewer is kept as a module, with task gating and reset disabled.
    web = ExecuteProcess(cmd=["/usr/bin/python3", "-m", "x2_fetch.camera_viewer",
                              "--config", config, "--port", value("web_port"),
                              "--grasp-action", "/x2_fetch/web_grasp"], output="screen")
    critical = [task]
    if enabled("start_web") and not navigation_only:
        critical.append(web)
    if value("asr_backend") in ("vosk", "doubao"):
        model = Path(value("asr_model")).expanduser().resolve()
        if value("asr_backend") == "vosk" and not (model / "am/final.mdl").is_file():
            raise RuntimeError("asr_backend:=vosk 需要 asr_model:=中文模型目录")
        wake = wake_process(value, "/x2_fetch/raw_vad", True, require_localization=True)
        if wake is not None:
            critical.append(wake)
            actions.append(TimerAction(period=38.0, actions=[wake]))
        input_topic = "/x2_fetch/raw_vad" if wake is not None else "/agent/process_audio_output"
        asr = ExecuteProcess(cmd=[value("asr_python"), "-m", "x2_fetch.audio_asr", "--ros-args",
                                  "-p", f"model_path:={model}", "-p", f"text_topic:={value('text_topic')}",
                                  "-p", f"audio_topic:={input_topic}",
                                  "-p", "require_localization:=true",
                                  "-p", f"backend:={value('asr_backend')}",
                                  "-p", f"credential_config:={config}",
                                  "-p", f"ark_model:={value('ark_model')}",
                                  "-p", f"stream_id:={int(value('mic_stream_id'))}"], output="screen")
        critical.append(asr)
        actions.append(TimerAction(period=36.0, actions=[asr]))
    else:
        actions.append(LogInfo(msg=f"ASR 文字入口：{value('text_topic')} (std_msgs/msg/String)，等待外部 ASR 发布最终识别结果"))
    for process in critical:
        actions.append(RegisterEventHandler(OnProcessExit(target_action=process, on_exit=[
            EmitEvent(event=Shutdown(reason="取水关键进程退出，停止本次组合启动"))])))
    # Spread ROS/DDS process discovery and let the native command server start
    # before its clients. Readiness still uses feedback, never these delays.
    if not navigation_only:
        actions.append(TimerAction(period=20.0, actions=[grasp]))
    actions.append(TimerAction(period=32.0, actions=[task]))
    if enabled("start_web") and not navigation_only:
        actions.append(TimerAction(period=34.0, actions=[web]))
    if enabled("start_editor"):
        editor = ExecuteProcess(cmd=["/usr/bin/python3", "-m", "agibot_tour.waypoint_editor",
                                     "--map-yaml", required_file("map_yaml"),
                                     "--route-file", str(points), "--port", value("editor_port"),
                                     "--no-browser"], output="screen")
        actions.append(TimerAction(period=38.0, actions=[editor]))
    return actions


def generate_launch_description():
    args = {
        "task_mode": ("fetch", "fetch: full round trip; navigation_only: acknowledge and navigate to named point"),
        "execute": ("false", "false: only grasp planning, no navigation goals or mode/hand commands"),
        "navigation_backend": ("nav2", "nav2 or official AimDK PNC; prefer fetch_water_official.launch.py for official maps"),
        "official_manifest": ("", "official_map.json exported by official_slam.launch.py"),
        "official_max_speed": ("0.2", "Official PNC maximum forward speed in m/s"),
        "official_target_radius": ("0.25", "Official PNC target radius, at least 0.25m"),
        "navigation_workspace": ("/home/agi/agibot-x2-navigation", "Robot navigation workspace"),
        "start_navigation": ("true", "Bring up localization/Nav2; real execution requires unified ownership"),
        "start_nav2": ("true", "Start Nav2 and costmaps also in preview; execute alone enables the physical bridge"),
        "map_yaml": ("", "New scene Nav2 map YAML; no historical map is selected implicitly"),
        "localization_params": ("", "NDT localization YAML pointing to this scene's PCD map"),
        "points_file": (str(Path.home() / ".config/x2_fetch/points.yaml"), "Shared YAML edited by waypoint_editor"),
        "kitchen": ("kitchen", "Kitchen waypoint id or exact name"),
        "grasp_config": (str(Path(get_package_share_directory("x2_grasp")) / "config/unified_grasp.yaml"),
                          "Complete camera and grasp calibration for current kitchen table"),
        "asr_backend": ("doubao", "doubao: Ark audio transcription; external: text publisher; vosk: local recognizer"),
        "ark_model": ("doubao-seed-2-1-lite-260915", "Audio-capable Ark model; vision model is configured separately"),
        "text_topic": ("/x2_fetch/asr_text", "Our text input (not a claimed official ASR topic)"),
        "asr_model": ("", "Chinese Vosk model directory if using local fallback"),
        "asr_python": ("/usr/bin/python3", "Python interpreter with vosk and ROS imports, e.g. a system-site-packages venv"),
        "mic_stream_id": ("-1", "-1: automatically select an active VAD stream; otherwise exact stream_id"),
        "start_web": ("true", "Start reused X2 click-to-grasp page"),
        "web_port": ("18880", "Loopback web port; access via SSH tunnel"),
        "start_editor": ("false", "Start existing map waypoint editor"),
        "editor_port": ("8091", "Loopback waypoint editor port"),
        "navigation_behavior_tree": (LaunchConfiguration("default_nav_to_pose_bt_xml"),
                                     "NavigateToPose behavior tree, paired with the guided Nav2 profile"),
        "navigate_action": ("/navigate_to_pose", "Same navigation action as the tour manager"),
        "navigate_action_type": ("nav2_msgs/action/NavigateToPose", "Same navigation action type as the tour manager"),
        "action_server_timeout": ("15.0", "Navigation action-server wait, matching tour.launch.py"),
        "navigation_timeout": ("180.0", "Timeout for each outbound/return navigation leg in seconds"),
        "handover_enabled": ("true", "Extend right arm and release only after the handover pose is stable"),
        "handover_target_xyz": ("0.35,-0.20,0.30", "Right hand target in base_link, meters, comma-separated"),
        "handover_target_rpy": ("-1.5708,0.0,-1.5708", "Right hand RPY in base_link, radians"),
        "handover_preserve_orientation": ("false", "Preserve measured orientation instead of the calibrated target"),
        "handover_fixed_right_arm": ("-0.49367111,0.056,0.00311291,-1.47892964,-1.70824913,-0.08954677,-0.39089290", "Fixed right arm handover joints"),
        "handover_pre_distance": ("0.10", "Pre-handover retreat from target in meters"),
        "handover_pre_lift": ("0.05", "Pre-handover upward clearance in meters"),
        "handover_orientation_weight": ("0.5", "IK orientation weight"),
        "handover_orientation_eps": ("0.05", "IK orientation tolerance in radians"),
        "handover_position_tolerance": ("0.01", "Allowed hand position error in meters"),
        "handover_ik_backend": ("auto", "x2_arm IK backend: auto, native, or python"),
        "handover_extend_duration": ("3.5", "Duration of both extension segments"),
        "handover_release_duration": ("1.0", "Right gripper release duration"),
        "handover_retract_duration": ("3.0", "Duration of post-release arm retraction"),
        "handover_settle": ("0.5", "Stable wait before speaking and releasing"),
        "handover_dwell": ("1.0", "Wait after release before retracting"),
        "handover_right_hold_position": ("0.10", "Right gripper hold position during extension"),
        "handover_left_position": ("1.0", "Left gripper position during arm trajectories"),
    }
    booleans = {"execute", "start_navigation", "start_nav2", "start_web", "start_editor"}
    args.update({k: (v, "Continuous raw microphone setting") for k, v in wake_defaults().items()})
    declarations = [DeclareLaunchArgument(k, default_value=v, description=d,
                    **({"choices": ["true", "false"]} if k in booleans else
                       {"choices": ["doubao", "external", "vosk"]} if k == "asr_backend" else
                       {"choices": ["nav2", "official"]} if k == "navigation_backend" else
                       {"choices": ["fetch", "navigation_only"]} if k == "task_mode" else {}))
                    for k, (v, d) in args.items()]
    profile, navigation_names = guided_profile()
    owned = {"robot_workspace", "map", "localization_params", "start_nav2", "start_cmd_bridge"}
    declarations = [profile[k] for k in navigation_names if k not in owned and k not in args] + declarations
    return LaunchDescription(declarations + [OpaqueFunction(function=_launch)])
