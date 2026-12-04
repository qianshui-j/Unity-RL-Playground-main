"""Grasp once, then navigate to one saved map point with the official PNC."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument("config_file", default_value=str(
            Path(get_package_share_directory("x2_grasp")) / "config" / "unified_grasp.yaml"
        ), description="Complete local calibration YAML for the grasp stage"),
        DeclareLaunchArgument("map_name", description="Official saved map name (required)"),
        DeclareLaunchArgument("point_id", default_value="-1", description="NaviPoint.point_id for map_point source"),
        DeclareLaunchArgument("destination_source", default_value="map_point", choices=["map_point", "task_site"]),
        DeclareLaunchArgument("task_name", default_value="", description="Saved App task name for task_site source"),
        DeclareLaunchArgument("site_name", default_value="", description="Visible site name, not internal comment_id"),
        DeclareLaunchArgument("execute", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("start_stage", default_value="grasp", choices=["grasp", "navigation"],
                              description="navigation resumes with an already held object; no grasp is sent"),
        DeclareLaunchArgument("target", default_value="bottle"),
        DeclareLaunchArgument("mode", default_value="grounding", choices=["grounding", "apriltag", "auto"]),
        DeclareLaunchArgument("arm_side", default_value="auto", choices=["auto", "left", "right"]),
        DeclareLaunchArgument("ik_backend", default_value="native", choices=["auto", "native", "python"]),
        DeclareLaunchArgument("command_backend", default_value="native", choices=["auto", "native", "python"]),
        DeclareLaunchArgument("max_forward_speed", default_value="0.2"),
        DeclareLaunchArgument("target_radius", default_value="0.25"),
        DeclareLaunchArgument("grasp_timeout", default_value="180.0"),
        DeclareLaunchArgument("navigation_timeout", default_value="180.0"),
        DeclareLaunchArgument("retreat_distance", default_value="0.5", description="Backward distance in metres; 0 disables retreat"),
        DeclareLaunchArgument("retreat_speed", default_value="0.15"),
        DeclareLaunchArgument("retreat_timeout", default_value="30.0"),
        DeclareLaunchArgument("retreat_duration", default_value="0.0", description="Timed retreat seconds (0: distance mode, maximum 3 seconds)"),
        DeclareLaunchArgument("rc_em_host", default_value="10.0.1.40", description="Official EM host on the motion board"),
    ]
    parameters = {name: ParameterValue(LaunchConfiguration(name), value_type=str)
                  for name in ("map_name", "target", "destination_source", "task_name", "site_name", "rc_em_host", "start_stage")}
    for name, kind in (("execute", bool), ("point_id", int), ("max_forward_speed", float),
                       ("target_radius", float), ("grasp_timeout", float), ("navigation_timeout", float),
                       ("retreat_distance", float), ("retreat_speed", float), ("retreat_timeout", float),
                       ("retreat_duration", float)):
        parameters[name] = ParameterValue(LaunchConfiguration(name), value_type=kind)
    # Dedicated action prevents unrelated clients using the usual grasp endpoint.
    action_name = "/x2_grasp/navigation_grasp"
    parameters["grasp_action"] = action_name
    sequence = Node(package="x2_grasp", executable="grasp_navigation_node", output="screen", parameters=[parameters])
    grasp_arguments = {name: LaunchConfiguration(name) for name in
                       ("config_file", "execute", "mode", "arm_side", "ik_backend", "command_backend")}
    # A preview does not start the native command server; do not require it.
    grasp_arguments["command_backend"] = PythonExpression([
        "'", LaunchConfiguration("command_backend"), "' if '",
        LaunchConfiguration("execute"), "' == 'true' else 'python'",
    ])
    grasp_arguments.update(skip_mode_switch="true", grasp_action=action_name, stagger_nodes="true")
    grasp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory("x2_grasp")) / "launch" / "unified_grasp.launch.py")),
        launch_arguments=grasp_arguments.items(),
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration("start_stage"), "' == 'grasp'",
        ])),
    )
    return LaunchDescription(arguments + [
        RegisterEventHandler(OnProcessExit(target_action=sequence, on_exit=[
            EmitEvent(event=Shutdown(reason="Grasp/navigation sequence exited; see its result above"))
        ])),
        grasp,
        TimerAction(period=PythonExpression([
            "12.0 if '", LaunchConfiguration("start_stage"), "' == 'grasp' else 0.0",
        ]), actions=[sequence]),
    ])
