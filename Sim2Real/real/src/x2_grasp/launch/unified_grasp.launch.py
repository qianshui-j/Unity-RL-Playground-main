from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from x2_grasp.local_calibration import load_calibration


def _mode_is(*values: str) -> IfCondition:
    return IfCondition(
        PythonExpression(
            ["'", LaunchConfiguration("mode"), "' in ", repr(list(values))]
        )
    )


def _command_backend_is(*values: str) -> IfCondition:
    return IfCondition(
        PythonExpression(
            [
                "'",
                LaunchConfiguration("command_backend"),
                "' in ",
                repr(list(values)),
            ]
        )
    )


def _launch_nodes(context):
    config = str(Path(LaunchConfiguration("config_file").perform(context)).expanduser().resolve())
    configured = load_calibration(Path(config))
    mode = LaunchConfiguration("mode")
    arm_side = LaunchConfiguration("arm_side")
    ik_backend = LaunchConfiguration("ik_backend")
    command_backend = LaunchConfiguration("command_backend")
    execute = ParameterValue(LaunchConfiguration("execute"), value_type=bool)

    # The grasp process first reads parameters through a separate probe node.
    # A dictionary applies the selected values regardless of that node's name.
    grasp_params = {
        **configured["/**"]["ros__parameters"],
        **configured["x2_grasp_node"]["ros__parameters"],
    }
    configured_skip_mode_switch = str(grasp_params.get("skip_mode_switch", False)).lower()
    configured_action_name = grasp_params.get("action_name", "/x2_grasp/grasp")
    configured_hold_after_grasp = str(grasp_params.get("hold_after_grasp", False)).lower()
    grasp_params.update({
        "source": mode,
        "arm_side": arm_side,
        "ik_backend": ik_backend,
        "command_backend": command_backend,
        "execute": execute,
        "hold_after_grasp": ParameterValue(LaunchConfiguration("hold_after_grasp"), value_type=bool),
        "skip_mode_switch": ParameterValue(LaunchConfiguration("skip_mode_switch"), value_type=bool),
        "action_name": LaunchConfiguration("grasp_action"),
    })

    actions = [
        DeclareLaunchArgument("hold_after_grasp", default_value=configured_hold_after_grasp),
        DeclareLaunchArgument("skip_mode_switch", default_value=configured_skip_mode_switch),
        DeclareLaunchArgument("grasp_action", default_value=configured_action_name),
    ]
    nodes = [
        Node(
            package="x2_grasp",
            executable="rgbd_localizer",
            name="x2_rgbd_localizer",
            output="screen",
            parameters=[config],
            condition=_mode_is("grounding", "auto"),
        ),
        Node(
            package="x2_grasp",
            executable="grounding_node",
            name="x2_grounding",
            output="screen",
            parameters=[config],
            condition=_mode_is("grounding", "auto"),
        ),
        Node(
            package="x2_grasp",
            executable="apriltag_detector",
            name="x2_apriltag_detector",
            output="screen",
            parameters=[config],
            condition=_mode_is("apriltag", "auto"),
        ),
        Node(
            package="x2_grasp",
            executable="grasp_node",
            name="x2_grasp_node",
            output="screen",
            parameters=[grasp_params],
        ),
    ]
    native_publisher = (
        Path(get_package_prefix("x2_grasp"))
        / "lib"
        / "x2_grasp"
        / "x2_command_publisher"
    )
    if native_publisher.is_file():
        nodes.append(
            Node(
                package="x2_grasp",
                executable="x2_command_publisher",
                name="x2_command_publisher",
                output="screen",
                parameters=[config],
                condition=IfCondition(PythonExpression([
                    "'", LaunchConfiguration("execute"), "'.lower() == 'true' and '",
                    command_backend, "' in ['auto', 'native']",
                ])),
            )
        )
    # The official SDK limits ROS process startup bursts on a standing robot.
    # Keep the original launch timing unless a composed workflow requests staggering.
    if LaunchConfiguration("stagger_nodes").perform(context) == "true":
        if native_publisher.is_file():
            # Start the command Action server before the grasp node waits for it.
            nodes = nodes[-1:] + nodes[:-1]
        nodes = [TimerAction(period=2.0 * (index + 1), actions=[node])
                 for index, node in enumerate(nodes)]
    return actions + nodes


def generate_launch_description() -> LaunchDescription:
    config = str(
        Path(get_package_share_directory("x2_grasp"))
        / "config"
        / "unified_grasp.yaml"
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            "config_file",
            default_value=config,
            description="complete local calibration YAML; defaults to packaged config",
        ),
        DeclareLaunchArgument("stagger_nodes", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument(
            "mode",
            default_value="grounding",
            description="apriltag, grounding, or automatic arbitration",
            choices=["apriltag", "grounding", "auto"],
        ),
        DeclareLaunchArgument(
            "execute",
            default_value="false",
            description="false only solves IK; true moves the real robot",
        ),
        DeclareLaunchArgument(
            "arm_side",
            default_value="auto",
            description="automatically select an arm or force left/right",
            choices=["auto", "left", "right"],
        ),
        DeclareLaunchArgument(
            "ik_backend",
            default_value="auto",
            description="prefer native IK, require native, or force Python",
            choices=["auto", "native", "python"],
        ),
        DeclareLaunchArgument(
            "command_backend",
            default_value="auto",
            description="prefer C++ command node, require it, or publish in Python",
            choices=["auto", "native", "python"],
        ),
        OpaqueFunction(function=_launch_nodes),
    ])
