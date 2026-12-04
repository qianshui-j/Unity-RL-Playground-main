"""Site preset: grasp, then official map 301 / task test / visible site 2."""

from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    arguments = {
        "config_file": str(Path(get_package_share_directory("x2_grasp")) /
                           "config" / "unified_grasp.yaml"),
        "execute": "false", "target": "bottle", "map_name": "301",
        "start_stage": "grasp",
        "task_name": "test", "site_name": "2", "max_forward_speed": "0.2",
        "target_radius": "0.25", "grasp_timeout": "180.0", "navigation_timeout": "180.0",
        "retreat_distance": "0.5", "retreat_speed": "0.8", "retreat_timeout": "30.0",
        "retreat_duration": "3.0",
        "rc_em_host": "10.0.1.40",
    }
    declarations = [DeclareLaunchArgument(name, default_value=value,
                    **({"choices": ["grasp", "navigation"]} if name == "start_stage" else {}))
                    for name, value in arguments.items()]
    included = {name: LaunchConfiguration(name) for name in arguments}
    included["destination_source"] = "task_site"
    return LaunchDescription(declarations + [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory("x2_grasp")) /
                                          "launch" / "grasp_then_navigate.launch.py")),
        launch_arguments=included.items(),
    )])
