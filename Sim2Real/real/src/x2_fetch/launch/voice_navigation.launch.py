"""Direct speech -> map waypoint name -> acknowledgement -> navigation only.

Reuse unified navigation ownership and the same editor points as the fetch task.
All fetch_water launch arguments remain available (map_yaml, localization_params,
nav2_params, points_file, execute, raw_channel, ...).
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory("x2_fetch")) /
                                          "launch/fetch_water.launch.py")),
        launch_arguments={"task_mode": "navigation_only", "start_web": "false"}.items())])
