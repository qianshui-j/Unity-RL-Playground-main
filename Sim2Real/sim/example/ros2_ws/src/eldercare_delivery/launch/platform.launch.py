"""Start platform/Nav2 plumbing without the legacy reference executors."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    navigation = Path(get_package_share_directory('eldercare_delivery'))
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'map', default_value=str(navigation / 'maps/eldercare_static/eldercare.yaml')
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(navigation / 'launch/simulation_navigation.launch.py')
                ),
                launch_arguments={
                    'reference_navigation': 'false',
                    'map': LaunchConfiguration('map'),
                }.items(),
            ),
        ]
    )
