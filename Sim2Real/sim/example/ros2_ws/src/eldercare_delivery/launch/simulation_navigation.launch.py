"""Simulation navigation consuming Unity's actual map/base_link TF."""

from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = Path(get_package_share_directory('eldercare_delivery'))
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'map', default_value=str(share / 'maps/eldercare_static/eldercare.yaml')
            ),
            DeclareLaunchArgument('reference_navigation', default_value='true'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(share / 'launch/navigation_stack.launch.py')),
                launch_arguments=dict(
                    use_sim_time='true',
                    rviz='false',
                    map=LaunchConfiguration('map'),
                    reference_navigation=LaunchConfiguration('reference_navigation'),
                    docking_lead_distance='.25',
                    direct_position_tolerance='.05',
                    direct_yaw_tolerance='.08',
                    navigation_timeout='300.0',
                ).items(),
            ),
        ]
    )
