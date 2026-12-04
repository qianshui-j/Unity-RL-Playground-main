"""Launch one executor with the delivery profile's ordered parameter files."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory('eldercare_delivery')) / 'config'
    return LaunchDescription(
        [
            Node(
                package='eldercare_delivery',
                executable='eldercare_navigation_executor',
                name='eldercare_navigation_executor',
                parameters=[
                    str(config / 'navigation/baseline.yaml'),
                    str(config / 'navigation/override.yaml'),
                ],
                output='screen',
            ),
        ]
    )
