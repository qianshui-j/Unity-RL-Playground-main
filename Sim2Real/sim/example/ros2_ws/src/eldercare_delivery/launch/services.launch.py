"""Compose the production services; the external Player and operator remain explicit."""

from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    EmitEvent,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def stop_on_service_exit(event, _context):
    # Nav2's startup gate is a successful one-shot process.
    if event.returncode == 0:
        return []
    return [
        EmitEvent(
            event=Shutdown(
                reason=f'Production service exited with status {event.returncode}; stop the service session'
            )
        )
    ]


def generate_launch_description():
    package = Path(get_package_share_directory('eldercare_delivery'))
    navigation = Path(get_package_share_directory('eldercare_delivery'))

    def include(name, arguments=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(package / 'launch' / (name + '.launch.py'))),
            launch_arguments=(arguments or {}).items(),
        )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'map', default_value=str(navigation / 'maps/eldercare_static/eldercare.yaml')
            ),
            DeclareLaunchArgument('worker_python', default_value=sys.executable),
            DeclareLaunchArgument('worker_port', default_value='8766'),
            DeclareLaunchArgument('reuse_worker', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument('execute', default_value='true', choices=['true', 'false']),
            # Register first so a failed owned service closes this session instead
            # of leaving a partial graph running. Successful startup probes may exit.
            RegisterEventHandler(OnProcessExit(on_exit=stop_on_service_exit)),
            include('platform', {'map': LaunchConfiguration('map')}),
            include(
                'grasp',
                {
                    'worker_python': LaunchConfiguration('worker_python'),
                    'worker_port': LaunchConfiguration('worker_port'),
                    'reuse_worker': LaunchConfiguration('reuse_worker'),
                    'execute': LaunchConfiguration('execute'),
                },
            ),
            include('navigation'),
        ]
    )
