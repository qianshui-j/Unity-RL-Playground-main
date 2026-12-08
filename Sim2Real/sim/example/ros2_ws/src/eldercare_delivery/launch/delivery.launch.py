"""Start the delivery observer only after the original Player Ready/stop gate."""

from datetime import datetime

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration

from eldercare_delivery.runtime.paths import repository_root


def generate_launch_description():
    validation = repository_root() / 'validation'
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    ready = ExecuteProcess(
        cmd=[
            'ros2',
            'run',
            'eldercare_delivery',
            'player_ready',
            '--output',
            str(validation / f'player_ready_{stamp}.json'),
        ],
        output='screen',
    )
    coordinator = ExecuteProcess(
        cmd=[
            'ros2',
            'run',
            'eldercare_delivery',
            'delivery_coordinator',
            '--output-root',
            LaunchConfiguration('output_root'),
            '--worker-port',
            LaunchConfiguration('worker_port'),
            '--grasp-backend',
            LaunchConfiguration('grasp_backend'),
            '--openai-model',
            LaunchConfiguration('openai_model'),
        ],
        output='screen',
    )

    def after_ready(event, _context):
        if event.returncode != 0:
            return [
                EmitEvent(
                    event=Shutdown(
                        reason='Player Ready/stop gate failed; coordinator was not started'
                    )
                )
            ]
        return [coordinator]

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'output_root', default_value=str(validation / f'delivery_{stamp}')
            ),
            DeclareLaunchArgument('worker_port', default_value='8766'),
            DeclareLaunchArgument(
                'grasp_backend', default_value='baseline', choices=['baseline', 'openai']
            ),
            DeclareLaunchArgument('openai_model', default_value='gpt-4o'),
            RegisterEventHandler(OnProcessExit(target_action=ready, on_exit=after_ready)),
            ready,
        ]
    )
