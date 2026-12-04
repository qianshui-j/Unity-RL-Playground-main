"""Start the local detector, then the x2_grasp node group."""

import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def start_runtime(context):
    command = [
        sys.executable,
        '-m',
        'eldercare_delivery.runtime.supervisor',
        '--worker-python',
        LaunchConfiguration('worker_python').perform(context),
        '--port',
        LaunchConfiguration('worker_port').perform(context),
    ]
    if LaunchConfiguration('reuse_worker').perform(context) == 'true':
        command.append('--reuse-worker')
    command.append('execute:=' + LaunchConfiguration('execute').perform(context))
    # Launch must signal the supervisor itself so it can reap its independent
    # graph and run its bounded graph/worker cleanup before forced shutdown.
    return [ExecuteProcess(cmd=command, output='screen', sigterm_timeout='12')]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('worker_python', default_value=sys.executable),
            DeclareLaunchArgument('worker_port', default_value='8766'),
            DeclareLaunchArgument('reuse_worker', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument('execute', default_value='true', choices=['true', 'false']),
            OpaqueFunction(function=start_runtime),
        ]
    )
