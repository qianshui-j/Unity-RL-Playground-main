"""Run the robot package unchanged against Unity's simulated AimDK hardware."""

from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PythonExpression
from launch_ros.actions import Node
from launch_ros.actions import SetParameter
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def generate_launch_description():
    config = Path(get_package_share_directory('x2_grasp')) / 'config/unified_grasp.yaml'
    profile = Path(get_package_share_directory('eldercare_delivery')) / 'config/grasp'
    configured = yaml.safe_load(config.read_text())
    grasp = {
        **configured['/**']['ros__parameters'],
        **configured['x2_grasp_node']['ros__parameters'],
    }
    grasp['execute'] = ParameterValue(LaunchConfiguration('execute'), value_type=bool)
    local = IfCondition(PythonExpression(["'", LaunchConfiguration('vision'), "' == 'local'"]))
    ark = IfCondition(PythonExpression(["'", LaunchConfiguration('vision'), "' == 'ark'"]))
    return LaunchDescription(
        [
            DeclareLaunchArgument('execute', default_value='false', choices=['false', 'true']),
            DeclareLaunchArgument('vision', default_value='local', choices=['local', 'ark']),
            DeclareLaunchArgument('offline_endpoint', default_value='http://127.0.0.1:8766/detect'),
            DeclareLaunchArgument(
                'grasp_baseline_file', default_value=str(profile / 'baseline.yaml')
            ),
            DeclareLaunchArgument(
                'grasp_override_file', default_value=str(profile / 'override.yaml')
            ),
            Node(
                package='eldercare_delivery',
                executable='local_vision',
                output='screen',
                condition=local,
                parameters=[
                    LaunchConfiguration('grasp_baseline_file'),
                    LaunchConfiguration('grasp_override_file'),
                    {'endpoint': LaunchConfiguration('offline_endpoint'), 'use_sim_time': True},
                ],
            ),
            GroupAction(
                [
                    SetParameter(name='use_sim_time', value=True),
                    Node(
                        package='x2_grasp',
                        executable='grounding_node',
                        name='x2_grounding',
                        output='screen',
                        parameters=[
                            str(config),
                            LaunchConfiguration('grasp_baseline_file'),
                            LaunchConfiguration('grasp_override_file'),
                            {'use_sim_time': True},
                        ],
                        condition=ark,
                    ),
                    Node(
                        package='x2_grasp',
                        executable='rgbd_localizer',
                        name='x2_rgbd_localizer',
                        output='screen',
                        parameters=[str(config), {'use_sim_time': True}],
                    ),
                    Node(
                        package='eldercare_delivery',
                        executable='grasp_adapter',
                        name='x2_grasp_node',
                        output='screen',
                        parameters=[
                            grasp,
                            LaunchConfiguration('grasp_baseline_file'),
                            LaunchConfiguration('grasp_override_file'),
                            {
                                'execute': ParameterValue(
                                    LaunchConfiguration('execute'), value_type=bool
                                ),
                                'use_sim_time': True,
                            },
                        ],
                    ),
                    Node(
                        package='x2_grasp',
                        executable='x2_command_publisher',
                        name='x2_command_publisher',
                        output='screen',
                        parameters=[str(config), {'use_sim_time': True}],
                    ),
                ]
            ),
        ]
    )
