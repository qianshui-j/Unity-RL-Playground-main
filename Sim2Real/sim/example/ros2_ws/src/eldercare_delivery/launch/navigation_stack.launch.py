import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    package_share = get_package_share_directory('eldercare_delivery')
    nav2_share = get_package_share_directory('nav2_bringup')
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz = LaunchConfiguration('rviz')
    teleop = LaunchConfiguration('teleop')
    reference_navigation = LaunchConfiguration('reference_navigation')
    params_file = LaunchConfiguration('params_file')
    nav2_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites={
            'xy_goal_tolerance': LaunchConfiguration('xy_goal_tolerance'),
        },
        convert_types=True,
    )

    actions = [
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(package_share, 'maps', 'eldercare_static', 'eldercare.yaml'),
            description='Unity-exported Nav2 map YAML',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use Unity /clock so ROS stays synchronized at 1x-8x',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(package_share, 'config', 'navigation', 'nav2.yaml'),
        ),
        DeclareLaunchArgument('xy_goal_tolerance', default_value='0.20'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('initialize_localization', default_value='true'),
        DeclareLaunchArgument('map_name', default_value='eldercare'),
        DeclareLaunchArgument('initial_pixel_u', default_value='51.0'),
        DeclareLaunchArgument('initial_pixel_v', default_value='26.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        DeclareLaunchArgument(
            'teleop', default_value='false', description='Start the terminal WASD /cmd_vel node'
        ),
        DeclareLaunchArgument(
            'reference_navigation',
            default_value='true',
            description='Start the replaceable ROS navigation reference',
        ),
        DeclareLaunchArgument('target_stand_off', default_value='0.46'),
        DeclareLaunchArgument('cup_target_stand_off', default_value='0.53'),
        DeclareLaunchArgument('medicinebottle_target_stand_off', default_value='0.53'),
        DeclareLaunchArgument('medicinebottle_target_approach_angle', default_value='1.16'),
        DeclareLaunchArgument('medicinebox_target_stand_off', default_value='0.55'),
        DeclareLaunchArgument('milk_target_stand_off', default_value='0.53'),
        DeclareLaunchArgument('cup_target_lateral_offset', default_value='-0.23'),
        DeclareLaunchArgument('medicinebottle_target_lateral_offset', default_value='-0.30'),
        DeclareLaunchArgument('medicinebox_target_lateral_offset', default_value='0.0'),
        DeclareLaunchArgument('milk_target_lateral_offset', default_value='-0.30'),
        DeclareLaunchArgument('docking_lead_distance', default_value='0.20'),
        DeclareLaunchArgument('docking_timeout', default_value='90.0'),
        DeclareLaunchArgument('docking_position_tolerance', default_value='0.08'),
        DeclareLaunchArgument('docking_yaw_tolerance', default_value='0.10'),
        DeclareLaunchArgument('direct_position_tolerance', default_value='0.025'),
        DeclareLaunchArgument('direct_yaw_tolerance', default_value='0.05'),
        DeclareLaunchArgument('grasp_adjust_pulse_seconds', default_value='1.5'),
        DeclareLaunchArgument('docking_clearance_radius', default_value='0.35'),
        DeclareLaunchArgument('navigation_timeout', default_value='240.0'),
        DeclareLaunchArgument('home_x', default_value='0.50'),
        DeclareLaunchArgument('home_y', default_value='1.93'),
        DeclareLaunchArgument('home_yaw', default_value='0.0'),
        DeclareLaunchArgument('linear_speed', default_value='0.35'),
        DeclareLaunchArgument('strafe_speed', default_value='0.25'),
        DeclareLaunchArgument('angular_speed', default_value='0.8'),
        DeclareLaunchArgument('key_timeout', default_value='0.30'),
        DeclareLaunchArgument('localization_topic', default_value='/slam/lidar_odom'),
        DeclareLaunchArgument('base_odom_topic', default_value='/odom'),
        DeclareLaunchArgument('velocity_topic', default_value='/aima/mc/locomotion/velocity'),
        DeclareLaunchArgument('input_source', default_value='nav2'),
        Node(
            condition=IfCondition(reference_navigation),
            package='eldercare_delivery',
            executable='eldercare_navigation_executor',
            name='eldercare_navigation_executor',
            parameters=[
                {
                    'use_sim_time': use_sim_time,
                    'localization_topic': LaunchConfiguration('localization_topic'),
                    'base_odom_topic': LaunchConfiguration('base_odom_topic'),
                    'docking_lead_distance': LaunchConfiguration('docking_lead_distance'),
                    'docking_timeout': LaunchConfiguration('docking_timeout'),
                    'docking_position_tolerance': LaunchConfiguration('docking_position_tolerance'),
                    'docking_yaw_tolerance': LaunchConfiguration('docking_yaw_tolerance'),
                    'direct_position_tolerance': LaunchConfiguration('direct_position_tolerance'),
                    'direct_yaw_tolerance': LaunchConfiguration('direct_yaw_tolerance'),
                    'grasp_adjust_pulse_seconds': LaunchConfiguration('grasp_adjust_pulse_seconds'),
                }
            ],
            output='screen',
        ),
        Node(
            condition=IfCondition(reference_navigation),
            package='eldercare_delivery',
            executable='eldercare_navigation_demo',
            name='eldercare_navigation_demo',
            parameters=[
                {
                    'use_sim_time': use_sim_time,
                    'target_stand_off': LaunchConfiguration('target_stand_off'),
                    'profiles.cup.target_stand_off': LaunchConfiguration('cup_target_stand_off'),
                    'profiles.medicinebottle.target_stand_off': LaunchConfiguration(
                        'medicinebottle_target_stand_off'
                    ),
                    'profiles.medicinebottle.target_approach_angle': LaunchConfiguration(
                        'medicinebottle_target_approach_angle'
                    ),
                    'profiles.medicinebox.target_stand_off': LaunchConfiguration(
                        'medicinebox_target_stand_off'
                    ),
                    'profiles.milk.target_stand_off': LaunchConfiguration('milk_target_stand_off'),
                    'profiles.cup.target_lateral_offset': LaunchConfiguration(
                        'cup_target_lateral_offset'
                    ),
                    'profiles.medicinebottle.target_lateral_offset': LaunchConfiguration(
                        'medicinebottle_target_lateral_offset'
                    ),
                    'profiles.medicinebox.target_lateral_offset': LaunchConfiguration(
                        'medicinebox_target_lateral_offset'
                    ),
                    'profiles.milk.target_lateral_offset': LaunchConfiguration(
                        'milk_target_lateral_offset'
                    ),
                    'docking_clearance_radius': LaunchConfiguration('docking_clearance_radius'),
                    'navigation_timeout': LaunchConfiguration('navigation_timeout'),
                    'home_x': LaunchConfiguration('home_x'),
                    'home_y': LaunchConfiguration('home_y'),
                    'home_yaw': LaunchConfiguration('home_yaw'),
                }
            ],
            output='screen',
        ),
        Node(
            package='eldercare_delivery',
            executable='aimdk_velocity_bridge',
            parameters=[
                {
                    'use_sim_time': use_sim_time,
                    'output_topic': LaunchConfiguration('velocity_topic'),
                    'source': LaunchConfiguration('input_source'),
                }
            ],
            output='screen',
        ),
        Node(
            condition=IfCondition(LaunchConfiguration('initialize_localization')),
            package='eldercare_delivery',
            executable='localization_initializer',
            parameters=[
                {
                    'use_sim_time': use_sim_time,
                    'map_name': LaunchConfiguration('map_name'),
                    'initial_pixel_u': LaunchConfiguration('initial_pixel_u'),
                    'initial_pixel_v': LaunchConfiguration('initial_pixel_v'),
                    'initial_yaw': LaunchConfiguration('initial_yaw'),
                }
            ],
            output='screen',
        ),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            parameters=[
                params_file,
                {
                    'yaml_filename': LaunchConfiguration('map'),
                    'use_sim_time': use_sim_time,
                },
            ],
            output='screen',
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_map',
            parameters=[
                {
                    'use_sim_time': use_sim_time,
                    'autostart': True,
                    'node_names': ['map_server'],
                }
            ],
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_share, 'launch', 'navigation_launch.py')
            ),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'params_file': nav2_params,
                'autostart': 'false',
                'use_composition': 'False',
                'use_respawn': 'False',
            }.items(),
        ),
        Node(
            package='eldercare_delivery',
            executable='navigation_startup_gate',
            name='navigation_startup_gate',
            parameters=[
                {
                    'use_sim_time': use_sim_time,
                    'require_clock': use_sim_time,
                    'map_name': LaunchConfiguration('map_name'),
                }
            ],
            output='screen',
        ),
        Node(
            condition=IfCondition(teleop),
            package='eldercare_delivery',
            executable='wasd_teleop',
            name='wasd_teleop',
            parameters=[
                {
                    'use_sim_time': use_sim_time,
                    'linear_speed': LaunchConfiguration('linear_speed'),
                    'strafe_speed': LaunchConfiguration('strafe_speed'),
                    'angular_speed': LaunchConfiguration('angular_speed'),
                    'key_timeout': LaunchConfiguration('key_timeout'),
                }
            ],
            output='screen',
        ),
        Node(
            condition=IfCondition(rviz),
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', os.path.join(package_share, 'rviz', 'navigation.rviz')],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        ),
    ]
    return LaunchDescription(actions)
