from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription(
        [
            DeclareLaunchArgument('use_sim_time', default_value='true'),
            DeclareLaunchArgument('target_stand_off', default_value='0.46'),
            DeclareLaunchArgument('cup_target_stand_off', default_value='0.55'),
            DeclareLaunchArgument('medicinebottle_target_stand_off', default_value='0.52'),
            DeclareLaunchArgument('medicinebox_target_stand_off', default_value='0.50'),
            DeclareLaunchArgument('milk_target_stand_off', default_value='0.52'),
            DeclareLaunchArgument('cup_target_lateral_offset', default_value='-0.23'),
            DeclareLaunchArgument('medicinebottle_target_lateral_offset', default_value='-0.23'),
            DeclareLaunchArgument('medicinebox_target_lateral_offset', default_value='-0.23'),
            DeclareLaunchArgument('milk_target_lateral_offset', default_value='-0.23'),
            DeclareLaunchArgument('docking_lead_distance', default_value='0.20'),
            DeclareLaunchArgument('docking_timeout', default_value='90.0'),
            DeclareLaunchArgument('docking_position_tolerance', default_value='0.08'),
            DeclareLaunchArgument('docking_yaw_tolerance', default_value='0.10'),
            DeclareLaunchArgument('navigation_timeout', default_value='180.0'),
            DeclareLaunchArgument('home_x', default_value='0.50'),
            DeclareLaunchArgument('home_y', default_value='1.93'),
            DeclareLaunchArgument('home_yaw', default_value='0.0'),
            Node(
                package='eldercare_delivery',
                executable='eldercare_navigation_executor',
                name='eldercare_navigation_executor',
                parameters=[
                    {
                        'use_sim_time': use_sim_time,
                        'docking_lead_distance': LaunchConfiguration('docking_lead_distance'),
                        'docking_timeout': LaunchConfiguration('docking_timeout'),
                        'docking_position_tolerance': LaunchConfiguration(
                            'docking_position_tolerance'
                        ),
                        'docking_yaw_tolerance': LaunchConfiguration('docking_yaw_tolerance'),
                    }
                ],
                output='screen',
            ),
            Node(
                package='eldercare_delivery',
                executable='eldercare_navigation_demo',
                name='eldercare_navigation_demo',
                parameters=[
                    {
                        'use_sim_time': use_sim_time,
                        'target_stand_off': LaunchConfiguration('target_stand_off'),
                        'profiles.cup.target_stand_off': LaunchConfiguration(
                            'cup_target_stand_off'
                        ),
                        'profiles.medicinebottle.target_stand_off': LaunchConfiguration(
                            'medicinebottle_target_stand_off'
                        ),
                        'profiles.medicinebox.target_stand_off': LaunchConfiguration(
                            'medicinebox_target_stand_off'
                        ),
                        'profiles.milk.target_stand_off': LaunchConfiguration(
                            'milk_target_stand_off'
                        ),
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
                        'navigation_timeout': LaunchConfiguration('navigation_timeout'),
                        'home_x': LaunchConfiguration('home_x'),
                        'home_y': LaunchConfiguration('home_y'),
                        'home_yaw': LaunchConfiguration('home_yaw'),
                    }
                ],
                output='screen',
            ),
        ]
    )
