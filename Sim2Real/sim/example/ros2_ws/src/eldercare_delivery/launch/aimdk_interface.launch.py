"""Velocity interface only; localization, maps and sensors are supplied separately."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('use_sim_time', default_value='false'),
            DeclareLaunchArgument('velocity_topic', default_value='/aima/mc/locomotion/velocity'),
            DeclareLaunchArgument('input_source', default_value='nav2'),
            Node(
                package='eldercare_delivery',
                executable='aimdk_velocity_bridge',
                parameters=[
                    {
                        'use_sim_time': LaunchConfiguration('use_sim_time'),
                        'source': LaunchConfiguration('input_source'),
                        'output_topic': LaunchConfiguration('velocity_topic'),
                    }
                ],
                output='screen',
            ),
        ]
    )
