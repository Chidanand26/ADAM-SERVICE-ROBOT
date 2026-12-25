#!/usr/bin/env python3
"""PS5 DualSense Bluetooth teleop launch file for ROS 2 Lyrical."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    amr_nav_dir = get_package_share_directory('amr_nav')
    default_config = os.path.join(amr_nav_dir, 'config', 'ps5_teleop.yaml')

    config_file = LaunchConfiguration('config_file')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=default_config,
            description='Path to PS5 teleop YAML config file',
        ),
        DeclareLaunchArgument(
            'cmd_vel_topic',
            default_value='cmd_vel',
            description='Output Twist topic name',
        ),
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            parameters=[config_file],
            output='screen',
        ),
        Node(
            package='teleop_twist_joy',
            executable='teleop_node',
            name='teleop_twist_joy_node',
            parameters=[config_file],
            remappings=[('/cmd_vel', cmd_vel_topic)],
            output='screen',
        ),
    ])
