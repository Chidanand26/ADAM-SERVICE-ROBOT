#!/usr/bin/env python3
"""
Laptop Workstation Offload Launch File for ADAM Service Robot.

Runs heavy visualization & fleet operator UI on the Laptop over Wi-Fi ROS 2 DDS
(same ROS_DOMAIN_ID as the Raspberry Pi) so the Pi stays fast and cool:
  1. Web Fleet Dashboard + Hybrid Node Graph Editor (http://localhost:8080)
  2. Optional RViz2 on Laptop (use_rviz:=true)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc_dir = get_package_share_directory('amr_assembly_description')
    default_rviz = os.path.join(desc_dir, 'rviz', 'amr_assembly_description.rviz')

    map_id = LaunchConfiguration('map_id')
    http_port = LaunchConfiguration('http_port')
    serial_number = LaunchConfiguration('serial_number')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')

    dashboard = Node(
        package='amr_fleet',
        executable='dashboard_server',
        name='amr_dashboard_server',
        parameters=[{
            'map_id': map_id,
            'http_port': http_port,
            'serial_number': serial_number,
        }],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        condition=IfCondition(use_rviz),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('map_id', default_value='cabin1',
                              description='Default map ID for dashboard & hybrid graph'),
        DeclareLaunchArgument('http_port', default_value='8080',
                              description='Web dashboard HTTP port'),
        DeclareLaunchArgument('serial_number', default_value='ADAM-AMR-001'),
        DeclareLaunchArgument('use_rviz', default_value='false',
                              description='Optionally launch RViz2 on laptop for deep debugging'),
        DeclareLaunchArgument('rviz_config', default_value=default_rviz),

        dashboard,
        rviz,
    ])
