#!/usr/bin/env python3
"""
Headless Raspberry Pi Launch File for ADAM Service Robot.

Runs ONLY lightweight robot-side runtime:
  1. Hardware bringup (robot_state_publisher, amr_base, scan_filter, sllidar_node)
  2. PS5 DualSense teleop -> /cmd_vel_teleop
  3. Safety cmd_vel_mux (E-Stop & manual teleop always override Nav2) -> /cmd_vel
  4. Lightweight Pi-tuned Nav2 (nav2_params_pi.yaml) -> cmd_vel_mux_nav
  5. VDA5050 v2.0.0 Execution Bridge + Health Monitor
  6. Optional Web Dashboard (off by default; set launch_dashboard:=true for browser-only mode)
"""

import os

from ament_index_python.packages import get_package_share_directory, get_packages_with_prefixes
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build_nodes(context):
    amr_nav_dir = get_package_share_directory('amr_nav')
    desc_dir = get_package_share_directory('amr_assembly_description')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    available_packages = get_packages_with_prefixes()

    map_path_val = LaunchConfiguration('map').perform(context)
    map_id_val = LaunchConfiguration('map_id').perform(context)
    if not map_id_val or map_id_val == 'auto':
        map_id_val = os.path.splitext(os.path.basename(map_path_val))[0] or 'cabin1'

    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    launch_bringup = LaunchConfiguration('launch_bringup')
    use_teleop = LaunchConfiguration('use_teleop')
    launch_dashboard = LaunchConfiguration('launch_dashboard')
    http_port = LaunchConfiguration('http_port')
    mqtt_enabled = LaunchConfiguration('mqtt_enabled')
    mqtt_host = LaunchConfiguration('mqtt_host')
    mqtt_port = LaunchConfiguration('mqtt_port')
    serial_number = LaunchConfiguration('serial_number')

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(desc_dir, 'launch', 'bringup.launch.py')
        ),
        condition=IfCondition(launch_bringup),
    )

    teleop_actions = []
    if 'joy' in available_packages and 'teleop_twist_joy' in available_packages:
        teleop_actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(amr_nav_dir, 'launch', 'ps5_teleop.launch.py')
                ),
                launch_arguments={'cmd_vel_topic': '/cmd_vel_teleop'}.items(),
                condition=IfCondition(use_teleop),
            )
        )

    cmd_vel_mux = Node(
        package='amr_fleet',
        executable='cmd_vel_mux',
        name='cmd_vel_mux',
        output='screen',
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'map': map_file,
            'params_file': params_file,
            'use_sim_time': 'false',
            'autostart': autostart,
            'use_composition': 'False',
            'use_keepout_zones': 'false',
            'use_speed_zones': 'false',
        }.items(),
    )

    vda_bridge = Node(
        package='amr_fleet',
        executable='vda5050_bridge',
        name='vda5050_bridge',
        parameters=[{
            'map_id': map_id_val,
            'serial_number': serial_number,
            'mqtt_enabled': mqtt_enabled,
            'mqtt_host': mqtt_host,
            'mqtt_port': mqtt_port,
        }],
        output='screen',
    )

    dashboard = Node(
        package='amr_fleet',
        executable='dashboard_server',
        name='amr_dashboard_server',
        parameters=[{
            'map_id': map_id_val,
            'http_port': http_port,
            'serial_number': serial_number,
        }],
        condition=IfCondition(launch_dashboard),
        output='screen',
    )

    return [
        bringup,
        *teleop_actions,
        cmd_vel_mux,
        TimerAction(period=2.0, actions=[nav2]),
        TimerAction(period=2.5, actions=[vda_bridge]),
        TimerAction(period=3.0, actions=[dashboard]),
    ]


def generate_launch_description():
    amr_nav_dir = get_package_share_directory('amr_nav')
    default_map = os.path.join(amr_nav_dir, 'maps', 'cabin1.yaml')
    default_params = os.path.join(amr_nav_dir, 'config', 'nav2_params_pi.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map,
                              description='Full path to map YAML file'),
        DeclareLaunchArgument('map_id', default_value='auto',
                              description='Semantic map ID (auto derives from map filename)'),
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='Nav2 params YAML (defaults to Pi lightweight profile)'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('launch_bringup', default_value='true'),
        DeclareLaunchArgument('use_teleop', default_value='true'),
        DeclareLaunchArgument('launch_dashboard', default_value='false',
                              description='Set true to host web UI on Pi when laptop has no ROS 2'),
        DeclareLaunchArgument('http_port', default_value='8080'),
        DeclareLaunchArgument('mqtt_enabled', default_value='false'),
        DeclareLaunchArgument('mqtt_host', default_value='localhost'),
        DeclareLaunchArgument('mqtt_port', default_value='1883'),
        DeclareLaunchArgument('serial_number', default_value='ADAM-AMR-001'),

        OpaqueFunction(function=_build_nodes),
    ])
