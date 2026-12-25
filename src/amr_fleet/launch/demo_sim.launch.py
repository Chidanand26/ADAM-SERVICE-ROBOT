#!/usr/bin/env python3
"""
All-in-One Simulation Demo Launch File (Runs completely on Laptop without Pi/ESP32/LiDAR).

Starts:
  - robot_state_publisher (URDF)
  - sim_robot_odometry (differential-drive kinematics on /cmd_vel)
  - map_raycast_sim (raycasts virtual LiDAR against loaded /map)
  - cmd_vel_mux (safety priority arbiter)
  - Nav2 (AMCL + map_server + RegulatedPurePursuit + costmaps + collision_monitor)
  - vda5050_bridge (VDA5050 v2.0.0 engine)
  - dashboard_server (http://localhost:8080)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build_nodes(context):
    desc_dir = get_package_share_directory('amr_assembly_description')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    with open(os.path.join(desc_dir, 'urdf', 'amr_assembly_description.urdf'), 'r', encoding='utf-8') as f:
        robot_description = f.read()

    default_rviz = os.path.join(desc_dir, 'rviz', 'amr_assembly_description.rviz')

    map_path_val = LaunchConfiguration('map').perform(context)
    map_id_val = LaunchConfiguration('map_id').perform(context)
    if not map_id_val or map_id_val == 'auto':
        map_id_val = os.path.splitext(os.path.basename(map_path_val))[0] or 'cabin1'

    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    http_port = LaunchConfiguration('http_port')
    use_rviz = LaunchConfiguration('use_rviz')

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='screen',
    )

    sim_odom = Node(
        package='amr_assembly_description',
        executable='sim_robot_odometry.py',
        name='sim_robot_odometry',
        output='screen',
    )

    sim_lidar = Node(
        package='amr_fleet',
        executable='map_raycast_sim',
        name='map_raycast_sim',
        output='screen',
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
            'autostart': 'true',
            'use_composition': 'False',
        }.items(),
    )

    vda_bridge = Node(
        package='amr_fleet',
        executable='vda5050_bridge',
        name='vda5050_bridge',
        parameters=[{'map_id': map_id_val}],
        output='screen',
    )

    dashboard = Node(
        package='amr_fleet',
        executable='dashboard_server',
        name='amr_dashboard_server',
        parameters=[{'map_id': map_id_val, 'http_port': http_port}],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', default_rviz],
        condition=IfCondition(use_rviz),
        output='screen',
    )

    return [
        rsp,
        sim_odom,
        sim_lidar,
        cmd_vel_mux,
        TimerAction(period=1.5, actions=[nav2]),
        TimerAction(period=2.5, actions=[vda_bridge, dashboard]),
        TimerAction(period=3.5, actions=[rviz]),
    ]


def generate_launch_description():
    amr_nav_dir = get_package_share_directory('amr_nav')
    default_map = os.path.join(amr_nav_dir, 'maps', 'cabin1.yaml')
    default_params = os.path.join(amr_nav_dir, 'config', 'nav2_params_pi.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('map_id', default_value='auto'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('http_port', default_value='8080'),
        DeclareLaunchArgument('use_rviz', default_value='false'),

        OpaqueFunction(function=_build_nodes),
    ])
