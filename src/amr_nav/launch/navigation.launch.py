#!/usr/bin/env python3
"""
Navigation launch file for AMR on ROS 2 Lyrical.

Starts robot bringup (robot_state_publisher, amr_base, sllidar_ros2, scan_filter),
PS5 DualSense Bluetooth teleop (in parallel), Nav2 (AMCL + map_server +
planner/controller/etc.), and RViz2 using the saved cabin1 map by default.
"""

import os

from ament_index_python.packages import get_package_share_directory, get_packages_with_prefixes
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    amr_nav_dir = get_package_share_directory('amr_nav')
    desc_dir = get_package_share_directory('amr_assembly_description')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    available_packages = get_packages_with_prefixes()

    default_map = os.path.join(amr_nav_dir, 'maps', 'cabin1.yaml')
    default_params = os.path.join(amr_nav_dir, 'config', 'nav2_params.yaml')
    default_rviz = os.path.join(desc_dir, 'rviz', 'amr_assembly_description.rviz')

    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    launch_bringup = LaunchConfiguration('launch_bringup')
    use_teleop = LaunchConfiguration('use_teleop')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    use_keepout_zones = LaunchConfiguration('use_keepout_zones')
    use_speed_zones = LaunchConfiguration('use_speed_zones')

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
                condition=IfCondition(use_teleop),
            )
        )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'map': map_file,
            'params_file': params_file,
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'use_composition': 'False',
            'use_keepout_zones': use_keepout_zones,
            'use_speed_zones': use_speed_zones,
        }.items(),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_rviz),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map,
                              description='Full path to map YAML file'),
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='Full path to Nav2 params YAML file'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use simulation clock if true'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Automatically activate Nav2 lifecycle nodes'),
        DeclareLaunchArgument('launch_bringup', default_value='true',
                              description='Also launch robot_state_publisher, amr_base, and sllidar'),
        DeclareLaunchArgument('use_teleop', default_value='true',
                              description='Launch PS5 DualSense Bluetooth teleop in parallel'),
        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='Launch RViz2 visualization'),
        DeclareLaunchArgument('rviz_config', default_value=default_rviz,
                              description='Full path to RViz2 config file'),
        DeclareLaunchArgument('use_keepout_zones', default_value='false',
                              description='Enable Nav2 keepout filter zone servers'),
        DeclareLaunchArgument('use_speed_zones', default_value='false',
                              description='Enable Nav2 speed filter zone servers'),

        bringup,
        *teleop_actions,
        TimerAction(period=2.0, actions=[nav2]),
        TimerAction(period=3.0, actions=[rviz]),
    ])
