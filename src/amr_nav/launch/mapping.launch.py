#!/usr/bin/env python3
"""
Single-command SLAM mapping launch file for AMR on ROS 2 Lyrical.

Starts together:
  1. Robot bringup (robot_state_publisher, amr_base + IMU, scan_filter, sllidar_node)
  2. PS5 DualSense Bluetooth teleop (in parallel, optional via use_teleop:=true)
  3. SLAM Toolbox (online async, use_sim_time:=false, autostart:=true)
  4. RViz2 (mapping.rviz, optional via use_rviz:=true)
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
    slam_dir = get_package_share_directory('slam_toolbox')
    available_packages = get_packages_with_prefixes()

    slam_params = os.path.join(desc_dir, 'config', 'mapper_params_online_async.yaml')
    rviz_config = os.path.join(desc_dir, 'rviz', 'mapping.rviz')

    use_teleop = LaunchConfiguration('use_teleop')
    use_rviz = LaunchConfiguration('use_rviz')
    launch_bringup = LaunchConfiguration('launch_bringup')
    use_sim_time = LaunchConfiguration('use_sim_time')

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

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_dir, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'slam_params_file': slam_params,
            'use_sim_time': use_sim_time,
            'autostart': 'true',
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
        DeclareLaunchArgument('launch_bringup', default_value='true',
                              description='Launch robot bringup (base, IMU, LiDAR, scan_filter, TF)'),
        DeclareLaunchArgument('use_teleop', default_value='true',
                              description='Launch PS5 DualSense Bluetooth teleop in parallel'),
        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='Launch RViz2 with mapping.rviz'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use simulation clock if true'),

        bringup,
        *teleop_actions,
        TimerAction(period=2.0, actions=[slam]),
        TimerAction(period=3.0, actions=[rviz]),
    ])
