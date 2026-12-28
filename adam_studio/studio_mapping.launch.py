"""Mapping mode for ADAM Studio (the LiDAR and motors are already running): the team's own mapping launch, plus the E-stop mux
and the web dashboard, so a new map can be driven and watched from the browser.
Nothing in ~/amr_ws is changed; this file only includes what is already there."""
import os

from ament_index_python.packages import get_package_share_directory, get_packages_with_prefixes
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

MAP_ID = 'new_map_in_progress'


def generate_launch_description():
    nav = os.path.join(get_package_share_directory('amr_nav'), 'launch')
    pkgs = get_packages_with_prefixes()

    # The controller must go through the mux (cmd_vel_teleop), so it is started here
    # and switched off inside mapping.launch.py.
    pad = []
    if 'joy' in pkgs and 'teleop_twist_joy' in pkgs:
        pad.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav, 'ps5_teleop.launch.py')),
            launch_arguments={'cmd_vel_topic': '/cmd_vel_teleop'}.items()))

    return LaunchDescription(pad + [
        Node(package='amr_fleet', executable='cmd_vel_mux', name='cmd_vel_mux', output='screen'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav, 'mapping.launch.py')),
            launch_arguments={'use_rviz': 'false', 'use_teleop': 'false',
                              'launch_bringup': 'false'}.items()),
        TimerAction(period=2.5, actions=[Node(
            package='amr_fleet', executable='vda5050_bridge', name='vda5050_bridge',
            parameters=[{'map_id': MAP_ID}], output='screen')]),
        TimerAction(period=3.0, actions=[Node(
            package='amr_fleet', executable='dashboard_server', name='amr_dashboard_server',
            parameters=[{'map_id': MAP_ID, 'http_port': 8080}], output='screen')]),
    ])
