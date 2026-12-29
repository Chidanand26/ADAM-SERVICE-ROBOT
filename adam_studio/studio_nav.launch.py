"""Navigation for ADAM Studio (the LiDAR and motors are already running). The same parts as the team's
pi_robot.launch.py, except that trips are run by studio_bridge.py. Nothing in ~/amr_ws is changed."""
import os
import sys

from ament_index_python.packages import get_package_share_directory, get_packages_with_prefixes
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    nav = get_package_share_directory('amr_nav')
    pkgs = get_packages_with_prefixes()
    map_id = LaunchConfiguration('map_id')

    pad = []
    if 'joy' in pkgs and 'teleop_twist_joy' in pkgs:
        pad.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav, 'launch', 'ps5_teleop.launch.py')),
            launch_arguments={'cmd_vel_topic': '/cmd_vel_teleop'}.items()))

    return LaunchDescription([
        DeclareLaunchArgument('map'),
        DeclareLaunchArgument('map_id'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(nav, 'config', 'nav2_params_pi.yaml')),
    ] + pad + [
        Node(package='amr_fleet', executable='cmd_vel_mux', name='cmd_vel_mux', output='screen'),
        TimerAction(period=2.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')),
            launch_arguments={'map': LaunchConfiguration('map'), 'params_file': LaunchConfiguration('params_file'),
                              'use_sim_time': 'false', 'autostart': 'true', 'use_composition': 'False',
                              'use_keepout_zones': 'false', 'use_speed_zones': 'false'}.items())]),
        TimerAction(period=2.5, actions=[Node(
            executable=sys.executable, arguments=[os.path.join(HERE, 'studio_bridge.py')], name='vda5050_bridge',
            parameters=[{'map_id': map_id}], output='screen')]),
        TimerAction(period=3.0, actions=[Node(
            package='amr_fleet', executable='dashboard_server', name='amr_dashboard_server',
            parameters=[{'map_id': map_id, 'http_port': 8080}], output='screen')]),
    ])
