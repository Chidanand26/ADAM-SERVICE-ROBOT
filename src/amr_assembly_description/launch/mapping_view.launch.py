import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('amr_assembly_description')
    slam_pkg = get_package_share_directory('slam_toolbox')
    slam_params = os.path.join(pkg, 'config', 'mapper_params_online_async.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'mapping.rviz')
    use_rviz = LaunchConfiguration('use_rviz')

    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='Launch RViz2 for live map view'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(slam_pkg, 'launch', 'online_async_launch.py')),
            launch_arguments={
                'slam_params_file': slam_params,
                'use_sim_time': 'false',
                'autostart': 'true',
            }.items()),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
             condition=IfCondition(use_rviz), output='screen'),
    ])
