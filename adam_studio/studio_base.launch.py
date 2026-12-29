"""LiDAR and motors with the wheel sizes from the Calibration tab. The same four programs as the team's
amr_assembly_description/bringup.launch.py, and only used when the wheel sizes differ from it."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    with open(os.path.join(get_package_share_directory('amr_assembly_description'),
                           'urdf', 'amr_assembly_description.urdf')) as f:
        urdf = f.read()

    def number(name):
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    return LaunchDescription([
        DeclareLaunchArgument('wheel_radius'),
        DeclareLaunchArgument('wheel_separation'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str)}], output='screen'),
        Node(package='amr_base', executable='base_node',
             parameters=[{'port': '/dev/esp32', 'wheel_radius': number('wheel_radius'),
                          'wheel_separation': number('wheel_separation')}], output='screen'),
        Node(package='amr_base', executable='scan_filter',
             parameters=[{'input_topic': 'scan_raw', 'output_topic': 'scan'}], output='screen'),
        TimerAction(period=1.0, actions=[Node(
            package='sllidar_ros2', executable='sllidar_node',
            parameters=[{'serial_port': '/dev/rplidar', 'serial_baudrate': 115200,
                         'frame_id': 'laser_frame', 'angle_compensate': True}],
            remappings=[('scan', 'scan_raw')], respawn=True, respawn_delay=2.0, output='screen')]),
    ])
