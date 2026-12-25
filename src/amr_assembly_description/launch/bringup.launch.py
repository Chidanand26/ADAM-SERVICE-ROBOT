import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('amr_assembly_description')
    with open(os.path.join(pkg, 'urdf', 'amr_assembly_description.urdf')) as f:
        robot_description = f.read()

    sllidar_node = Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        parameters=[{
            'serial_port': '/dev/rplidar',
            'serial_baudrate': 115200,
            'frame_id': 'laser_frame',
            'angle_compensate': True,
        }],
        remappings=[('scan', 'scan_raw')],
        respawn=True,
        respawn_delay=2.0,
        output='screen',
    )

    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}], output='screen'),
        Node(package='amr_base', executable='base_node',
             parameters=[{'port': '/dev/esp32', 'wheel_radius': 0.070, 'wheel_separation': 0.470}],
             output='screen'),
        Node(package='amr_base', executable='scan_filter',
             parameters=[{'input_topic': 'scan_raw', 'output_topic': 'scan'}],
             output='screen'),
        # Stagger LiDAR start and auto-respawn on transient USB/serial timeouts
        TimerAction(period=1.0, actions=[sllidar_node]),
    ])
