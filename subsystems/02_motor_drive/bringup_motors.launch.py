#!/usr/bin/env python3
"""
Subsystem 02: Motor Drive Isolated Bringup Launch File.
Launches ONLY the serial_bridge_node on the Arduino Mega link (motors, IMU frames off).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    port_arg = DeclareLaunchArgument(
        'port',
        default_value='/dev/ttyMEGA',
        description='Serial port of the Arduino Mega'
    )
    
    baud_rate_arg = DeclareLaunchArgument(
        'baud_rate',
        default_value='115200',
        description='Baud rate for serial communication'
    )

    motor_bridge_node = Node(
        package='igvc_control',
        executable='serial_bridge_node',
        name='motor_bridge_node',
        output='screen',
        parameters=[{
            'port': LaunchConfiguration('port'),
            'enable_imu_serial': False,  # Isolated: do not publish /imu/data in this stage
            'baud_rate': LaunchConfiguration('baud_rate')
        }]
    )

    return LaunchDescription([
        port_arg,
        baud_rate_arg,
        motor_bridge_node
    ])
