#!/usr/bin/env python3
"""
Subsystem 02: Motor Drive Isolated Bringup Launch File.
Launches ONLY the serial_bridge_node configured for motor communication.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    motor_port_arg = DeclareLaunchArgument(
        'motor_port',
        default_value='/dev/esp32_motors',
        description='Serial port for ESP32 Motor Controller'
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
            'motor_port': LaunchConfiguration('motor_port'),
            'imu_port': '/dev/null',  # Isolated: do not open IMU port in this stage
            'baud_rate': LaunchConfiguration('baud_rate')
        }]
    )

    return LaunchDescription([
        motor_port_arg,
        baud_rate_arg,
        motor_bridge_node
    ])
