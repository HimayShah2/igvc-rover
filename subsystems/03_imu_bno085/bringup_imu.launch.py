#!/usr/bin/env python3
"""
Subsystem 03: BNO085 IMU Isolated Bringup Launch File.
Launches ONLY the BNO085 driver in isolated mode.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    imu_source_arg = DeclareLaunchArgument(
        'imu_source',
        default_value='serial',
        description='IMU transport: serial (Arduino Mega via serial_bridge_node), bno08x_driver (C++ SH2 I2C), or i2c (Python direct I2C)'
    )

    port_arg = DeclareLaunchArgument(
        'port',
        default_value='/dev/ttyMEGA',
        description='Serial port of the Arduino Mega (it carries the BNO085 frames)'
    )

    # 1. BNO085 on the Arduino Mega, read through serial_bridge_node (default)
    serial_imu_node = Node(
        package='igvc_control',
        executable='serial_bridge_node',
        name='imu_serial_bridge_node',
        output='screen',
        condition=LaunchConfigurationEquals('imu_source', 'serial'),
        parameters=[{
            'port': LaunchConfiguration('port'),
            'baud_rate': 115200
        }]
    )

    # 2. BNO08x Modern C++ SH-2 Driver
    cpp_bno08x_node = Node(
        package='bno08x_driver',
        executable='bno08x_driver',
        name='bno08x_driver',
        output='screen',
        condition=LaunchConfigurationEquals('imu_source', 'bno08x_driver'),
        parameters=[{
            'frame_id': 'imu_link',
            'i2c.enabled': True,
            'i2c.bus': '/dev/i2c-1',
            'i2c.address': '0x4A',
            'publish.imu.enabled': True,
            'publish.imu.rate': 100
        }],
        remappings=[('/bno08x/imu', '/imu/data')]
    )

    # 3. Direct Python I2C Node
    python_i2c_node = Node(
        package='igvc_localization',
        executable='bno085_i2c_node',
        name='bno085_i2c_node',
        output='screen',
        condition=LaunchConfigurationEquals('imu_source', 'i2c'),
        parameters=[{
            'i2c_bus': 1,
            'i2c_address': 0x4A,
            'frame_id': 'imu_link',
            'publish_rate': 100.0
        }]
    )

    return LaunchDescription([
        imu_source_arg,
        port_arg,
        serial_imu_node,
        cpp_bno08x_node,
        python_i2c_node
    ])
