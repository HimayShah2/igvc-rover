#!/usr/bin/env python3
"""
Subsystem 04: RPLiDAR Isolated Bringup Launch File.
Launches sllidar_ros2 + lidar_obstacle_node with configurable scan angle parameters.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/rplidar',
        description='Serial port for RPLiDAR'
    )

    serial_baudrate_arg = DeclareLaunchArgument(
        'serial_baudrate',
        default_value='460800',
        description='Baud rate (460800 for C1/M1/R2, 256000 for A1/A2/A3)'
    )

    min_angle_arg = DeclareLaunchArgument(
        'min_angle_deg',
        default_value='-180.0',
        description='Lower angle cutoff in degrees (-180.0 to 180.0)'
    )

    max_angle_arg = DeclareLaunchArgument(
        'max_angle_deg',
        default_value='180.0',
        description='Upper angle cutoff in degrees (-180.0 to 180.0)'
    )

    fov_deg_arg = DeclareLaunchArgument(
        'scan_fov_deg',
        default_value='360.0',
        description='Total horizontal FOV in degrees (30.0 to 360.0)'
    )

    # 1. Official Slamtec sllidar_ros2 Node
    sllidar_node = Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        output='screen',
        parameters=[{
            'channel_type': 'serial',
            'serial_port': LaunchConfiguration('serial_port'),
            'serial_baudrate': LaunchConfiguration('serial_baudrate'),
            'frame_id': 'laser_frame',
            'inverted': False,
            'angle_compensate': True,
            'scan_mode': 'Standard'
        }]
    )

    # 2. Euclidean Clustering & Polar-to-Cartesian Obstacle Detector Node
    lidar_obstacle_node = Node(
        package='igvc_perception',
        executable='lidar_obstacle_node',
        name='lidar_obstacle_node',
        output='screen',
        parameters=[{
            'gap_threshold': 0.25,
            'min_cluster_points': 3,
            'min_range': 0.15,
            'max_range': 8.0,
            'scan_fov_deg': LaunchConfiguration('scan_fov_deg'),
            'min_angle_deg': LaunchConfiguration('min_angle_deg'),
            'max_angle_deg': LaunchConfiguration('max_angle_deg')
        }]
    )

    return LaunchDescription([
        serial_port_arg,
        serial_baudrate_arg,
        min_angle_arg,
        max_angle_arg,
        fov_deg_arg,
        sllidar_node,
        lidar_obstacle_node
    ])
