#!/usr/bin/env python3
"""
Subsystem 05: Camera Vision Isolated Bringup Launch File.
Launches camera_node with annotated debug stream output.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    device_id_arg = DeclareLaunchArgument(
        'device_id',
        default_value='0',
        description='V4L2 Video device index (e.g. 0 for /dev/video0)'
    )

    publish_debug_arg = DeclareLaunchArgument(
        'publish_debug_image',
        default_value='true',
        description='Publish annotated debug visualization stream'
    )

    # 1. Perception Node (Computer Vision Pipeline)
    camera_node = Node(
        package='igvc_perception',
        executable='camera_node',
        name='camera_node',
        output='screen',
        parameters=[{
            'enable_sign_detection': True,
            'publish_debug_image': LaunchConfiguration('publish_debug_image'),
            'enable_consensus_filter': True,
            'consensus_window_size': 5,
            'enable_homography_warp': True,
            'camera_focal_length_px': 550.0
        }]
    )

    return LaunchDescription([
        device_id_arg,
        publish_debug_arg,
        camera_node
    ])
