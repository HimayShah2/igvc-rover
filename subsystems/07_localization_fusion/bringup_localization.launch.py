#!/usr/bin/env python3
"""
Subsystem 07: Localization Isolated Bringup Launch File.
Launches pose_estimator_node, slip_detector_node, and checkpoint_correction_node.
"""

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pose_estimator_node = Node(
        package='igvc_localization',
        executable='pose_estimator_node',
        name='pose_estimator_node',
        output='screen',
        parameters=[{
            'wheel_radius': 0.10,
            'encoder_cpr': 39524,
            'publish_rate': 50.0,
            'odom_frame': 'odom',
            'base_frame': 'base_link'
        }]
    )

    slip_detector_node = Node(
        package='igvc_localization',
        executable='slip_detector_node',
        name='slip_detector_node',
        output='screen'
    )

    checkpoint_node = Node(
        package='igvc_localization',
        executable='checkpoint_correction_node',
        name='checkpoint_correction_node',
        output='screen'
    )

    return LaunchDescription([
        pose_estimator_node,
        slip_detector_node,
        checkpoint_node
    ])
