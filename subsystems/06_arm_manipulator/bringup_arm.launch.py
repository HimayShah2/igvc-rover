#!/usr/bin/env python3
"""
Subsystem 06: Arm Manipulator Isolated Bringup Launch File.
Launches arm_manipulator_node and arm_ik_solver_node.
"""

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    ik_solver_node = Node(
        package='igvc_control',
        executable='arm_ik_solver_node',
        name='arm_ik_solver_node',
        output='screen'
    )

    arm_manipulator_node = Node(
        package='igvc_control',
        executable='arm_manipulator_node',
        name='arm_manipulator_node',
        output='screen'
    )

    return LaunchDescription([
        ik_solver_node,
        arm_manipulator_node
    ])
