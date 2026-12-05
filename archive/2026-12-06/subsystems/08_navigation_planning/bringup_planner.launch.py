#!/usr/bin/env python3
"""
Subsystem 08: Navigation Planner Isolated Bringup Launch File.
Launches local_planner_node and task_state_machine_node.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    max_v_arg = DeclareLaunchArgument(
        'max_v',
        default_value='0.6',
        description='Maximum linear velocity in m/s'
    )

    max_w_arg = DeclareLaunchArgument(
        'max_w',
        default_value='1.2',
        description='Maximum angular velocity in rad/s'
    )

    local_planner_node = Node(
        package='igvc_planning',
        executable='local_planner_node',
        name='local_planner_node',
        output='screen',
        parameters=[{
            'k_att': 1.2,
            'k_rep': 2.8,
            'd_rep_influence': 1.8,
            'max_v': LaunchConfiguration('max_v'),
            'max_w': LaunchConfiguration('max_w'),
            'goal_tolerance': 0.20,
            'track_width': 0.58
        }]
    )

    state_machine_node = Node(
        package='igvc_planning',
        executable='task_state_machine_node',
        name='task_state_machine_node',
        output='screen'
    )

    return LaunchDescription([
        max_v_arg,
        max_w_arg,
        local_planner_node,
        state_machine_node
    ])
