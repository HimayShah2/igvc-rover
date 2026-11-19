import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('igvc_bringup')
    default_params_file = os.path.join(pkg_share, 'config', 'rover_params.yaml')

    params_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='Full path to the ROS 2 parameters YAML file'
    )

    joy_dev_arg = DeclareLaunchArgument(
        'joy_dev_id',
        default_value='0',
        description='Linux joystick device index (0 for /dev/input/js0)'
    )

    # 1. Joy driver node
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        parameters=[{
            'device_id': LaunchConfiguration('joy_dev_id'),
            'deadzone': 0.05,
            'autorepeat_rate': 20.0
        }],
        output='screen'
    )

    # 2. Teleop twist joy node
    teleop_twist_joy_node = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_twist_joy_node',
        parameters=[LaunchConfiguration('params_file'), {
            'axis_linear.x': 1,
            'scale_linear.x': 1.0,
            'scale_linear_turbo.x': 1.5,
            'axis_angular.yaw': 3,
            'scale_angular.yaw': 1.0,
            'enable_button': 4,        # LB button to enable drive
            'enable_turbo_button': 5   # RB button for turbo speed
        }],
        remappings=[('/cmd_vel', '/cmd_vel')],
        output='screen'
    )

    return LaunchDescription([
        params_arg,
        joy_dev_arg,
        joy_node,
        teleop_twist_joy_node
    ])
