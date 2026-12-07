import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('igvc_description')
    xacro_file = os.path.join(pkg_share, 'urdf', 'rover.urdf.xacro')
    rviz_config = os.path.join(pkg_share, 'rviz', 'rover.rviz')

    robot_description = {'robot_description': ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro_file, ' with_arm:=', LaunchConfiguration('with_arm'), ' with_down_camera:=', LaunchConfiguration('with_down_camera')]), **{'value_type': str})}

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false', description='true = also start rviz2 (needs a display; off by default on the headless Pi)'),
        DeclareLaunchArgument('with_arm', default_value='false', description='false = the model has no manipulator (real rover default: arm_enabled false)'),
        DeclareLaunchArgument('with_down_camera', default_value='false', description='false = the model has no downward front camera (camera_down_link)'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[robot_description],
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
        ),
    ])
