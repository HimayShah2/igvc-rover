"""Hardware-only bench bring-up launch file (starts real drivers + serial bridge, NO Gazebo)."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_bringup = get_package_share_directory('igvc_bringup')
    default_params = os.path.join(pkg_bringup, 'config', 'rover_params.yaml')

    params_arg = DeclareLaunchArgument('params_file', default_value=default_params)
    imu_source_arg = DeclareLaunchArgument(
        'imu_source',
        default_value='serial',
        description='Single IMU source for /imu/data: serial, bno08x_driver, or i2c',
    )
    motor_port_arg = DeclareLaunchArgument('motor_port', default_value='/dev/esp32_motor_a')
    arm_port_arg = DeclareLaunchArgument('arm_port', default_value='/dev/esp32_arm')
    imu_port_arg = DeclareLaunchArgument('imu_port', default_value='/dev/esp32_imu')
    single_port_arg = DeclareLaunchArgument('single_port', default_value='true',
                                            description='true: one Arduino Mega carries every frame (mega_port); false: legacy three ESP32 ports')
    mega_port_arg = DeclareLaunchArgument('mega_port', default_value='/dev/ttyMEGA')
    lidar_port_arg = DeclareLaunchArgument('lidar_port', default_value='/dev/ttyRPLIDAR')
    enable_lidar_arg = DeclareLaunchArgument('enable_lidar', default_value='true')
    enable_camera_arg = DeclareLaunchArgument('enable_camera', default_value='false')

    serial_bridge = Node(
        package='igvc_control',
        executable='serial_bridge_node',
        name='serial_bridge_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'motor_port': LaunchConfiguration('motor_port'),
                'arm_port': LaunchConfiguration('arm_port'),
                'imu_port': LaunchConfiguration('imu_port'),
                'single_port': PythonExpression(["'", LaunchConfiguration('single_port'), "' == 'true'"]),
                'port': LaunchConfiguration('mega_port'),
                'enable_imu_serial': PythonExpression(
                    ["'", LaunchConfiguration('imu_source'), "' == 'serial'"]
                ),
            },
        ],
    )

    sllidar = Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'channel_type': 'serial',
                'serial_port': LaunchConfiguration('lidar_port'),
                'serial_baudrate': 460800,
                'frame_id': 'lidar_link',
                'angle_compensate': True,
                'scan_mode': 'Standard',
                'scan_frequency': 10.0,
            },
        ],
        condition=IfCondition(LaunchConfiguration('enable_lidar')),
    )

    camera_ros = Node(
        package='camera_ros',
        executable='camera_node',
        name='camera_driver_node',
        output='screen',
        parameters=[{'width': 640, 'height': 480, 'format': 'RGB888'}],
        condition=IfCondition(LaunchConfiguration('enable_camera')),
    )

    bno08x_driver = Node(
        package='bno08x_driver',
        executable='bno08x_driver',
        name='bno08x_driver',
        output='screen',
        remappings=[('/imu', '/imu/data')],
        condition=LaunchConfigurationEquals('imu_source', 'bno08x_driver'),
    )

    bno085_i2c = Node(
        package='igvc_localization',
        executable='bno085_i2c_node',
        name='bno085_i2c_node',
        output='screen',
        condition=LaunchConfigurationEquals('imu_source', 'i2c'),
    )

    return LaunchDescription([
        params_arg,
        imu_source_arg,
        motor_port_arg,
        arm_port_arg,
        imu_port_arg,
        single_port_arg,
        mega_port_arg,
        lidar_port_arg,
        enable_lidar_arg,
        enable_camera_arg,
        serial_bridge,
        sllidar,
        camera_ros,
        bno08x_driver,
        bno085_i2c,
    ])
