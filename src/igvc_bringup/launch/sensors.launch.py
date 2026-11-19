import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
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

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock if true'
    )

    imu_source_arg = DeclareLaunchArgument(
        'imu_source',
        default_value='serial',
        description='Source of IMU data: serial (ESP32 bridge) or i2c (RPi 5 direct hardware I2C)'
    )

    lidar_driver_arg = DeclareLaunchArgument(
        'lidar_driver',
        default_value='sllidar',
        description='LiDAR driver package: sllidar (official Slamtec sllidar_ros2) or rplidar (legacy rplidar_ros)'
    )

    # BNO085 Direct I2C Driver Node (active when imu_source == 'i2c')
    bno085_i2c_node = Node(
        package='igvc_localization',
        executable='bno085_i2c_node',
        name='bno085_i2c_node',
        output='screen',
        parameters=[LaunchConfiguration('params_file')],
        condition=LaunchConfigurationEquals('imu_source', 'i2c'),
        respawn=True,
        respawn_delay=2.0
    )

    # 1a. Slamtec Official Modern ROS 2 Driver (sllidar_ros2)
    sllidar_node = Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        output='screen',
        parameters=[LaunchConfiguration('params_file'), {
            'channel_type': 'serial',
            'serial_port': '/dev/ttyRPLIDAR',
            'serial_baudrate': 460800,
            'frame_id': 'lidar_link',
            'inverted': False,
            'angle_compensate': True,
            'scan_mode': 'Standard',
            'scan_frequency': 10.0
        }],
        condition=LaunchConfigurationEquals('lidar_driver', 'sllidar'),
        respawn=True,
        respawn_delay=2.0
    )

    # 1b. Legacy RPLiDAR Driver Fallback (rplidar_ros)
    rplidar_node = Node(
        package='rplidar_ros',
        executable='rplidar_node',
        name='rplidar_driver',
        output='screen',
        parameters=[LaunchConfiguration('params_file'), {
            'channel_type': 'serial',
            'serial_port': '/dev/ttyRPLIDAR',
            'serial_baudrate': 460800,
            'frame_id': 'lidar_link',
            'inverted': False,
            'angle_compensate': True,
            'scan_mode': 'Standard'
        }],
        condition=LaunchConfigurationEquals('lidar_driver', 'rplidar'),
        respawn=True,
        respawn_delay=2.0
    )

    # 2. Camera Perception Node (QR / AprilTag / Obstacle perception)
    camera_node = Node(
        package='igvc_perception',
        executable='camera_node',
        name='camera_node',
        output='screen',
        parameters=[LaunchConfiguration('params_file')],
        respawn=True,
        respawn_delay=2.0
    )

    # 3. LiDAR Obstacle Clustering Node
    lidar_obstacle_node = Node(
        package='igvc_perception',
        executable='lidar_obstacle_node',
        name='lidar_obstacle_node',
        output='screen',
        parameters=[LaunchConfiguration('params_file')]
    )

    # 4. Dynamic Obstacle Tracking Node
    dynamic_obstacle_node = Node(
        package='igvc_perception',
        executable='dynamic_obstacle_node',
        name='dynamic_obstacle_node',
        output='screen',
        parameters=[LaunchConfiguration('params_file')]
    )

    return LaunchDescription([
        params_arg,
        use_sim_time_arg,
        imu_source_arg,
        lidar_driver_arg,
        sllidar_node,
        rplidar_node,
        bno085_i2c_node,
        camera_node,
        lidar_obstacle_node,
        dynamic_obstacle_node
    ])
