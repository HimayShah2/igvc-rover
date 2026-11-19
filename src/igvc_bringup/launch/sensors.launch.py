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

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock if true'
    )

    # 1. RPLiDAR Driver Node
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
        rplidar_node,
        camera_node,
        lidar_obstacle_node,
        dynamic_obstacle_node
    ])
