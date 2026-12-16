import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg_share = get_package_share_directory('igvc_bringup')
    default_params_file = os.path.join(pkg_share, 'config', 'rover_params.yaml')

    params_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='Full path to the ROS 2 parameters YAML file'
    )

    arm_enabled_arg = DeclareLaunchArgument(
        'arm_enabled', default_value='false',
        description='true = the manipulator is fitted: start the arm nodes and use the payload stage. Default false (PoC round, no arm)'
    )

    movers_enabled_arg = DeclareLaunchArgument(
        'movers_enabled', default_value='false',
        description='true = treat moving obstacles as movers (wait-and-dash, bands). Default false (PoC round): nothing is a mover, every obstacle is an ordinary LiDAR-memory obstacle'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock if true'
    )

    imu_source_arg = DeclareLaunchArgument(
        'imu_source',
        default_value='bno08x_driver',
        description='Source of IMU data: bno08x_driver (default: C++ SH2 I2C driver on the Pi I2C, game rotation vector), i2c (Python direct I2C), or serial (Arduino Mega 0x20 frame, only with IMU_ENABLE 1 firmware)'
    )

    enable_lidar_arg = DeclareLaunchArgument(
        'enable_lidar',
        default_value='true',
        description='Start the stock sllidar_ros2 driver for RPLiDAR'
    )

    enable_camera_driver_arg = DeclareLaunchArgument(
        'enable_camera_driver',
        default_value='false',
        description='Start camera_ros (libcamera) CSI-2 driver for RPi Camera Module 3 (off by default in sim)'
    )

    top_camera_usb_arg = DeclareLaunchArgument(
        'top_camera_usb', default_value='false',
        description='true = the TOP camera (signs / lights / QR) is a USB webcam: start v4l2_camera on /camera/image_raw instead of camera_ros (CSI). '
                    'Use it together with enable_camera_driver:=false. Needs ros-jazzy-v4l2-camera. Never run on hardware (2026-12-08)'
    )
    top_camera_device_arg = DeclareLaunchArgument(
        'top_camera_device', default_value='/dev/video_top',
        description='Device node of the top USB camera (udev alias per webcam: see docs/real_rover/DEPLOY.md section 3b)'
    )

    compress_camera_arg = DeclareLaunchArgument(
        'compress_camera', default_value='true',
        description='Start the image_transport republisher that makes /camera/image_annotated/compressed (JPEG) from /camera/image_annotated. '
                    'Raw 640x360 BGR is about 7 MB/s: too heavy for Wi-Fi, so the tuning GUI on a laptop prefers the compressed topic (added 2026-12-06, user OK)'
    )
    jpeg_quality_arg = DeclareLaunchArgument(
        'camera_jpeg_quality', default_value='80', description='JPEG quality 1..100 of /camera/image_annotated/compressed (lower = smaller, blurrier)'
    )

    lane_enabled_arg = DeclareLaunchArgument(
        'lane_enabled', default_value='true',
        description='false = camera_node runs no lane code (no /lane_offset). rover_bringup.launch.py passes its own value (default false there)'
    )

    down_camera_arg = DeclareLaunchArgument(
        'down_camera', default_value='false',
        description='true = a second USB webcam looks DOWN at the ground ahead of the nose (tape / lane only): start its v4l2_camera driver on '
                    '/camera_down/image_raw and the JPEG copy /camera_down/image_raw/compressed. Default false until the camera is fitted (2026-12-07, user OK). '
                    'Needs ros-jazzy-v4l2-camera (NOT installed on the dev machine when this was written)'
    )
    down_camera_device_arg = DeclareLaunchArgument(
        'down_camera_device', default_value='/dev/video_down',
        description='Device node of the down camera (make a udev alias per webcam: both webcams are the same model; see docs/bringup/WIRING_HARNESS.md)'
    )

    # BNO08x Modern C++ SH-2 I2C Driver Node (active when imu_source == 'bno08x_driver')
    bno08x_driver_node = Node(
        package='bno08x_driver',
        executable='bno08x_driver',
        name='bno08x_driver',
        output='screen',
        parameters=[LaunchConfiguration('params_file'), {
            'frame_id': 'imu_link',
            'i2c.enabled': True,
            'i2c.bus': '/dev/i2c-1',
            'i2c.address': '0x4A',
            'publish.imu.enabled': True,
            'publish.imu.rate': 100,
            'publish.magnetic_field.enabled': True,     # as on the Pi-tested launch (2026-12-15)
            'publish.magnetic_field.rate': 100,
            'game_rotation_vector': False   # owner 2026-12-15: Rotation Vector WITH magnetometer (absolute heading for the flow-based dead reckoning); True = gyro+accel only if the heading jumps near the motor wiring
        }],
        remappings=[('/imu', '/imu/data')],
        condition=LaunchConfigurationEquals('imu_source', 'bno08x_driver'),
        respawn=True,
        respawn_delay=2.0
    )

    # BNO085 Direct Python I2C Driver Node (active when imu_source == 'i2c')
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

    # 1. Slamtec Official Modern ROS 2 Driver (sllidar_ros2)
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
        condition=IfCondition(LaunchConfiguration('enable_lidar')),
        respawn=True,
        respawn_delay=2.0
    )

    # 2a. RPi Camera Module 3 Hardware Driver (camera_ros / libcamera, off by default in sim)
    camera_ros_node = Node(
        package='camera_ros',
        executable='camera_node',
        name='camera_driver_node',
        output='screen',
        parameters=[{
            'width': 640,
            'height': 360,
            'format': 'RGB888',
        }],
        remappings=[('/camera/image_raw', '/camera/image_raw')],
        condition=IfCondition(LaunchConfiguration('enable_camera_driver')),
        respawn=True,
        respawn_delay=2.0
    )

    # 2a1. Top camera as a USB webcam (v4l2_camera). Namespace 'camera' gives /camera/image_raw, the topic camera_node reads.
    # Hardware tested 2026-12-16 (udev: tools/60-igvc-cameras.rules): Owl Lite -> /dev/video_top, FINGERS 722 -> /dev/video_down.
    # Do NOT set pixel_format: 'MJPG': ros-jazzy-v4l2-camera 0.7.3 crashes with cv_bridge::Exception
    # ("Unrecognized image encoding []") when MJPG is paired with output_encoding: 'rgb8'.
    # Under default YUYV, the Owl Lite has no 640x360 mode and falls back to 640x480 (~9.1 Hz measured alongside down camera).
    top_camera_usb_driver = Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        name='camera_driver_node',
        namespace='camera',
        output='screen',
        parameters=[{'video_device': LaunchConfiguration('top_camera_device'), 'image_size': [640, 360], 'output_encoding': 'rgb8',
                     'time_per_frame': [1, 15]}],
        condition=IfCondition(LaunchConfiguration('top_camera_usb')),
        respawn=True,
        respawn_delay=2.0
    )

    # 2a2. Downward front camera (USB webcam, v4l2_camera). The DRIVER publishes /camera_down/image_raw (rgb8, 640x360 at 15 Hz).
    # Hardware tested 2026-12-16: FINGERS 722 (/dev/video_down) supports 640x360 YUYV (~7.5 Hz raw / ~11.1 Hz compressed alongside top camera).
    down_camera_driver = Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        name='camera_down_driver',
        namespace='camera_down',
        output='screen',
        parameters=[{'video_device': LaunchConfiguration('down_camera_device'), 'image_size': [640, 360], 'output_encoding': 'rgb8',
                     'time_per_frame': [1, 15]}],
        condition=IfCondition(LaunchConfiguration('down_camera')),
        respawn=True,
        respawn_delay=2.0
    )

    # JPEG copy of the raw down-camera image for the laptop GUI over Wi-Fi
    down_camera_compress = Node(
        package='image_transport',
        executable='republish',
        name='camera_down_compress',
        output='screen',
        parameters=[{'in_transport': 'raw', 'out_transport': 'compressed',
                     'out.compressed.jpeg_quality': ParameterValue(LaunchConfiguration('camera_jpeg_quality'), **{'value_type': int})}],
        remappings=[('in', '/camera_down/image_raw'), ('out/compressed', '/camera_down/image_raw/compressed')],
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration('compress_camera'), "' == 'true' and '", LaunchConfiguration('down_camera'), "' == 'true'"])),
    )

    # 2b. Camera Perception Node (QR / AprilTag / Obstacle perception)
    camera_node = Node(
        package='igvc_perception',
        executable='camera_node',
        name='camera_node',
        output='screen',
        parameters=[LaunchConfiguration('params_file'), {'arm_enabled': PythonExpression(["'", LaunchConfiguration('arm_enabled'), "' == 'true'"]),
                                                                   'lane_enabled': PythonExpression(["'", LaunchConfiguration('lane_enabled'), "' == 'true' and '", LaunchConfiguration('down_camera'), "' != 'true'"])}],
        respawn=True,
        respawn_delay=2.0
    )

    # 2c. JPEG copy of the annotated camera image for the laptop GUI over Wi-Fi (apt: ros-jazzy-image-transport-plugins)
    camera_compress = Node(
        package='image_transport',
        executable='republish',
        name='camera_annotated_compress',
        output='screen',
        parameters=[{'in_transport': 'raw', 'out_transport': 'compressed', 
                     'out.compressed.jpeg_quality': ParameterValue(LaunchConfiguration('camera_jpeg_quality'), **{'value_type': int})}],
        remappings=[('in', '/camera/image_annotated'), ('out/compressed', '/camera/image_annotated/compressed')],
        condition=IfCondition(LaunchConfiguration('compress_camera')),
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
        parameters=[LaunchConfiguration('params_file'), {'movers_enabled': PythonExpression(["'", LaunchConfiguration('movers_enabled'), "' == 'true'"])}],
        condition=IfCondition(LaunchConfiguration('movers_enabled')),     # off (default): the node is not started
    )

    return LaunchDescription([
        arm_enabled_arg,
        movers_enabled_arg,
        params_arg,
        use_sim_time_arg,
        imu_source_arg,
        enable_lidar_arg,
        enable_camera_driver_arg,
        top_camera_usb_arg,
        top_camera_device_arg,
        lane_enabled_arg,
        compress_camera_arg,
        jpeg_quality_arg,
        down_camera_arg,
        down_camera_device_arg,
        sllidar_node,
        bno08x_driver_node,
        bno085_i2c_node,
        camera_ros_node,
        top_camera_usb_driver,
        down_camera_driver,
        down_camera_compress,
        camera_node,
        camera_compress,
        lidar_obstacle_node,
        dynamic_obstacle_node
    ])
