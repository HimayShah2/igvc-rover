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
        'movers_enabled', default_value='true',
        description='true (default, owner 2026-12-23: movers can appear anywhere) = moving obstacles are movers (wait-and-dash, bands) wherever the '
                    'strict tracker (mover_tracker.py) confirms one and its predicted path meets the planned path; route waypoints named "Dynamic zone" '
                    'restrict it to those legs (optional). false = the PoC round: nothing is a mover, every obstacle is an ordinary LiDAR-memory obstacle'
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
    lock_camera_arg = DeclareLaunchArgument(
        'lock_camera', default_value='true',
        description='true = after its start-of-run calibration (camera_calib_s) camera_node freezes the TOP USB webcam auto exposure and auto '
                    'white balance at their settled values (v4l2-ctl auto_exposure=1, white_balance_automatic=0, exposure_time_absolute, '
                    'white_balance_temperature; control names UNVERIFIED on the Pi webcams). Only with top_camera_usb:=true')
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
            'mount_roll': 3.141592653589793,   # owner 2026-12-16: BNO085 chip faces DOWN; the driver rotates /imu/data into the body frame (imu_link stays rpy 0 in the URDF)
            'mount_pitch': 0.005,   # owner rig 2026-12-17: level rover read pitch 3.10 deg (board tilted on its mount) and the planner's 3 deg scan tilt gate then dropped every LiDAR scan; 0.064 rad gives 0.03 deg
            'mount_yaw': 0.0,   # ASSUMED: board X arrow points forward; check with the nose-up tilt test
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
    # Hardware tested 2026-12-16: CP2102N (10c4:ea60) -> /dev/ttyRPLIDAR (udev: tools/99-igvc-rover.rules, port-independent),
    # health OK, FW 1.01, HW Rev 18, Standard mode 5 kHz -> /scan at ~9.5 Hz (720 pts, 88.8% valid, 0.05..16.0 m).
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
            # The driver publishes angle = pi - device angle (scan 0 rad = device back). Measured 2026-12-17 with the C1 arrow
            # to the front: the rover body showed at 0 rad. rotate_180 makes lidar_link +x = the arrow = rover forward.
            'rotate_180': True,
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

    # 2a1. Top camera as a USB webcam (usb_cam, mjpeg2rgb). Namespace 'camera' gives /camera/image_raw, the topic camera_node reads.
    # Hardware tested 2026-12-16 (udev: tools/60-igvc-cameras.rules): Owl Lite -> /dev/video_top, FINGERS 722 -> /dev/video_down.
    # Uses ros-jazzy-usb-cam (mjpeg2rgb) instead of v4l2_camera:
    # - v4l2_camera 0.7.3 crashes with cv_bridge::Exception when MJPG is paired with output_encoding: 'rgb8'.
    # - Under YUYV, the Owl Lite has no 640x360 mode and falls back to 4:3 640x480 (cropping left/right FOV, ~9.1 Hz).
    # - With usb_cam mjpeg2rgb, BOTH cameras run true 640x360 rgb8 at 15.0 Hz with full 16:9 horizontal FOV.
    # Set brightness explicitly: usb_cam defaults brightness to 50, which severely overexposes both cameras (Owl Lite default=0, FINGERS 722 default=-16).
    # Note: on Linux 6.8+, UVC renamed exposure_auto/white_balance_temperature_auto/focus_auto -> auto_exposure/white_balance_automatic/focus_automatic_continuous,
    # so usb_cam prints "unknown control" for the old names and leaves auto-exposure/WB enabled on the hardware.
    top_camera_usb_driver = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='camera_driver_node',
        namespace='camera',
        output='screen',
        parameters=[{'video_device': LaunchConfiguration('top_camera_device'),
                     'pixel_format': 'mjpeg2rgb',
                     'image_width': 640,
                     'image_height': 360,
                     'framerate': 15.0,
                     'brightness': 0,
                     'io_method': 'mmap'}],
        condition=IfCondition(LaunchConfiguration('top_camera_usb')),
        respawn=True,
        respawn_delay=2.0
    )

    # 2a2. Downward front camera (USB webcam, usb_cam mjpeg2rgb). Publishes /camera_down/image_raw (rgb8, 640x360 at 15 Hz).
    # Hardware tested 2026-12-16: FINGERS 722 (/dev/video_down) needs brightness=-16 (its hardware default; usb_cam's default 50 blows out highlights).
    down_camera_driver = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='camera_down_driver',
        namespace='camera_down',
        output='screen',
        parameters=[{'video_device': LaunchConfiguration('down_camera_device'),
                     'pixel_format': 'mjpeg2rgb',
                     'image_width': 640,
                     'image_height': 360,
                     'framerate': 15.0,
                     'brightness': -16,
                     'io_method': 'mmap'}],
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
                                                                   'lane_enabled': PythonExpression(["'", LaunchConfiguration('lane_enabled'), "' == 'true' and '", LaunchConfiguration('down_camera'), "' != 'true'"]),
                                                                   'lock_camera_device': PythonExpression(["'", LaunchConfiguration('top_camera_device'), "' if '", LaunchConfiguration('lock_camera'), "' == 'true' and '", LaunchConfiguration('top_camera_usb'), "' == 'true' else ''"])}],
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
        lock_camera_arg,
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
