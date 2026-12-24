import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from igvc_bringup.serial_ports import find_mega_port

def generate_launch_description():
    pkg_bringup = get_package_share_directory('igvc_bringup')
    pkg_description = get_package_share_directory('igvc_description')

    default_params = os.path.join(pkg_bringup, 'config', 'rover_params.yaml')
    default_landmark_map = os.path.join(pkg_bringup, 'config', 'landmark_map.yaml')   # EMPTY template on this branch (segments: [])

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

    lane_enabled_arg = DeclareLaunchArgument(
        'lane_enabled', default_value='false',
        description='true = all lane / tape logic runs (lane_estimator_node, the planner lane cue, the tape map and tape wall, camera_node lane code). '
                    'Default false (2026-12-15, competition map: NO guide line is painted): navigation = waypoints + LiDAR + ultrasonics + IMU only'
    )

    map_file_arg = DeclareLaunchArgument(
        'map_file', default_value='',
        description='Venue map YAML for local_planner_node: arena boundary_polygon (hard cut) + SOFT prior walls (moderate score cost, never a veto). '
                    'Empty = off. Example: tools/real/routes/competition_2026_map.yaml. See docs/real_rover/ROUTE_AND_MAP.md section 6'
    )

    start_args = [DeclareLaunchArgument(n, default_value='0.0', description=d) for n, d in (
        ('start_x', 'Measured start position of the rover in the ROUTE frame, x (m): offset from the route origin (the START box centre on the 2026 map). Initial pose of pose_estimator_node'),
        ('start_y', 'Same, y (m, + = left)'),
        ('start_yaw', 'Rover heading at the start in the route frame (rad, 0 = facing +x). The IMU yaw is zeroed to this at start'),
    )]

    zone_detect_arg = DeclareLaunchArgument(
        'zone_detect', default_value='false',
        description='true = bottom camera runs for ZONE EDGE detection only (zone_edge_node, /zone_edge): NAV STOP and PARK stop planning. '
                    'Never a lane or a wall. Needs down_camera true. Default false'
    )

    axis_fixes_arg = DeclareLaunchArgument(
        'axis_fixes', default_value='true',
        description='true = single-axis pose fixes at known floor features (pose_fix_node: zone-mat edge x, ramp foot x, ids 210-214 on /checkpoint_correction, gate 0.8 m, '
                    'heading never touched) and zone_edge_node armed for the whole mission (always_armed). Default true for the competition map. '
                    'NEEDS the bottom camera FITTED (it starts the bottom camera driver) and the venue map in map_file (fix_edges, ramp_feet). '
                    'Use axis_fixes:=false without the bottom camera. Added 2026-12-15 (owner OK)'
    )

    params_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='Path to rover parameter YAML configuration'
    )

    checkpoint_arg = DeclareLaunchArgument(
        'checkpoint_file',
        default_value='',
        description='Not used (QR codes select the route only, no pose correction). Kept so old command lines still work'
    )

    # Real rover: NO default route. The built-in waypoint table in task_state_machine_node is the SIMULATOR arena course.
    route_file_arg = DeclareLaunchArgument(
        'route_file',
        default_value='',
        description='YAML route for the venue: waypoints: [[x, y, "name"], ...]. Empty = the state machine logs an ERROR and stays IDLE '
                    '(require_route is true). See docs/real_rover/ROUTE_AND_MAP.md'
    )

    # LiDAR landmark fix: OFF until the real venue is surveyed (the shipped landmark_map.yaml is an empty template).
    scan_match_arg = DeclareLaunchArgument(
        'scan_match_enabled',
        default_value='false',
        description='true = LiDAR landmark position fix (checkpoint_correction_node). Only with a surveyed landmark_map'
    )

    self_map_arg = DeclareLaunchArgument(
        'scan_match_self_map',
        default_value='false',
        description='true (with scan_match_enabled:=true) = no surveyed map needed: the LiDAR fix learns static walls / posts from its own scans '
                    'while driving and saves them to ~/.ros/igvc_maps/landmarks_<time>.yaml on shutdown. A landmark_map, if given, seeds it'
    )

    landmark_map_arg = DeclareLaunchArgument(
        'landmark_map',
        default_value=default_landmark_map,
        description='Landmark map YAML of the REAL venue for the LiDAR fix (segments / circles). Default: empty template'
    )

    imu_source_arg = DeclareLaunchArgument(
        'imu_source',
        default_value='bno08x_driver',
        description='Single IMU source for /imu/data. Default bno08x_driver: the BNO085 is wired to the Pi I2C (owner 2026-12-15, game rotation vector). serial = the Mega 0x20 frame (needs IMU_ENABLE 1 firmware), i2c = Python node'
    )

    # Forward-speed source of pose_estimator_node. The rover has NO wheel encoders: 'flow' = downward optical-flow + ToF sensor
    # (/vo_speed) + IMU in a Kalman filter, motor model at low weight; 'fused' = motor model + camera ground speed + IMU stand-still.
    # The MTF-02P is wired to the Pi UART (2026-12-15): serial_bridge_node reads /dev/ttyAMA0 (flow_port) and publishes /vo_speed when enable_flow_vo is true;
    # both are set in rover_params.yaml (this launch file does not set them). The axis map, signs and height offset are UNVERIFIED bench items. Until /vo_speed is published, 'flow' runs on the motor model + IMU only.
    speed_source_arg = DeclareLaunchArgument(
        'speed_source',
        default_value='flow',
        description='pose_estimator_node speed source: flow (default) or fused; there are no wheel encoders'
    )

    battery_arg = DeclareLaunchArgument(
        'use_battery_voltage',
        default_value='false',
        description='Motor model uses /battery_voltage (Mega 0x03 frame; its divider ratio is a placeholder until measured)'
    )

    camera_speed_arg = DeclareLaunchArgument(
        'use_camera_speed',
        default_value='false',
        description='Run visual_odometry_node (/vo_speed camera ground speed for the fused speed source). Off by default: '
                    'in the simulator it was not better than the motor model on flat texture (archive/2026-12-06/docs/PLAN_NEXT_PHASE.md rule b)'
    )

    down_camera_arg = DeclareLaunchArgument(
        'down_camera', default_value='false',
        description='true = a second USB webcam looks down at the ground ahead of the nose (tape / lane): its driver starts (sensors.launch.py) and '
                    'lane_estimator_node + local_planner_node use it. Default false until fitted (2026-12-07, user OK)'
    )
    # The TOP camera (STOP sign, traffic light, QR) was not passed to sensors.launch.py, so a top_camera_usb:= given here was not declared
    # by this file (code audit 2026-12-18; the 2026-12-17 runs started only the bottom camera). Declared and passed on explicitly now.
    top_camera_usb_arg = DeclareLaunchArgument(
        'top_camera_usb', default_value='true',
        description='true = start the TOP USB webcam driver (/camera/image_raw: STOP sign, traffic light, QR). Default true (matches rover_env.sh)')
    lock_camera_arg = DeclareLaunchArgument(
        'lock_camera', default_value='true', description='true = freeze the top webcam auto exposure / white balance after the start calibration (sensors.launch.py)')
    top_camera_device_arg = DeclareLaunchArgument(
        'top_camera_device', default_value='/dev/video_top', description='device of the top USB webcam (udev alias)')
    # axis_fixes:=true only pulls in the bottom camera and zone_edge_node when a real map_file is provided (none/empty has no edges).
    # zone_detect:=true or axis_fixes:=true with a map never feeds a lane or a wall while lane_enabled is false.
    _axis_with_map = ["('", LaunchConfiguration('axis_fixes'), "' == 'true' and '", LaunchConfiguration('map_file'),
                      "'.strip().lower() not in ('', 'none', 'off', 'false', '0'))"]
    down_eff = PythonExpression(["'true' if '", LaunchConfiguration('down_camera'), "' == 'true' or '",
                                 LaunchConfiguration('zone_detect'), "' == 'true' or ", *_axis_with_map, " else 'false'"])
    zone_eff = PythonExpression(["'true' if '", LaunchConfiguration('zone_detect'), "' == 'true' or ",
                                 *_axis_with_map, " else 'false'"])
    down_on = ParameterValue(down_eff, **{'value_type': bool})
    lane_on = ParameterValue(LaunchConfiguration('lane_enabled'), **{'value_type': bool})

    # 1. Robot Model & URDF State Publisher
    robot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_description, 'launch', 'display.launch.py')
        ),
        launch_arguments={'rviz': 'false', 'with_arm': LaunchConfiguration('arm_enabled'), 'with_down_camera': down_eff}.items()
    )

    # 2. Hardware Bridge Node (Arduino Mega, one USB-Serial link)
    serial_bridge_node = Node(
        package='igvc_control',
        executable='serial_bridge_node',
        name='serial_bridge_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'port': find_mega_port(),   # /dev/ttyMEGA, else an Arduino/CH340 in /dev/serial/by-id (never the CP2102 RPLiDAR)
                'enable_imu_serial': PythonExpression(["'", LaunchConfiguration('imu_source'), "' == 'serial'"]),
                'arm_enabled': PythonExpression(["'", LaunchConfiguration('arm_enabled'), "' == 'true'"]),
            }
        ],
        respawn=True,
        respawn_delay=2.0
    )

    # 3. Arm Inverse Kinematics Service Node
    arm_ik_node = Node(
        package='igvc_control',
        executable='arm_ik_solver_node',
        name='arm_ik_solver_node',
        output='screen',
        parameters=[LaunchConfiguration('params_file')],
        condition=IfCondition(LaunchConfiguration('arm_enabled')),
    )

    # 4. Sensor Pipeline
    sensors_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bringup, 'launch', 'sensors.launch.py')
        ),
        launch_arguments={
            'params_file': LaunchConfiguration('params_file'),
            'imu_source': LaunchConfiguration('imu_source'),
            'arm_enabled': LaunchConfiguration('arm_enabled'),
            'movers_enabled': LaunchConfiguration('movers_enabled'),
            'down_camera': down_eff,
            'lane_enabled': LaunchConfiguration('lane_enabled'),
            'top_camera_usb': LaunchConfiguration('top_camera_usb'),
            'top_camera_device': LaunchConfiguration('top_camera_device'),
            'lock_camera': LaunchConfiguration('lock_camera'),
        }.items()
    )

    # 5. Localization Nodes
    pose_estimator_node = Node(
        package='igvc_localization',
        executable='pose_estimator_node',
        name='pose_estimator_node',
        output='screen',
        parameters=[LaunchConfiguration('params_file'), {'start_x': ParameterValue(LaunchConfiguration('start_x'), **{'value_type': float}),
                                                     'start_y': ParameterValue(LaunchConfiguration('start_y'), **{'value_type': float}),
                                                     'start_yaw': ParameterValue(LaunchConfiguration('start_yaw'), **{'value_type': float}),
                                                     'speed_source': LaunchConfiguration('speed_source'),
                                                     'use_battery_voltage': PythonExpression(["'", LaunchConfiguration('use_battery_voltage'), "' == 'true'"])}]
    )

    checkpoint_correction_node = Node(
        package='igvc_localization',
        executable='checkpoint_correction_node',
        name='checkpoint_correction_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {'checkpoint_file': LaunchConfiguration('checkpoint_file'),
             'scan_match_enabled': PythonExpression(["'", LaunchConfiguration('scan_match_enabled'), "' == 'true'"]),
             'scan_match_self_map': PythonExpression(["'", LaunchConfiguration('scan_match_self_map'), "' == 'true'"]),
             'landmark_map_file': LaunchConfiguration('landmark_map')}
        ]
    )

    slip_detector_node = Node(
        package='igvc_localization',
        executable='slip_detector_node',
        name='slip_detector_node',
        output='screen',
        parameters=[LaunchConfiguration('params_file')]
    )

    # 6. Navigation & Planning
    local_planner_node = Node(
        package='igvc_planning',
        executable='local_planner_node',
        name='local_planner_node',
        condition=UnlessCondition(LaunchConfiguration('mapping_mode')),
        output='screen',
        parameters=[LaunchConfiguration('params_file'), {'corridor_width_m': LaunchConfiguration('corridor_width_m'), 'corridor_route_file': LaunchConfiguration('route_file'), 'tape_view_down': down_on, 'movers_enabled': PythonExpression(["'", LaunchConfiguration('movers_enabled'), "' == 'true'"]),
                                                     # lane switch: false = no lane cue, no tape map, no tape wall, lane_score_w = lane_score_hw = 0 (node code)
                                                     'lane_enabled': lane_on, 'tape_map_enabled': lane_on,
                                                     'soft_map_file': LaunchConfiguration('map_file')}]
    )

    # Camera lane cue (needs /camera/image_raw; harmless and idle until a camera driver runs)
    lane_estimator_node = Node(
        package='igvc_perception',
        executable='lane_estimator_node',
        name='lane_estimator_node',
        output='screen',
        parameters=[LaunchConfiguration('params_file'), {'down_camera': down_on}],
        condition=IfCondition(LaunchConfiguration('lane_enabled')),
    )

    # Zone-edge stop (optional, default off): the bottom camera looks for the painted edge of the NAV STOP / PARK box. NEEDS OWNER OK: new topic /zone_edge
    zone_edge_node = Node(
        package='igvc_perception',
        executable='zone_edge_node',
        name='zone_edge_node',
        output='screen',
        parameters=[LaunchConfiguration('params_file'),
                    {'always_armed': ParameterValue(LaunchConfiguration('axis_fixes'), **{'value_type': bool})}],
        condition=IfCondition(zone_eff),
    )

    # Single-axis pose fixes (ids 210-214 on /checkpoint_correction). Reads /zone_edge, /pose, /imu/data, /slip_ratio. NEEDS OWNER OK: second publisher on the topic (granted 2026-12-15)
    pose_fix_node = Node(
        package='igvc_localization',
        executable='pose_fix_node',
        name='pose_fix_node',
        output='screen',
        parameters=[LaunchConfiguration('params_file'), {'fix_map_file': LaunchConfiguration('map_file')}],
        condition=IfCondition(LaunchConfiguration('axis_fixes')),
    )

    # Encoder-less speed: camera ground speed (/vo_speed) corrects the motor model inside pose_estimator_node (speed_source=fused)
    visual_odometry_node = Node(
        package='igvc_perception',
        executable='visual_odometry_node',
        name='visual_odometry_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_camera_speed')),
    )

    task_state_machine_node = Node(
        package='igvc_planning',
        executable='task_state_machine_node',
        name='task_state_machine_node',
        condition=UnlessCondition(LaunchConfiguration('mapping_mode')),
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {'checkpoint_file': LaunchConfiguration('checkpoint_file'), 'route_file': LaunchConfiguration('route_file'), 'require_route': True,
             'movers_enabled': PythonExpression(["'", LaunchConfiguration('movers_enabled'), "' == 'true'"]),
             'arm_enabled': PythonExpression(["'", LaunchConfiguration('arm_enabled'), "' == 'true'"]),
             'zone_detect': ParameterValue(LaunchConfiguration('zone_detect'), **{'value_type': bool})}
        ]
    )

    occupancy_mapping_node = Node(
        package='igvc_localization',
        executable='occupancy_grid_mapping_node',
        name='occupancy_grid_mapping_node',
        output='screen',
        parameters=[LaunchConfiguration('params_file')]
    )

    live_view_arg = DeclareLaunchArgument(
        'live_view', default_value='false',
        description='Web live view on live_view_port: top camera, bottom camera, LiDAR view with the ultrasonic cones (owner rule 2026-12-18: every run)')
    live_view_port_arg = DeclareLaunchArgument('live_view_port', default_value='8080', description='Port of the live view')
    live_view_node = Node(
        package='igvc_bringup', executable='live_view_node', name='live_view_node', output='screen',
        parameters=[{'port': LaunchConfiguration('live_view_port')}],
        condition=IfCondition(LaunchConfiguration('live_view')),
    )

    corridor_arg = DeclareLaunchArgument(
        'corridor_width_m', default_value='0.0',
        description='> 0: soft walls of a corridor this wide along route_file, from the rover start (owner 2026-12-18: L course 1.0). Soft = '
                    'only a score cost; LiDAR / ultrasonics keep the hard veto and obstacle avoidance may cross them')

    mapping_arg = DeclareLaunchArgument(
        'mapping_mode', default_value='false',
        description='true: teleop mapping run (owner 2026-12-19). No planner and no state machine (nothing else writes /cmd_vel); sensors, pose '
                    'estimate and the LiDAR self-map run. Use with scan_match_enabled:=true scan_match_self_map:=true; the learned map is saved '
                    'to ~/.ros/igvc_maps/landmarks_<time>.yaml on Ctrl-C. Drive with teleop_twist_keyboard. route_file is still required (not used)')

    return LaunchDescription([
        mapping_arg,
        corridor_arg,
        live_view_arg,
        live_view_port_arg,
        live_view_node,
        arm_enabled_arg,
        movers_enabled_arg,
        down_camera_arg,
        top_camera_usb_arg,
        top_camera_device_arg,
        lock_camera_arg,
        lane_enabled_arg,
        map_file_arg,
        zone_detect_arg,
        axis_fixes_arg,
        *start_args,
        params_arg,
        speed_source_arg,
        battery_arg,
        camera_speed_arg,
        checkpoint_arg,
        route_file_arg,
        scan_match_arg,
        self_map_arg,
        landmark_map_arg,
        imu_source_arg,
        robot_description_launch,
        serial_bridge_node,
        arm_ik_node,
        sensors_launch,
        pose_estimator_node,
        checkpoint_correction_node,
        slip_detector_node,
        occupancy_mapping_node,
        lane_estimator_node,
        zone_edge_node,
        pose_fix_node,
        visual_odometry_node,
        local_planner_node,
        task_state_machine_node
    ])
