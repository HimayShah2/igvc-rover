import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from igvc_simulation import sim_noise
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_sim = get_package_share_directory('igvc_simulation')
    pkg_desc = get_package_share_directory('igvc_description')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_bringup = get_package_share_directory('igvc_bringup')

    # Paths
    world_file = os.path.join(pkg_sim, 'worlds', 'igvc_arena.sdf')
    xacro_file = os.path.join(pkg_desc, 'urdf', 'rover.urdf.xacro')
    bridge_config = os.path.join(pkg_sim, 'config', 'ros_gz_bridge.yaml')
    checkpoint_map = os.path.join(pkg_bringup, 'config', 'checkpoint_map.yaml')

    # Process Xacro into robot_description XML. with_arm follows arm_enabled: the PoC rover (arm_enabled false) has no arm links,
    # joints, gripper or Gazebo arm controllers in the simulated model.
    # sim sensor noise level (IGVC_SIM_NOISE = low | nominal | high; unset = low = the values used before). See igvc_simulation/sim_noise.py.
    noise = sim_noise.level_from_env()
    weather = sim_noise.weather_from_env()      # IGVC_SIM_WEATHER: rain / fog added to the sensor data by the same relay
    xacro_noise_args = [a for k, v in sim_noise.xacro_args(noise).items() for a in (f' {k}:=', str(v))]
    robot_description = {
        'robot_description': ParameterValue(
            Command([FindExecutable(name='xacro'), ' ', xacro_file, ' with_arm:=', LaunchConfiguration('arm_enabled'), ' with_down_camera:=', LaunchConfiguration('down_camera')] + xacro_noise_args), **{'value_type': str}),
        'use_sim_time': True}

    # Launch Arguments
    arm_enabled = LaunchConfiguration('arm_enabled')
    arm_on = PythonExpression(["'", LaunchConfiguration('arm_enabled'), "' == 'true'"])
    movers_on = PythonExpression(["'", LaunchConfiguration('movers_enabled'), "' == 'true'"])
    use_gui = LaunchConfiguration('gui')
    start_stack = LaunchConfiguration('start_stack')
    use_rviz = LaunchConfiguration('rviz')

    movers_enabled_arg = DeclareLaunchArgument(
        'movers_enabled', default_value='false',
        description='true = treat moving obstacles as movers (wait-and-dash, bands). Default false (PoC round): nothing is a mover, every obstacle is an ordinary LiDAR-memory obstacle'
    )

    arm_enabled_arg = DeclareLaunchArgument(
        'arm_enabled', default_value='false',
        description='true = the manipulator is fitted: start the arm nodes and use the payload stage. Default false (PoC round, no arm)'
    )

    down_camera_arg = DeclareLaunchArgument(
        'down_camera', default_value='true',
        description='true = the model has the downward-looking front camera (/camera_down/image_raw, tape / lane only; added 2026-12-07, user OK) and '
                    'lane_estimator_node + local_planner_node use it. false = no such camera, the lane cue reads the main camera (the earlier setup)'
    )

    compress_camera_arg = DeclareLaunchArgument(
        'compress_camera', default_value='false',
        description='Start the image_transport republisher that makes /camera/image_annotated/compressed (JPEG) from /camera/image_annotated. '
                    'Raw 640x360 BGR is about 7 MB/s: too heavy for Wi-Fi, so the tuning GUI on a laptop prefers the compressed topic (added 2026-12-06, user OK)'
    )
    jpeg_quality_arg = DeclareLaunchArgument(
        'camera_jpeg_quality', default_value='80', description='JPEG quality 1..100 of /camera/image_annotated/compressed (lower = smaller, blurrier)'
    )

    declare_gui = DeclareLaunchArgument(
        'gui', default_value='true', description='Set true to start Gazebo graphical GUI'
    )
    declare_sim_flow = DeclareLaunchArgument(
        'sim_flow', default_value='true',
        description='Start sim_flow_sensor_node (/vo_speed from Gazebo truth): the pose speed source (no wheel encoders). Off: sim_flow:=false or IGVC_SIM_FLOW=0'
    )
    declare_camera_speed = DeclareLaunchArgument(
        'use_camera_speed', default_value='false',
        description='Run visual_odometry_node (camera ground speed on /vo_speed). Off by default, as on the rover: with the sim flow sensor '
                    'on, two nodes wrote /vo_speed and the estimator mixed them (2026-12-04, one speed input)'
    )
    declare_stack = DeclareLaunchArgument(
        'start_stack', default_value='true', description='Set true to start autonomy navigation stack'
    )
    declare_world = DeclareLaunchArgument(
        'world_file', default_value=world_file, description='SDF world to load (tests use colour variants)'
    )
    declare_rviz = DeclareLaunchArgument(
        'rviz', default_value='false', description='Set true to start RViz2 visualization'
    )

    # 1. Start Gazebo Sim (Harmonic)
    world_arg = LaunchConfiguration('world_file')
    gz_args = PythonExpression([
        "'-s -r ' + '", world_arg, "' if '", use_gui, "' == 'false' else '-r ' + '", world_arg, "'"
    ])
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    # 2. Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description],
    )

    # 3. Spawn Robot Model in Gazebo. IGVC_SIM_SPAWN="x,y,yaw_rad" (world frame) places the rover somewhere else than (0, 0, 0): the competition start sweep
    spawn_xyyaw = (os.environ.get('IGVC_SIM_SPAWN', '0.0,0.0,0.0').split(',') + ['0.0', '0.0', '0.0'])[:3]
    spawn_rover = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_rover',
        output='screen',
        arguments=[
            '-name', 'igvc_rover',
            '-topic', 'robot_description',
            '-x', spawn_xyyaw[0],
            '-y', spawn_xyyaw[1],
            '-z', '0.15',
            '-Y', spawn_xyyaw[2]
        ],
    )

    # 4. ROS-Gazebo Parameter Bridge
    # Opt-in motor plant relay for the odometry tests (IGVC_SIM_PLANT_RELAY=1): the Gazebo drive then takes /cmd_vel_plant,
    # which simulated_mega_bridge fills from /cmd_vel scaled by battery voltage and wheel slip. Default: unchanged.
    if os.environ.get('IGVC_SIM_PLANT_RELAY', '0') == '1':
        import tempfile
        import yaml
        with open(bridge_config) as f:
            entries = yaml.safe_load(f)
        for e in entries:
            if e.get('ros_topic_name') == '/cmd_vel' and e.get('direction') == 'ROS_TO_GZ':
                e['ros_topic_name'] = '/cmd_vel_plant'
        # one fixed file per user (same content every time), written atomically, so nothing piles up in /tmp
        relay_config = os.path.join(tempfile.gettempdir(), 'igvc_bridge_relay_%d.yaml' % os.getuid())
        fd, tmp = tempfile.mkstemp(prefix='igvc_bridge_relay_', suffix='.yaml.part')
        with os.fdopen(fd, 'w') as f:
            yaml.safe_dump(entries, f)
        os.replace(tmp, relay_config)
        bridge_config = relay_config
    relayed = sim_noise.relayed_topics(noise, weather)
    if relayed:
        import tempfile
        import yaml
        with open(bridge_config) as f:
            entries = yaml.safe_load(f)
        for e in entries:
            if e.get('gz_topic_name') in relayed and e.get('direction') == 'GZ_TO_ROS':
                e['gz_topic_name'] = relayed[e['gz_topic_name']]
        fd, bridge_config = tempfile.mkstemp(prefix='igvc_bridge_noise_', suffix='.yaml')
        with os.fdopen(fd, 'w') as f:
            yaml.safe_dump(entries, f)
    sensor_noise = Node(
        package='igvc_simulation',
        executable='sim_sensor_noise',
        name='sim_sensor_noise',
        output='screen',
        arguments=['--level', noise, '--weather', weather],
        condition=IfCondition('true' if relayed else 'false'),
    )
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{'config_file': bridge_config}],
    )

    # 5. Simulated Arduino Mega bridge node (E-stop + seq 50 Hz, arm 10 Hz)
    mega_bridge = Node(
        package='igvc_simulation',
        executable='simulated_mega_bridge',
        name='simulated_mega_bridge',
        output='screen',
        parameters=[{'use_sim_time': True, 'arm_enabled': arm_on}],
    )

    # 6. Autonomy Stack Nodes (Localization, Perception, Planning, Arm IK)
    pose_estimator = Node(
        package='igvc_localization',
        executable='pose_estimator_node',
        name='pose_estimator_node',
        output='screen',
        parameters=[{'use_sim_time': True, 'test_mode': True}],
        condition=IfCondition(start_stack),
    )

    lidar_obstacle = Node(
        package='igvc_perception',
        executable='lidar_obstacle_node',
        name='lidar_obstacle_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(start_stack),
    )

    dynamic_obstacle = Node(
        package='igvc_perception',
        executable='dynamic_obstacle_node',
        name='dynamic_obstacle_node',
        output='screen',
        parameters=[{'use_sim_time': True, 'movers_enabled': movers_on}],
        condition=IfCondition(PythonExpression(["'", start_stack, "' == 'true' and '", LaunchConfiguration('movers_enabled'), "' == 'true'"])),   # movers off (default): the node is not started
    )

    down_on = ParameterValue(LaunchConfiguration('down_camera'), **{'value_type': bool})

    local_planner = Node(
        package='igvc_planning',
        executable='local_planner_node',
        name='local_planner_node',
        output='screen',
        parameters=[{'use_sim_time': True, 'tape_view_down': down_on, 'movers_enabled': movers_on}],
        condition=IfCondition(start_stack),
    )

    task_fsm = Node(
        package='igvc_planning',
        executable='task_state_machine_node',
        name='task_state_machine_node',
        output='screen',
        parameters=[{'use_sim_time': True, 'arm_enabled': arm_on, 'movers_enabled': movers_on}],
        condition=IfCondition(start_stack),
    )

    arm_ik = Node(
        package='igvc_control',
        executable='arm_ik_solver_node',
        name='arm_ik_solver_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(PythonExpression(["'", start_stack, "' == 'true' and '", arm_enabled, "' == 'true'"])),
    )

    arm_manipulator = Node(
        package='igvc_control',
        executable='arm_manipulator_node',
        name='arm_manipulator_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(PythonExpression(["'", start_stack, "' == 'true' and '", arm_enabled, "' == 'true'"])),
    )

    camera_node = Node(
        package='igvc_perception',
        executable='camera_node',
        name='camera_node',
        output='screen',
        parameters=[{'use_sim_time': True, 'arm_enabled': arm_on, 'lane_enabled': PythonExpression(["'", LaunchConfiguration('down_camera'), "' != 'true'"])}],
        condition=IfCondition(start_stack),
    )

    camera_compress = Node(
        package='image_transport',
        executable='republish',
        name='camera_annotated_compress',
        output='screen',
        parameters=[{'in_transport': 'raw', 'out_transport': 'compressed', 'use_sim_time': True,
                     
                     'out.compressed.jpeg_quality': ParameterValue(LaunchConfiguration('camera_jpeg_quality'), **{'value_type': int})}],
        remappings=[('in', '/camera/image_annotated'), ('out/compressed', '/camera/image_annotated/compressed')],
        condition=IfCondition(LaunchConfiguration('compress_camera')),
    )

    # JPEG copy of the raw down-camera image for the tuning GUI (same pattern as camera_compress)
    camera_down_compress = Node(
        package='image_transport',
        executable='republish',
        name='camera_down_compress',
        output='screen',
        parameters=[{'in_transport': 'raw', 'out_transport': 'compressed', 'use_sim_time': True,
                     'out.compressed.jpeg_quality': ParameterValue(LaunchConfiguration('camera_jpeg_quality'), **{'value_type': int})}],
        remappings=[('in', '/camera_down/image_raw'), ('out/compressed', '/camera_down/image_raw/compressed')],
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration('compress_camera'), "' == 'true' and '", LaunchConfiguration('down_camera'), "' == 'true'"])),
    )

    lane_estimator = Node(
        package='igvc_perception',
        executable='lane_estimator_node',
        name='lane_estimator_node',
        output='screen',
        parameters=[{'use_sim_time': True, 'down_camera': down_on}],
        condition=IfCondition(start_stack),
    )

    visual_odometry = Node(
        package='igvc_perception',
        executable='visual_odometry_node',
        name='visual_odometry_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(PythonExpression(["'", start_stack, "' == 'true' and '", LaunchConfiguration('use_camera_speed'), "' == 'true'"])),
    )

    # SIM ONLY downward optical-flow + ToF model -> /vo_speed: the speed input of pose_estimator_node (speed_source 'flow', no encoders).
    # Default ON; sim_flow:=false or IGVC_SIM_FLOW=0 turns it off (the pose then runs on the motor model + IMU only).
    sim_flow = Node(
        package='igvc_simulation',
        executable='sim_flow_sensor_node',
        name='sim_flow_sensor_node',
        output='screen',
        # mount position of the sensor in base_link (the real mount is not decided: default 0.0 = rotation centre) and a switch for the
        # tilt / gyro / offset compensation (IGVC_SIM_FLOW_COMP=0 shows what it is worth); tests set these through the environment
        parameters=[{'use_sim_time': True,
                     'flow_pos_x': float(os.environ.get('IGVC_SIM_FLOW_POS_X', '0.0')),
                     'flow_pos_y': float(os.environ.get('IGVC_SIM_FLOW_POS_Y', '0.0')),
                     'compensate_flow': os.environ.get('IGVC_SIM_FLOW_COMP', '1') != '0',
                     **sim_noise.flow_params(noise)}],
        condition=IfCondition(PythonExpression(
            ["'", LaunchConfiguration('sim_flow'), "' == 'true' and '", os.environ.get('IGVC_SIM_FLOW', '1'), "' != '0'"])),
    )

    checkpoint_correction = Node(
        package='igvc_localization',
        executable='checkpoint_correction_node',
        name='checkpoint_correction_node',
        output='screen',
        parameters=[{'use_sim_time': True, 'checkpoint_file': checkpoint_map}],
        condition=IfCondition(start_stack),
    )

    slip_detector = Node(
        package='igvc_localization',
        executable='slip_detector_node',
        name='slip_detector_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(start_stack),
    )

    # Kinematic movers (2026-12-23): every <igvc:patrol> model of the world is moved by set_pose on the sim clock (the old TrajectoryFollower
    # force never beat the ground friction). Idle when the world has no patrol. The test harness sets mover_driver:=false (it moves them itself).
    declare_mover_driver = DeclareLaunchArgument(
        'mover_driver', default_value='true',
        description='true = move the world movers (<igvc:patrol> models) with igvc_simulation mover_driver; false = they stand still (tests that move them)'
    )
    mover_driver = Node(
        package='igvc_simulation',
        executable='mover_driver',
        name='mover_driver',
        output='screen',
        parameters=[{'use_sim_time': True, 'world_file': world_arg}],
        condition=IfCondition(LaunchConfiguration('mover_driver')),
    )

    rviz_config = os.path.join(pkg_desc, 'rviz', 'rover.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        arm_enabled_arg,
        movers_enabled_arg,
        down_camera_arg,
        compress_camera_arg,
        jpeg_quality_arg,
        declare_camera_speed,
        declare_gui,
        declare_stack,
        declare_sim_flow,
        declare_rviz,
        declare_world,
        declare_mover_driver,
        gz_sim,
        mover_driver,
        robot_state_publisher,
        spawn_rover,
        bridge,
        sensor_noise,
        mega_bridge,
        pose_estimator,
        checkpoint_correction,
        slip_detector,
        camera_node,
        camera_compress,
        camera_down_compress,
        lane_estimator,
        visual_odometry,
        sim_flow,
        lidar_obstacle,
        dynamic_obstacle,
        local_planner,
        task_fsm,
        arm_ik,
        arm_manipulator,
        rviz_node,
    ])
