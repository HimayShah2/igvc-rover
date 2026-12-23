#!/usr/bin/env python3
"""
Next-Level Visual Simulation Launcher for the IGVC Autonomous Rover.
Starts:
1. Gazebo Harmonic 3D World (with Obstacles, Ramp, Tunnel, Signs, Pedestal, Ground Lanes)
2. Robot State Publisher & 3D Rover Spawner
3. Simulated Arduino Mega bridge (E-stop, Watchdog, Arm Feedback)
4. Full Autonomy Stack (Pose Estimation, Obstacle Clustering, rollout Planner, Vision, Task FSM)
5. Visual Telemetry Node (Historical Path Trail + illustrative repulsion/attraction arrows (drawn from /obstacle_list and /target_waypoint; NOT planner output) + Floating Text HUD)
6. RViz2 Visual Cockpit (with LaserScan Rainbow, Model, Markers, Camera Overlay)
7. Optional 4-Quadrant Live Vision Cockpit Dashboard (OpenCV)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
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
    rviz_config = os.path.join(pkg_desc, 'rviz', 'rover_visual_cockpit.rviz')

    # Process Xacro into robot_description XML. with_arm follows arm_enabled: the PoC rover (arm_enabled false) has no arm links,
    # joints, gripper or Gazebo arm controllers in the simulated model.
    robot_description = {
        'robot_description': ParameterValue(
            Command([FindExecutable(name='xacro'), ' ', xacro_file, ' with_arm:=', LaunchConfiguration('arm_enabled')]), **{'value_type': str}),
        'use_sim_time': True}

    # Launch Arguments
    arm_enabled = LaunchConfiguration('arm_enabled')
    arm_on = PythonExpression(["'", LaunchConfiguration('arm_enabled'), "' == 'true'"])
    movers_on = PythonExpression(["'", LaunchConfiguration('movers_enabled'), "' == 'true'"])
    use_gui = LaunchConfiguration('gui')
    start_stack = LaunchConfiguration('start_stack')
    use_rviz = LaunchConfiguration('rviz')
    use_cockpit = LaunchConfiguration('cockpit')

    movers_enabled_arg = DeclareLaunchArgument(
        'movers_enabled', default_value='false',
        description='true = treat moving obstacles as movers (wait-and-dash, bands). Default false (PoC round): nothing is a mover, every obstacle is an ordinary LiDAR-memory obstacle'
    )

    arm_enabled_arg = DeclareLaunchArgument(
        'arm_enabled', default_value='false',
        description='true = the manipulator is fitted: start the arm nodes and use the payload stage. Default false (PoC round, no arm)'
    )

    declare_gui = DeclareLaunchArgument(
        'gui', default_value='true', description='Start Gazebo 3D simulation GUI'
    )
    declare_stack = DeclareLaunchArgument(
        'start_stack', default_value='true', description='Start autonomy navigation stack'
    )
    declare_rviz = DeclareLaunchArgument(
        'rviz', default_value='true', description='Start RViz2 with Visual Cockpit overlays'
    )
    declare_cockpit = DeclareLaunchArgument(
        'cockpit', default_value='false', description='Start 4-quadrant OpenCV Live Vision Cockpit'
    )

    # 1. Start Gazebo Sim (Harmonic)
    gz_args = PythonExpression([
        f"'-s -r {world_file}' if '", use_gui, f"' == 'false' else '-r {world_file}'"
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

    # 3. Spawn Rover Model
    spawn_rover = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_rover',
        output='screen',
        arguments=[
            '-name', 'igvc_rover',
            '-topic', 'robot_description',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.15',
            '-Y', '0.0'
        ],
    )

    # 4. Parameter Bridge (LiDAR, Camera, IMU, Clock)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{'config_file': bridge_config}],
    )

    # 5. Simulated Arduino Mega bridge
    mega_bridge = Node(
        package='igvc_simulation',
        executable='simulated_mega_bridge',
        name='simulated_mega_bridge',
        output='screen',
        parameters=[{'use_sim_time': True, 'arm_enabled': arm_on}],
    )

    # 6. Autonomy Stack
    pose_estimator = Node(
        package='igvc_localization',
        executable='pose_estimator_node',
        name='pose_estimator_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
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

    local_planner = Node(
        package='igvc_planning',
        executable='local_planner_node',
        name='local_planner_node',
        output='screen',
        parameters=[{'use_sim_time': True, 'movers_enabled': movers_on}],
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

    camera_node = Node(
        package='igvc_perception',
        executable='camera_node',
        name='camera_node',
        output='screen',
        parameters=[{'use_sim_time': True, 'arm_enabled': arm_on}],
        condition=IfCondition(start_stack),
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

    # 7. Visual Telemetry Node (3D HUD & Path Trail)
    visual_telemetry = Node(
        package='igvc_simulation',
        executable='visual_telemetry_node',
        name='visual_telemetry_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    # 8. RViz2 Visual Cockpit
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_cockpit',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_rviz),
    )

    # 9. 4-Quadrant Live Vision Cockpit Dashboard
    cockpit_node = Node(
        package='igvc_simulation',
        executable='live_vision_dashboard',
        name='live_vision_dashboard',
        output='screen',
        condition=IfCondition(use_cockpit),
    )

    # Kinematic movers (2026-12-23): <igvc:patrol> models moved by set_pose on the sim clock (see simulation.launch.py)
    mover_driver = Node(
        package='igvc_simulation',
        executable='mover_driver',
        name='mover_driver',
        output='screen',
        parameters=[{'use_sim_time': True, 'world_file': world_file}],
    )

    return LaunchDescription([
        mover_driver,
        arm_enabled_arg,
        movers_enabled_arg,
        declare_gui,
        declare_stack,
        declare_rviz,
        declare_cockpit,
        gz_sim,
        robot_state_publisher,
        spawn_rover,
        bridge,
        mega_bridge,
        pose_estimator,
        lidar_obstacle,
        dynamic_obstacle,
        local_planner,
        task_fsm,
        camera_node,
        checkpoint_correction,
        slip_detector,
        arm_ik,
        arm_manipulator,
        visual_telemetry,
        rviz_node,
        cockpit_node,
    ])
