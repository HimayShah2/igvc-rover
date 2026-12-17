"""Checklist of docs/REAL_ROVER_TUNING_GUIDE.md for the tuning GUI (pure Python).

Each step: id, title, todo (short), params [(node, name)] that the step changes (jump buttons), commands (scripts that exist),
and the guide section. Commands run from the repository root in a terminal. A command with moves=True moves the rover:
the GUI asks first.
"""
import os

from tuner_profiles import REPO_ROOT

IMU_GRAVITY = '.agents/skills/ros2-troubleshooting/scripts/check_imu_gravity.py'


def cmd(label, command, moves=False, needs=None, calib=None, sub=None):
    """needs: a repo-relative file that must exist for the button to work (None = a ros2 command)."""
    return {'label': label, 'command': command, 'moves': moves, 'needs': needs, 'calib': calib, 'sub': sub}


STEPS = [
    {'id': '0', 'title': 'Before you start', 'guide': '0',
     'todo': 'Flat floor 8 x 3 m, tape measure, multimeter. E-stop fitted (pin 30 to GND). Wheels off the ground for the first motor tests. '
             'Start the stack: ros2 launch igvc_bringup rover_bringup.launch.py.',
     'params': [], 'commands': []},
    {'id': '1', 'title': 'Geometry', 'guide': '1',
     'todo': 'Measure wheel radius, track, wheelbase, footprint, sensor positions. Edit robot_geometry.yaml, then regenerate the firmware header.',
     'params': [('pose_estimator_node', 'wheel_radius'), ('lane_estimator_node', 'cam_x'), ('lane_estimator_node', 'cam_z'),
                ('lane_estimator_node', 'cam_pitch')],
     'commands': [cmd('Regenerate firmware geometry header', 'python3 tools/geometry/gen_firmware_geometry.py',
                      needs='tools/geometry/gen_firmware_geometry.py')]},
    {'id': '2', 'title': 'Battery voltage divider', 'guide': '2',
     'todo': 'Set BATTERY_DIVIDER_RATIO in config.h and flash. /battery_voltage must be within 0.1 V of the multimeter. Only then turn use_battery_voltage on.',
     'params': [('pose_estimator_node', 'use_battery_voltage'), ('pose_estimator_node', 'nominal_voltage')],
     'commands': [cmd('Echo /battery_voltage once', 'ros2 topic echo /battery_voltage --once')]},
    {'id': '3a', 'title': 'Motors: direction and wiring', 'guide': '3a',
     'todo': 'Wheels in the air. Slow forward command: all 6 wheels forward. Positive angular z: the rover turns LEFT. '
             'After Ctrl-C the motors must stop within 500 ms.',
     'params': [],
     'commands': [cmd('Forward 0.1 m/s (wheels in the air)', 'ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"', moves=True),
                  cmd('Turn left 0.5 rad/s (wheels in the air)', 'ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}"', moves=True)]},
    {'id': '3b', 'title': 'Motors: static friction deadband', 'guide': '3b',
     'todo': 'Raise the duty from 0 until the rover just creeps. Put that duty in MOTOR_MIN_DUTY (config.h) and flash. This is firmware, not a ROS parameter.',
     'params': [], 'commands': []},
    {'id': '3c', 'title': 'Motor model', 'guide': '3c',
     'todo': 'On the floor, hand on the E-stop. Run straight, step and spin tests 3 times each, use the median. Set motor_gain, motor_tau, motor_turn_k. '
             'The model is read at start: restart pose_estimator_node after setting.',
     'params': [('pose_estimator_node', 'motor_gain'), ('pose_estimator_node', 'motor_tau'), ('pose_estimator_node', 'motor_turn_k'),
                ('pose_estimator_node', 'nominal_voltage'), ('slip_detector_node', 'motor_gain'), ('slip_detector_node', 'motor_tau')],
     'commands': [cmd('Straight test', 'python3 tools/calibration/motor_calibration.py --confirm straight --speeds 0.1 0.2 0.3 --duration 4',
                      moves=True, needs='tools/calibration/motor_calibration.py', calib='motor', sub='straight'),
                  cmd('Step test', 'python3 tools/calibration/motor_calibration.py --confirm step --w 0.8',
                      moves=True, needs='tools/calibration/motor_calibration.py', calib='motor', sub='step'),
                  cmd('Spin test', 'python3 tools/calibration/motor_calibration.py --confirm spin --w 0.8 --duration 4',
                      moves=True, needs='tools/calibration/motor_calibration.py', calib='motor', sub='spin')]},
    {'id': '3d', 'title': 'Acceleration and stopping distance', 'guide': '3d',
     'todo': 'Measure the stopping distance from 0.6 m/s (E-stop and zero /cmd_vel). If it is longer than the planner thinks, lower max_decel. '
             'MOTOR_ACCEL_SLEW_PER_S / MOTOR_DECEL_SLEW_PER_S are firmware.',
     'params': [('local_planner_node', 'max_decel')], 'commands': []},
    {'id': '4', 'title': 'IMU (BNO085): the only heading source', 'guide': '4',
     'todo': 'Calibrate the BNO085. Gravity check on a level floor (+9.81 on +Z). 90 degree turns by hand: +-2 deg. Drift over 5 min with motors on: under 1 deg. '
             'Set flow_accel_has_gravity to what the firmware sends.',
     'params': [('pose_estimator_node', 'flow_accel_has_gravity'), ('pose_estimator_node', 'yaw_tare_at_start'),
                ('pose_estimator_node', 'yaw_tare_samples'), ('serial_bridge_node', 'enable_imu_serial')],
     'commands': [cmd('Gravity check on /imu/data', 'python3 ' + IMU_GRAVITY + ' --topic /imu/data', needs=IMU_GRAVITY, calib='imu'),
                  cmd('Echo /imu/data once', 'ros2 topic echo /imu/data --once')]},
    {'id': '5', 'title': 'Optical flow sensor (MTF-02P)', 'guide': '5',
     'todo': 'Check /vo_speed: push forward then x is positive, push left then y is positive, z above 0.3. Run flow_calib.py 3 times on the real floor and '
             'put the median in flow_scale_init. Raise flow_q_min on low-texture floors.',
     'params': [('serial_bridge_node', 'enable_flow_vo'), ('serial_bridge_node', 'flow_sign_x'), ('serial_bridge_node', 'flow_sign_y'),
                ('serial_bridge_node', 'flow_swap_axes'), ('pose_estimator_node', 'flow_scale_init'), ('pose_estimator_node', 'flow_q_min'),
                ('pose_estimator_node', 'flow_sigma')],
     'commands': [cmd('Rate of /vo_speed', 'ros2 topic hz /vo_speed'),
                  cmd('Echo /vo_speed once', 'ros2 topic echo /vo_speed --once'),
                  cmd('Flow scale calibration (6 m run)', 'python3 tools/validation/robust/flow_calib.py real --distance 6.0',
                      moves=True, needs='tools/validation/robust/flow_calib.py', calib='flow')]},
    {'id': '6', 'title': 'Skid-steer side slip (icr_x)', 'guide': '6',
     'todo': 'Drive a taped circle of 2 m radius at 0.3 m/s. Tune icr_x (0 to 0.15) until the circle closes. Do this after steps 3 to 5.',
     'params': [('pose_estimator_node', 'icr_x')], 'commands': []},
    {'id': '7', 'title': 'Dead-reckoning check', 'guide': '7',
     'todo': 'Drive a 20 m closed loop. Pass: position error under 0.4 m, heading error under 3 deg. If it fails: flow scale first, then IMU heading, then icr_x.',
     'params': [('pose_estimator_node', 'flow_scale_init'), ('pose_estimator_node', 'icr_x')], 'commands': []},
    {'id': '8', 'title': 'LiDAR', 'guide': '8',
     'todo': 'Udev alias, mount orientation (box ahead then left), no self-hits, field of view the mount really sees, a cone seen at 3 m.',
     'params': [('lidar_obstacle_node', 'min_range'), ('lidar_obstacle_node', 'scan_fov_deg'), ('lidar_obstacle_node', 'min_angle_deg'),
                ('lidar_obstacle_node', 'max_angle_deg'), ('lidar_obstacle_node', 'min_cluster_points')],
     'commands': [cmd('Rate of /scan', 'ros2 topic hz /scan')]},
    {'id': '9', 'title': 'Camera and lane detection', 'guide': '9',
     'todo': 'Calibrate the camera. Two tape strips 1.76 m apart, rover centred: /lane_offset_v2 x is about 0. Move 0.3 m left: x about +0.3. '
             'Set the real lane width in assumed_width. The estimator reads the camera values once: restart it after a change.',
     'params': [('lane_estimator_node', 'cam_pitch'), ('lane_estimator_node', 'cam_x'), ('lane_estimator_node', 'cam_z'),
                ('lane_estimator_node', 'hfov'), ('lane_estimator_node', 'assumed_width'), ('local_planner_node', 'lane_half_width')],
     'commands': [cmd('Echo /lane_offset_v2 once', 'ros2 topic echo /lane_offset_v2 --once')]},
    {'id': '10', 'title': 'Arm and gripper (off for the PoC)', 'guide': '10',
     'todo': 'Only with the arm fitted. Servo zero, direction, limits, stow pose, grip current halfway between empty and loaded, servo rail at least 6.0 V.',
     'params': [('task_state_machine_node', 'arm_enabled'), ('serial_bridge_node', 'arm_enabled'), ('task_state_machine_node', 'grip_min_current_a')],
     'commands': []},
    {'id': '11', 'title': 'Planner limits', 'guide': '11',
     'todo': 'max_v below the real top speed, max_w from the spin test, safety_margin from the real localization error. Keep the soft-pass caps. '
             'max_v, max_w and safety_margin are read at start: restart local_planner_node.',
     'params': [('local_planner_node', 'max_v'), ('local_planner_node', 'max_w'), ('local_planner_node', 'safety_margin'),
                ('local_planner_node', 'max_decel'), ('local_planner_node', 'tape_only_cap_m'), ('local_planner_node', 'lane_soft_cap_m')],
     'commands': []},
    {'id': '12', 'title': 'Course maps (venue)', 'guide': '12',
     'todo': 'Survey the real fixed structures for the landmark map, or turn scan matching off. Measure the QR tag positions. Set start_yaw at the start line.',
     'params': [('checkpoint_correction_node', 'scan_match_enabled'), ('checkpoint_correction_node', 'landmark_map_file'),
                ('pose_estimator_node', 'start_yaw')],
     'commands': []},
    {'id': '13', 'title': 'Final checks on the real rover', 'guide': '13',
     'todo': 'Straight 10 m and stop (error under 0.15 m), ramp, cone in the lane, traffic sign, parking, E-stop and the 0.5 s USB watchdog.',
     'params': [],
     'commands': [cmd('Topic rates (real-rover branch only)', 'python3 tools/real/check_topic_rates.py --window 5', needs='tools/real/check_topic_rates.py'),
                  cmd('E-stop round trip, wheels OFF the ground (real-rover branch only)', 'python3 tools/real/check_estop.py', needs='tools/real/check_estop.py')]},
]


def command_available(c, root=REPO_ROOT):
    return c['needs'] is None or os.path.exists(os.path.join(root, c['needs']))


def step_by_id(sid):
    for s in STEPS:
        if s['id'] == sid:
            return s
    raise KeyError(sid)
