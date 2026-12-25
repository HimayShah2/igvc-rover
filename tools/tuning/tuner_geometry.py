"""Geometry and sensor-mount catalogue of the IGVC tuning GUI (pure Python: no Qt, no rclpy).

The single source of every size and position is src/igvc_description/config/robot_geometry.yaml. The URDF reads it with
xacro.load_yaml; the nodes read it through igvc_description.geometry.geo() as the DEFAULT of a ROS parameter.
The GUI edits that one file (diff + confirmation + .bak) and can also push the new value into the running nodes.

targets: (node, parameter, live)  live=True: the node reads the parameter again on every cycle; False: read once at start.
readers: places that read the YAML only when they start (restart them), shown to the user as text.
"""
import os
import re

import tuner_profiles as P

GEOMETRY_FILE = os.path.join(P.REPO_ROOT, 'src', 'igvc_description', 'config', 'robot_geometry.yaml')

URDF = 'URDF (restart robot_state_publisher)'


class GeoItem:
    __slots__ = ('key', 'group', 'unit', 'lo', 'hi', 'step', 'desc', 'targets', 'readers')

    def __init__(self, key, group, unit, lo, hi, step, desc, targets=(), readers=()):
        self.key, self.group, self.unit, self.lo, self.hi, self.step = key, group, unit, lo, hi, step
        self.desc, self.targets, self.readers = desc, tuple(targets), tuple(readers)

    @property
    def decimals(self):
        s = ('%.6f' % self.step).rstrip('0')
        return max(0, len(s.split('.')[1])) if '.' in s else 0


G_CHASSIS, G_LIDAR, G_IMU, G_CAMERA, G_ULTRA, G_ARM = ('Chassis and wheels', 'LiDAR mount', 'IMU mount', 'Camera mount', 'Ultrasonic mounts',
                                                        'Arm base and links (arm is off for the PoC)')
GROUPS = [G_CHASSIS, G_LIDAR, G_IMU, G_CAMERA, G_ULTRA, G_ARM]

NOT_USED = 'No node reads it yet: the nodes assume 0. Only the URDF (RViz, simulator) shows it.'

ITEMS = [
    # ---------------------------------------------------------------- chassis and wheels
    GeoItem('wheel_radius', G_CHASSIS, 'm', 0.03, 0.30, 0.001, 'Wheel radius. Roll the wheel one turn on the floor: radius = distance / (2 pi).',
            [('pose_estimator_node', 'wheel_radius', False), ('slip_detector_node', 'wheel_radius', False)],
            [URDF, 'simulated_mega_bridge', 'Mega header (gen_firmware_geometry.py)']),
    GeoItem('wheel_width', G_CHASSIS, 'm', 0.01, 0.30, 0.001, 'Wheel width. Adds to the track to give the overall width.', [], [URDF]),
    GeoItem('track_width', G_CHASSIS, 'm', 0.2, 1.5, 0.001, 'Left wheel centre to right wheel centre.', [],
            [URDF, 'Mega header (gen_firmware_geometry.py)']),
    GeoItem('wheelbase', G_CHASSIS, 'm', 0.2, 1.5, 0.001, 'Front axle to rear axle. (rover_params.yaml has a stale wheel_base 0.720: no node reads it.)', [], [URDF]),
    GeoItem('chassis_length', G_CHASSIS, 'm', 0.2, 1.5, 0.005, 'Length of the top plate / deck (without wheels; the box under it is body_length). Also places the ultrasonic sensors (corner insets are measured from its edge).',
            [('local_planner_node', 'chassis_length', True)], [URDF]),
    GeoItem('chassis_width', G_CHASSIS, 'm', 0.2, 1.2, 0.005, 'Body width. Also places the ultrasonic sensors.',
            [('local_planner_node', 'chassis_width', True)], [URDF]),
    GeoItem('chassis_height', G_CHASSIS, 'm', 0.05, 0.8, 0.005, 'Body height above the wheel-radius line.', [], [URDF]),
    GeoItem('body_length', G_CHASSIS, 'm', 0.2, 1.5, 0.005, 'Length of the electronics box under the top plate (URDF only).', [], [URDF]),
    GeoItem('body_width', G_CHASSIS, 'm', 0.1, 1.0, 0.005, 'Breadth of the electronics box under the top plate (URDF only).', [], [URDF]),
    GeoItem('body_height', G_CHASSIS, 'm', 0.05, 0.5, 0.005, 'Height of the electronics box, hung under the top plate (URDF only).', [], [URDF]),
    GeoItem('deck_thickness', G_CHASSIS, 'm', 0.003, 0.05, 0.001, 'Top plate thickness (URDF only).', [], [URDF]),
    GeoItem('footprint_length', G_CHASSIS, 'm', 0.3, 2.0, 0.001,
            'Overall length WITH anything that sticks out. The planner uses it for every collision check. Also = wheelbase + 2 x wheel_radius.',
            [('local_planner_node', 'footprint_length', False), ('lidar_obstacle_node', 'footprint_length', False)],
            ['grasp_plan (task_state_machine_node)', 'tests/test_geometry_consistency.py']),
    GeoItem('footprint_width', G_CHASSIS, 'm', 0.3, 1.5, 0.001, 'Overall width WITH anything that sticks out. Also = track_width + wheel_width.',
            [('local_planner_node', 'footprint_width', False), ('lidar_obstacle_node', 'footprint_width', False)],
            ['grasp_plan (task_state_machine_node)']),
    # ---------------------------------------------------------------- LiDAR
    GeoItem('lidar_x', G_LIDAR, 'm', -0.5, 1.0, 0.001, 'LiDAR centre ahead of base_link (the middle of the wheel axles, on the ground).',
            [('lane_estimator_node', 'lidar_x', True), ('local_planner_node', 'lidar_x', False), ('lidar_obstacle_node', 'lidar_x', False),
             ('dynamic_obstacle_node', 'lidar_x', False), ('checkpoint_correction_node', 'lidar_x', False),
             ('task_state_machine_node', 'lidar_x', True)], [URDF]),
    GeoItem('lidar_y', G_LIDAR, 'm', -0.5, 0.5, 0.001, 'LiDAR sideways offset (+ = left). ' + NOT_USED, [], [URDF]),
    GeoItem('lidar_z', G_LIDAR, 'm', 0.02, 1.0, 0.001, 'LiDAR scan plane height above the ground.', [('checkpoint_correction_node', 'lidar_z', False)], [URDF]),
    GeoItem('lidar_roll', G_LIDAR, 'rad', -0.5, 0.5, 0.005, 'Roll of the scan plane. ' + NOT_USED, [], [URDF]),
    GeoItem('lidar_pitch', G_LIDAR, 'rad', -0.5, 0.5, 0.005, 'Pitch of the scan plane (+ = nose down). ' + NOT_USED, [], [URDF]),
    GeoItem('lidar_yaw', G_LIDAR, 'rad', -3.1416, 3.1416, 0.005, 'Yaw of the LiDAR zero angle. ' + NOT_USED + ' If /scan is rotated, fix it here and in the driver.', [], [URDF]),
    GeoItem('lidar_fov_deg', G_LIDAR, 'deg', 30.0, 360.0, 1.0, 'Horizontal view of the mounted LiDAR (owner 2026-12-23: 230 deg, +-115 deg).', [],
            [URDF, 'local_planner_node (memory clear-on-see, mover view gate)', 'dynamic_obstacle_node (mover view gate)']),
    GeoItem('lidar_self_margin', G_LIDAR, 'm', 0.0, 0.3, 0.005, 'LiDAR returns inside the footprint grown by this are the rover itself and are dropped.',
            [('lidar_obstacle_node', 'lidar_self_margin', False)], ['local_planner_node (self mask)']),
    # ---------------------------------------------------------------- IMU
    GeoItem('imu_x', G_IMU, 'm', -0.5, 0.5, 0.001, 'BNO085 position ahead of base_link. ' + NOT_USED, [], [URDF]),
    GeoItem('imu_y', G_IMU, 'm', -0.5, 0.5, 0.001, 'BNO085 position left of base_link. ' + NOT_USED, [], [URDF]),
    GeoItem('imu_z', G_IMU, 'm', 0.0, 1.0, 0.001, 'BNO085 height. ' + NOT_USED, [], [URDF]),
    GeoItem('imu_roll', G_IMU, 'rad', -3.1416, 3.1416, 0.005, 'IMU mount roll. ' + NOT_USED, [], [URDF]),
    GeoItem('imu_pitch', G_IMU, 'rad', -3.1416, 3.1416, 0.005, 'IMU mount pitch. ' + NOT_USED, [], [URDF]),
    GeoItem('imu_yaw', G_IMU, 'rad', -3.1416, 3.1416, 0.005, 'IMU mount yaw. ' + NOT_USED, [], [URDF]),
    # ---------------------------------------------------------------- camera
    GeoItem('camera_x', G_CAMERA, 'm', -0.5, 1.0, 0.001, 'Camera lens ahead of base_link.',
            [('lane_estimator_node', 'cam_x', False), ('camera_node', 'camera_x_m', True), ('task_state_machine_node', 'camera_x_m', True)], [URDF]),
    GeoItem('camera_y', G_CAMERA, 'm', -0.5, 0.5, 0.001, 'Camera sideways offset (+ = left). ' + NOT_USED, [], [URDF]),
    GeoItem('camera_z', G_CAMERA, 'm', 0.05, 1.5, 0.001, 'Camera lens height above the ground.',
            [('lane_estimator_node', 'cam_z', False), ('camera_node', 'camera_z_m', True), ('task_state_machine_node', 'camera_z_m', True)], [URDF]),
    GeoItem('camera_roll', G_CAMERA, 'rad', -0.5, 0.5, 0.005, 'Camera roll. ' + NOT_USED, [], [URDF]),
    GeoItem('camera_pitch', G_CAMERA, 'rad', -0.5, 0.8, 0.005, 'Camera nose-down angle. Default 0.0 (level, signs / lights / QR); 0.08 when this camera also does the lane (down_camera false). Critical for lane detection: 0.02 rad moves the tape about 0.1 m at 2 m.',
            [('lane_estimator_node', 'cam_pitch', False), ('camera_node', 'camera_pitch_rad', True), ('task_state_machine_node', 'camera_pitch_rad', True)], [URDF]),
    GeoItem('camera_yaw', G_CAMERA, 'rad', -3.1416, 3.1416, 0.005, 'Camera yaw. ' + NOT_USED, [], [URDF]),
    GeoItem('camera_hfov', G_CAMERA, 'rad', 0.5, 2.5, 0.0005, 'Horizontal field of view. From the checkerboard calibration (guide 9).',
            [('lane_estimator_node', 'hfov', False), ('local_planner_node', 'tape_view_hfov', True)], [URDF, 'camera_node (used when no focal length is set)']),
    GeoItem('camera_focal_px', G_CAMERA, 'px', 100.0, 2000.0, 0.1, 'Focal length in pixels. From the checkerboard calibration.',
            [('camera_node', 'camera_focal_length_px', False), ('task_state_machine_node', 'camera_focal_px', True)], []),
    GeoItem('camera_width_px', G_CAMERA, 'px', 160.0, 4000.0, 1.0, 'Image width.', [('task_state_machine_node', 'camera_width_px', True)], []),
    GeoItem('camera_height_px', G_CAMERA, 'px', 90.0, 3000.0, 1.0, 'Image height.', [('task_state_machine_node', 'camera_height_px', True)], []),
    # ---------------------------------------------------------------- down camera (second USB webcam, looks at the ground ahead of the nose)
    GeoItem('camera_down_x', G_CAMERA, 'm', -0.5, 1.0, 0.001, 'Down camera lens ahead of base_link.', [('lane_estimator_node', 'down_cam_x', False)], [URDF]),
    GeoItem('camera_down_y', G_CAMERA, 'm', -0.5, 0.5, 0.001, 'Down camera sideways offset (+ = left).', [('lane_estimator_node', 'down_cam_y', False)], [URDF]),
    GeoItem('camera_down_z', G_CAMERA, 'm', 0.05, 1.5, 0.001, 'Down camera lens height above the ground.', [('lane_estimator_node', 'down_cam_z', False)], [URDF]),
    GeoItem('camera_down_pitch', G_CAMERA, 'rad', 0.1, 1.6, 0.005, 'Down camera nose-down angle. Critical for the tape position: 0.02 rad moves the tape about 0.05 m.',
            [('lane_estimator_node', 'down_cam_pitch', False)], [URDF, 'local_planner_node (tape view footprint, read at default)']),
    GeoItem('camera_down_hfov', G_CAMERA, 'rad', 0.5, 2.5, 0.0005, 'Down camera horizontal field of view.', [('lane_estimator_node', 'down_hfov', False)], [URDF, 'local_planner_node (tape view footprint)']),
    GeoItem('camera_down_width_px', G_CAMERA, 'px', 160.0, 4000.0, 1.0, 'Down camera image width.', [], [URDF, 'local_planner_node (tape view footprint)']),
    GeoItem('camera_down_height_px', G_CAMERA, 'px', 90.0, 3000.0, 1.0, 'Down camera image height.', [], [URDF, 'local_planner_node (tape view footprint)']),
    GeoItem('camera_down_rate_hz', G_CAMERA, 'Hz', 1.0, 60.0, 1.0, 'Down camera frame rate in the simulator (the real webcam is run at the same rate).', [], [URDF]),
    # ---------------------------------------------------------------- ultrasonic sensors (5 on the top plate: fl, fr, rl, rr corners + rear centre)
    GeoItem('ultrasonic_z', G_ULTRA, 'm', 0.0, 1.0, 0.001, 'Height of the 5 ultrasonic sensors above the ground (one value for all).',
            [('local_planner_node', 'ultrasonic_z', False)], [URDF]),
    GeoItem('ultrasonic_corner_inset_x', G_ULTRA, 'm', 0.0, 0.3, 0.001, 'Front and rear corner sensors sit this far in from the front / rear edge of the chassis box (one value for all four corners).',
            [('local_planner_node', 'ultrasonic_corner_inset_x', True)], [URDF]),
    GeoItem('ultrasonic_corner_inset_y', G_ULTRA, 'm', 0.0, 0.3, 0.001, 'Corner sensors sit this far in from the left / right edge of the chassis box (one value for all four corners).',
            [('local_planner_node', 'ultrasonic_corner_inset_y', True)], [URDF]),
    GeoItem('ultrasonic_rear_inset_x', G_ULTRA, 'm', 0.0, 0.3, 0.001, 'The rear sensor sits this far in from the rear edge, on the centre line (y = 0).',
            [('local_planner_node', 'ultrasonic_rear_inset_x', True)], [URDF]),
    GeoItem('ultrasonic_fl_yaw', G_ULTRA, 'rad', -3.1416, 3.1416, 0.0001, 'Axis direction of the front-left sensor from the rover x axis (+ = left). Default +45 deg.',
            [('local_planner_node', 'ultrasonic_fl_yaw', True)], [URDF]),
    GeoItem('ultrasonic_fr_yaw', G_ULTRA, 'rad', -3.1416, 3.1416, 0.0001, 'Axis direction of the front-right sensor. Default -45 deg.',
            [('local_planner_node', 'ultrasonic_fr_yaw', True)], [URDF]),
    GeoItem('ultrasonic_rl_yaw', G_ULTRA, 'rad', -3.1416, 3.1416, 0.0001, 'Axis direction of the rear-left sensor. Default +135 deg.',
            [('local_planner_node', 'ultrasonic_rl_yaw', True)], [URDF]),
    GeoItem('ultrasonic_rr_yaw', G_ULTRA, 'rad', -3.1416, 3.1416, 0.0001, 'Axis direction of the rear-right sensor. Default -135 deg.',
            [('local_planner_node', 'ultrasonic_rr_yaw', True)], [URDF]),
    GeoItem('ultrasonic_rear_yaw', G_ULTRA, 'rad', -3.1416, 3.1416, 0.0001, 'Axis direction of the rear sensor. Default 180 deg (straight back).',
            [('local_planner_node', 'ultrasonic_rear_yaw', True)], [URDF]),
    GeoItem('ultrasonic_fov', G_ULTRA, 'rad', 0.05, 1.5, 0.0001, 'Total cone angle of the sensors (one value for all). Default 30 deg.',
            [('local_planner_node', 'ultrasonic_fov', True), ('serial_bridge_node', 'ultrasonic_fov', False)], [URDF]),
    GeoItem('ultrasonic_min_range', G_ULTRA, 'm', 0.0, 1.0, 0.005, 'Nearest range the sensor reports; closer echoes are not used.',
            [('local_planner_node', 'ultrasonic_min_range', True), ('serial_bridge_node', 'ultrasonic_min_range', False)], [URDF]),
    GeoItem('ultrasonic_max_range', G_ULTRA, 'm', 0.5, 6.0, 0.05, 'Farthest range the sensor reports (the Mega firmware also cuts at 2500 mm). The planner declares this value but does not read it; the planner use limit is ultrasonic_range_max_use_m.',
            [('serial_bridge_node', 'ultrasonic_max_range', False)], [URDF]),
    # ---------------------------------------------------------------- arm
    GeoItem('arm_base_x', G_ARM, 'm', -0.5, 1.0, 0.001, 'Arm base ahead of base_link.', [('camera_node', 'arm_base_x_m', True)],
            [URDF, 'grasp_plan ARM_BASE_X (task_state_machine_node): fixed at import', 'arm_view']),
    GeoItem('arm_base_z', G_ARM, 'm', 0.0, 1.0, 0.001, 'Arm base height = deck top.',
            [('camera_node', 'arm_base_z_m', True), ('task_state_machine_node', 'arm_base_z_m', True)], [URDF]),
    GeoItem('arm_waist_z', G_ARM, 'm', 0.0, 0.3, 0.001, 'Waist joint above the arm base.', [], [URDF, 'arm_ik_solver_node', 'arm_manipulator_node']),
    GeoItem('arm_shoulder_z', G_ARM, 'm', 0.0, 0.3, 0.001, 'Shoulder joint above the waist joint.', [], [URDF, 'arm_ik_solver_node', 'arm_manipulator_node']),
    GeoItem('arm_upper_arm_length', G_ARM, 'm', 0.05, 0.6, 0.001, 'Shoulder to elbow. Measure the real rod.', [], [URDF, 'arm_ik_solver_node', 'arm_manipulator_node']),
    GeoItem('arm_forearm_length', G_ARM, 'm', 0.05, 0.6, 0.001, 'Elbow to wrist. Measure the real rod.', [], [URDF, 'arm_ik_solver_node', 'arm_manipulator_node']),
    GeoItem('arm_wrist_to_grasp', G_ARM, 'm', 0.0, 0.3, 0.001, 'Wrist joint to the grasp centre between the fingers.', [], ['arm_ik_solver_node', 'arm_manipulator_node']),
]
ITEMS_BY_KEY = {i.key: i for i in ITEMS}
assert len(ITEMS_BY_KEY) == len(ITEMS)

SENSORS = {
    'lidar': ('lidar_x', 'lidar_y', 'lidar_z', 'lidar_roll', 'lidar_pitch', 'lidar_yaw'),
    'imu': ('imu_x', 'imu_y', 'imu_z', 'imu_roll', 'imu_pitch', 'imu_yaw'),
    'camera': ('camera_x', 'camera_y', 'camera_z', 'camera_roll', 'camera_pitch', 'camera_yaw'),
}

# Keys of robot_geometry.yaml that are NOT sensor or body mounts on purpose (arm joint limits, gripper, payload model): tests/test_tuner_geometry.py
# checks that every other sensor key (lidar_, imu_, camera_, ultrasonic_) has a GeoItem.
UNEDITED_PREFIXES = ('arm_dof', 'arm_wrist_fixed', 'arm_waist_', 'arm_shoulder_min', 'arm_shoulder_max', 'arm_elbow_', 'arm_wrist_min', 'arm_wrist_max',
                     'servo_effort_nm', 'arm_stow_deg', 'gripper_', 'holding_', 'payload_',
                     'arm_ramp_', 'arm_servo_', 'grip_sensor_', 'deck_rim_')   # arm ramp and servo calibration: firmware build values (geometry_gen.h)

# Hard-coded values that stay fixed on purpose (listed in the GUI help and the report).
LEFT_FIXED = [
    ('src/igvc_description/urdf/rover.urdf.xacro rocker-bogie joint origins (-0.18, 0.09, 0.27 m ...)', 'visual model of the simulator only; no node reads it'),
    ('src/igvc_planning/igvc_planning/grasp_plan.py ARM_BASE_X, FOOT_HALF_L/W', 'read once at import by pure helper functions; the arm is off for the PoC'),
    ('src/igvc_planning/igvc_planning/local_planner_node.py fallback self mask (geo() defaults, checked against the yaml)', 'used only when igvc_description is not installed'),
]


# ---------------------------------------------------------------- the YAML file
def read_values(path=GEOMETRY_FILE):
    import yaml
    with open(path, 'r', encoding='utf-8') as f:
        return dict(yaml.safe_load(f)['robot_geometry'])


def fmt_number(v, int_style=False):
    """Number text for the yaml. int_style: the old text was an integer (640) and the new value is whole: write 640."""
    v = float(v)
    if int_style and v.is_integer():
        return str(int(v))
    r = round(v, 9)
    return repr(r) if abs(r) >= 1e-4 or r == 0 else repr(v)


def update_yaml_text(text, changes):
    """Replace the value of each `key: value` line, keeping the comment of that line and everything else byte for byte.
    A key whose number is already equal is not touched. changes: {key: number}. Raises KeyError when a key is not in the text."""
    for key, val in changes.items():
        pat = re.compile(r'^(\s*%s:\s*)([^#\n]*?)(\s*(?:#.*)?)$' % re.escape(key), re.M)
        m = pat.search(text)
        if not m:
            raise KeyError(key)
        old_tok = m.group(2).strip()
        try:
            if abs(float(old_tok) - float(val)) < 1e-12:
                continue
        except ValueError:
            pass
        new = fmt_number(val, int_style=re.fullmatch(r'-?\d+', old_tok) is not None)
        pad = m.group(3)
        if pad.strip().startswith('#'):          # keep the comment column
            spaces = max(1, len(pad) - len(pad.lstrip(' ')) + len(m.group(2)) - len(new))
            pad = ' ' * spaces + pad.lstrip(' ')
        text = text[:m.start()] + m.group(1) + new + pad + text[m.end():]
    return text


# =============================================================================================== help texts
# Same three parts as tuner_catalog.HELP. Sources: REAL_ROVER_TUNING_GUIDE step 1 (TG 1), 9, 10; frames.md (REP 103); calibration.md.
AXES = 'REP 103 axes: x forward, y left, z up, origin base_link = centre of the wheel axles on the ground.'
LIM = 'Limit: the model is 4 corner sensors with ONE inset pair, one height, one field of view and the rear sensor on the centre line. It cannot place a sensor at the front centre, on a side, or give two corners different insets or heights. If the real mounts differ, pick the nearest corner values and note the error.'
POSE_NOTE = 'No node reads this yet (the nodes assume 0); only the URDF (RViz, simulator) shows it.'
HELP = {
    'wheel_radius': ('Wheel radius. It scales the motor-model speed, the simulator and (through the Mega header) the firmware. Too large: the model thinks the rover is faster.',
                     'Measure the wheel diameter and divide by 2. Better: roll the wheel one full turn on the floor, radius = distance / (2 x pi) (TG 1).',
                     'Set the radius BEFORE the track width (calibration.md: radius first; the track measurement depends on it). Then run gen_firmware_geometry.py and flash the Mega.'),
    'wheel_width': ('Wheel width. Adds to the track to give the overall width of the footprint.', 'Measure the tyre width with a ruler.', 'Then check footprint_width = track_width + wheel_width.'),
    'track_width': ('Left wheel centre to right wheel centre. Used by the firmware kinematics (Mega header) and the URDF.',
                    'Tape-measure from the centre of the left wheel to the centre of the right wheel (TG 1). Better: turn in place 5 full turns and compare the yaw (calibration.md, for a drive controller; the rover has none, so use the IMU yaw as the reference).',
                    'Set it AFTER wheel_radius. Then run gen_firmware_geometry.py, flash the Mega, and update footprint_width.'),
    'wheelbase': ('Front axle to rear axle. URDF only (the nodes do not read it).', 'Tape-measure from the front axle centre to the rear axle centre (TG 1). Note: rover_params.yaml has a stale wheel_base 0.720 that nothing reads.', 'Then update footprint_length = wheelbase + 2 x wheel_radius.'),
    'chassis_length': ('Length of the top plate / deck (without wheels). The URDF and simulator use it, and the planner uses it to place the ultrasonic sensors (their insets are measured from this plate edge; the electronics box under it is body_length).', 'Tape-measure the body (TG 1).', ''),
    'chassis_width': ('Width of the body box. The URDF and simulator use it, and the planner uses it to place the ultrasonic sensors.', 'Tape-measure the body (TG 1).', ''),
    'chassis_height': ('Height of the body box above the wheel-radius line. URDF and simulator only.', 'Tape-measure the body (TG 1).', ''),
    'body_width': ('Breadth of the electronics box UNDER the top plate. URDF and simulator only.', 'Tape-measure the box side to side (TG 1).', ''),
    'body_height': ('Height of the electronics box, hung under the top plate. URDF and simulator only.', 'Tape-measure the box height (TG 1).', ''),
    'body_length': ('Length of the electronics box UNDER the top plate. URDF and simulator only. chassis_length is the top plate. Too long: the simulated LiDAR beams hit the box and the side view is lost.', 'Tape-measure the box front to back (TG 1). The LiDAR must sit ahead of its front.', ''),
    'deck_thickness': ('Thickness of the top plate. URDF and simulator only; the plate must stay above the LiDAR plane.', 'Measure the plate edge (TG 1).', ''),
    'footprint_length': ('Overall length of the rover with anything that sticks out. The planner uses it for every collision check and the LiDAR self mask uses it. Too small: contacts. Too large: the rover refuses gaps it fits.',
                         'Measure the overall outer length with the arm in stow pose, bumpers and cables (TG 1). Check: wheelbase + 2 x wheel_radius.',
                         'After wheelbase and wheel_radius. Restart local_planner_node and lidar_obstacle_node.'),
    'footprint_width': ('Overall width of the rover with anything that sticks out. Used like footprint_length.',
                        'Measure the overall outer width (TG 1). Check: track_width + wheel_width.', 'After track_width and wheel_width.'),
    'lidar_x': ('LiDAR centre ahead of base_link. Wrong value: obstacles appear shifted forward or back in the planner and the landmark fix.',
                'Tape-measure from the mid-axle point on the ground (base_link) to the LiDAR centre, along x forward (TG 1, 8; ' + AXES + ').',
                'Set it before the LiDAR orientation check (TG 8.2: a box 1 m ahead must show 1 m ahead in /scan). Six nodes use it: one Save to YAML sets all.'),
    'lidar_y': ('Sideways offset of the LiDAR (+ = left). ' + POSE_NOTE, 'Tape-measure to the left of the centre line (' + AXES + ').', ''),
    'lidar_z': ('Height of the LiDAR scan plane above the ground. Used by the landmark fix.', 'Tape-measure from the floor to the LiDAR scan plane (TG 1).', ''),
    'lidar_roll': ('Roll of the scan plane. ' + POSE_NOTE, 'Measure with a phone level or protractor. REP 103: roll + = right side down.', ''),
    'lidar_pitch': ('Pitch of the scan plane. ' + POSE_NOTE, 'Measure with a phone level. REP 103: pitch + = nose down.', ''),
    'lidar_yaw': ('Yaw of the LiDAR zero angle. ' + POSE_NOTE,
                  'Put a box 1 m ahead, then 1 m to the left; /scan must show it ahead, then left (TG 8.2). If it is mirrored or rotated, fix the mount yaw here and `inverted` in rover_params.yaml. REP 103: yaw + = turn left.', ''),
    'lidar_fov_deg': ('Horizontal field of view of the mounted LiDAR in degrees. The URDF scan range, the planner memory clear-on-see sector and the mover view gates follow it. lidar_obstacle_node keeps its own scan_fov_deg in rover_params.yaml: set both.',
                      'Put a box beside the rover and turn it slowly; note the bearings where it appears and disappears in /scan (owner value 230 deg, 2026-12-23).', 'Restart needed: nodes read it at start.'),
    'lidar_self_margin': ('LiDAR returns inside the footprint grown by this margin are the rover itself and are dropped. Too small: wheels show as obstacles. Too large: close obstacles vanish.',
                          'With nothing near the rover, no points may appear inside the footprint; raise the margin if wheels or rods show up (TG 8.3).', 'After the footprint is right.'),
    'imu_x': ('BNO085 position ahead of base_link. ' + POSE_NOTE, 'Tape-measure from the mid-axle point on the ground (' + AXES + ').', ''),
    'imu_y': ('BNO085 position left of base_link. ' + POSE_NOTE, 'Tape-measure to the left of the centre line.', ''),
    'imu_z': ('BNO085 height. ' + POSE_NOTE, 'Tape-measure from the floor.', ''),
    'imu_roll': ('IMU mount roll. ' + POSE_NOTE, 'Read the mount against the base axes; the gravity check python3 .agents/skills/ros2-troubleshooting/scripts/check_imu_gravity.py must give +9.81 on +Z after TF (TG 4.3).', ''),
    'imu_pitch': ('IMU mount pitch. ' + POSE_NOTE, 'Same gravity check (TG 4.3). REP 103: pitch + = nose down.', ''),
    'imu_yaw': ('IMU mount yaw. ' + POSE_NOTE, 'Gravity does not show yaw. Turn the rover left by hand: yaw must increase (frames.md).', ''),
    'camera_x': ('Camera lens ahead of base_link, for the ground projection of lane, signs and QR range. Wrong value: the tape appears at the wrong distance.',
                 'Tape-measure from the mid-axle point on the ground to the camera lens along x forward (TG 1, 9). ' + AXES, 'Before camera_pitch is checked (TG 9.2).'),
    'camera_y': ('Camera sideways offset (+ = left). ' + POSE_NOTE, 'Tape-measure to the left of the centre line.', ''),
    'camera_z': ('Camera lens height above the ground. A wrong value moves the ground points forward or back.', 'Tape-measure from the floor to the lens (TG 1, 9).', 'Before camera_pitch is checked (TG 9.2).'),
    'camera_roll': ('Camera roll. ' + POSE_NOTE, 'Check with a spirit level on the camera; a tilted horizon in /camera/image_raw shows it. REP 103: roll + = right side down.', ''),
    'camera_pitch': ('Camera nose-down angle. Default 0.0 (level). With ONE camera that also does the lane (down_camera false) use 0.08. Critical for lane detection: a 0.02 rad error moves the tape about 0.1 m at 2 m range.',
                     'Measure the mount angle, then verify (TG 9.2): two tape strips 1.76 m apart, rover centred, /lane_offset_v2 x about 0; move the rover 0.3 m left, x about +0.3 (+-0.05). REP 103: pitch + = nose down.',
                     'Do not change it without redoing TG 9.2 and the view-window test (TG 9.3). Edit with camera_x and camera_z set first.'),
    'camera_yaw': ('Camera yaw. ' + POSE_NOTE, 'No documented method. Look for a straight lane that appears bent in the image.', ''),
    'camera_hfov': ('Horizontal field of view. Sets the width of the ground view for lane detection and the tape map.',
                    'Calibrate the camera with a checkerboard (camera_calibration package), then hfov = 2 x atan((camera_width_px / 2) / camera_focal_px) (TG 9.1; guide formula in robot_geometry.yaml).', 'Set it together with camera_focal_px.'),
    'camera_focal_px': ('Focal length in pixels. Sets the QR range, the payload range and the arm mask.',
                        'From the checkerboard calibration (camera_calibration package), fx in the camera matrix (TG 9.1). The file notes focal = (width / 2) / tan(hfov / 2).', 'Set it together with camera_hfov.'),
    'camera_width_px': ('Image width the camera driver delivers.', 'Read it from /camera/image_raw (ros2 topic echo --once, field width).', 'Set before camera_focal_px.'),
    'camera_height_px': ('Image height the camera driver delivers.', 'Read it from /camera/image_raw (field height).', 'Set before camera_focal_px.'),
    'camera_down_x': ('Down camera lens ahead of base_link, for the ground projection of the tape.', 'Tape-measure from the mid-axle point on the ground to the lens along x forward (TG 1). ' + AXES, 'Before camera_down_pitch is checked.'),
    'camera_down_y': ('Down camera sideways offset (+ = left).', 'Tape-measure to the left of the centre line (0 when the camera is on it).', ''),
    'camera_down_z': ('Down camera lens height above the ground. A wrong value moves the ground points forward or back.', 'Tape-measure from the floor to the lens (TG 1).', 'Before camera_down_pitch is checked.'),
    'camera_down_pitch': ('Down camera nose-down angle. Critical for the tape position: 0.02 rad moves the tape about 0.05 m.',
                          'Put a phone level on the camera body and read the angle below the horizontal, then verify: two tape strips 1.76 m apart, rover centred, /lane_offset_v2 x about 0; move the rover 0.3 m left, x about +0.3 (+-0.05). REP 103: pitch + = nose down.',
                          'Edit with camera_down_x and camera_down_z set first. ASSUMED value (35 deg) until the real mount exists.'),
    'camera_down_hfov': ('Down camera horizontal field of view. Sets the width of the ground view, and so how much tape is seen in a bend.', 'Calibrate the webcam with a checkerboard (camera_calibration package): hfov = 2 x atan((width / 2) / focal_px). The webcam field of view is not published. ASSUMED 1.4 rad.', 'Set it from the real camera before trusting the tape view.'),
    'camera_down_width_px': ('Image width the down camera driver delivers.', 'Read it from /camera_down/image_raw (ros2 topic echo --once, field width).', 'Set before camera_down_hfov.'),
    'camera_down_height_px': ('Image height the down camera driver delivers.', 'Read it from /camera_down/image_raw (field height).', 'Set before camera_down_hfov.'),
    'camera_down_rate_hz': ('Frame rate of the simulated down camera.', 'Choose the rate the real webcam is run at (v4l2_camera time_per_frame).', 'Simulator only.'),
    'ultrasonic_z': ('Height of the sensors above the ground. The planner uses it to shorten the usable range when the rover is pitched (on a ramp the beam would hit the floor: pitch_range_gate); the URDF places the simulated sensors with it.',
                     'Tape-measure from the floor to the middle of the sensor face (' + AXES + ').', 'Planner reads it at start: restart local_planner_node.'),
    'ultrasonic_corner_inset_x': ('How far in from the front / rear edge of the chassis box the four corner sensors sit. The planner places each echo point from this pose, so a wrong value shifts every ultrasonic obstacle point along x. ' + ' ' + LIM,
                                  'Tape-measure from the front (or rear) edge of the chassis box to the sensor face, along x. Use the same chassis_length as in the Chassis group.', 'Set chassis_length first.'),
    'ultrasonic_corner_inset_y': ('How far in from the left / right edge of the chassis box the four corner sensors sit. Wrong value: echo points shift sideways. ' + ' ' + LIM,
                                  'Tape-measure from the left (or right) edge of the chassis box to the sensor face, along y.', 'Set chassis_width first.'),
    'ultrasonic_rear_inset_x': ('How far in from the rear edge the rear sensor sits (on the centre line). ' + ' ' + LIM,
                                'Tape-measure from the rear edge of the chassis box to the rear sensor face.', 'Set chassis_length first.'),
    'ultrasonic_fl_yaw': ('Direction the front-left sensor looks, from the rover x axis, + = left (REP 103). Wrong value: its echo point is placed on the wrong ray.',
                          'Lay a protractor or phone angle app along the sensor axis against the rover centre line. Check: put a post 0.5 m in front of the sensor; the point must appear in the LiDAR tab ultrasonic cone.', 'After the insets.'),
    'ultrasonic_fr_yaw': ('Direction the front-right sensor looks (+ = left, so a right-looking sensor is negative).', 'Protractor against the centre line; same post check.', 'After the insets.'),
    'ultrasonic_rl_yaw': ('Direction the rear-left sensor looks (+ = left; 135 deg is back and to the left).', 'Protractor against the centre line; same post check.', 'After the insets.'),
    'ultrasonic_rr_yaw': ('Direction the rear-right sensor looks (-135 deg is back and to the right).', 'Protractor against the centre line; same post check.', 'After the insets.'),
    'ultrasonic_rear_yaw': ('Direction the rear sensor looks (180 deg = straight back). The back-off of the narrow guard and the reverse use this sensor.', 'Protractor against the centre line.', 'After rear_inset_x.'),
    'ultrasonic_fov': ('Total cone angle of the sensors. The planner uses it to clear old echo points inside the cone when a newer reading shows free space, and the serial bridge writes it in the Range message.',
                       'Data sheet of the sensor (the repo names no part). Or measure: move a thin post sideways at 1 m until the reading is lost; fov = 2 x atan(offset / 1 m).', 'Planner reads it live; the serial bridge at start.'),
    'ultrasonic_min_range': ('Nearest echo accepted. Closer echoes are ignored.', 'Data sheet blind zone, or move a flat board toward the sensor and note where the reading becomes wrong.', 'Planner live; serial bridge at start.'),
    'ultrasonic_max_range': ('Farthest echo reported in the Range message (the Mega also cuts at 2.5 m, ULTRASONIC_MAX_MM). The planner uses ultrasonic_range_max_use_m, not this value.',
                             'Data sheet; check with a flat board at 2 m and 3 m.', 'Serial bridge at start.'),
    'arm_base_x': ('Arm base ahead of base_link. The arm view and the grasp use it.', 'Tape-measure from the mid-axle point on the ground to the arm base (TG 1).', 'Arm off for the PoC. Edit before the arm tests (TG 10).'),
    'arm_base_z': ('Arm base height = the deck top.', 'Tape-measure from the floor to the deck top (TG 1).', 'Arm off for the PoC.'),
    'arm_waist_z': ('Waist joint above the arm base.', 'Tape-measure on the arm.', 'Arm off for the PoC.'),
    'arm_shoulder_z': ('Shoulder joint above the waist joint.', 'Tape-measure on the arm.', 'Arm off for the PoC.'),
    'arm_upper_arm_length': ('Shoulder to elbow. The inverse kinematics use it: a wrong value misses the payload.', 'Measure the real extrusion rod, joint centre to joint centre (TG 1).', 'Set with arm_forearm_length. Arm off for the PoC.'),
    'arm_forearm_length': ('Elbow to wrist. Used like the upper arm length.', 'Measure the real extrusion rod, joint centre to joint centre (TG 1).', 'Set with arm_upper_arm_length. Arm off for the PoC.'),
    'arm_wrist_to_grasp': ('Wrist joint to the grasp centre between the fingers (inverse kinematics only).', 'Measure from the wrist joint to the point between the closed fingers.', 'Arm off for the PoC.'),
}
assert set(HELP) == set(ITEMS_BY_KEY), set(HELP) ^ set(ITEMS_BY_KEY)


def help_set_text(it):
    live = sorted({n for n, par, lv in it.targets if lv})
    rest = sorted({n for n, par, lv in it.targets if not lv})
    parts = []
    if live:
        parts.append('Live on: %s (press Apply to running nodes).' % ', '.join(live))
    if rest or it.readers:
        parts.append('Restart needed: %s.' % '; '.join(rest + list(it.readers)))
    if not it.targets:
        parts.append('No node parameter: Save to YAML, then restart the readers above.')
    parts.append('Editor range %g to %g %s (not a hard limit). Change by steps of %g%s.' % (it.lo, it.hi, it.unit, it.step, (' ' + it.unit) if it.unit else ''))
    parts.append('Save to YAML writes robot_geometry.yaml (diff and .bak).')
    order = HELP[it.key][2]
    if order:
        parts.append('Order: ' + order)
    return ' '.join(parts)


def help_for(it):
    what, find, _ = HELP[it.key]
    return what, find, help_set_text(it)
