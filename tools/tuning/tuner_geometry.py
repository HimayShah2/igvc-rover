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


G_CHASSIS, G_LIDAR, G_IMU, G_CAMERA, G_ARM = 'Chassis and wheels', 'LiDAR mount', 'IMU mount', 'Camera mount', 'Arm base and links (arm is off for the PoC)'
GROUPS = [G_CHASSIS, G_LIDAR, G_IMU, G_CAMERA, G_ARM]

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
    GeoItem('chassis_length', G_CHASSIS, 'm', 0.2, 1.5, 0.005, 'Body length (the box, without wheels).', [], [URDF]),
    GeoItem('chassis_width', G_CHASSIS, 'm', 0.2, 1.2, 0.005, 'Body width.', [], [URDF]),
    GeoItem('chassis_height', G_CHASSIS, 'm', 0.05, 0.8, 0.005, 'Body height above the wheel-radius line.', [], [URDF]),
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
    GeoItem('camera_pitch', G_CAMERA, 'rad', -0.5, 0.8, 0.005, 'Camera nose-down angle. Critical for lane detection: 0.02 rad moves the tape about 0.1 m at 2 m.',
            [('lane_estimator_node', 'cam_pitch', False), ('camera_node', 'camera_pitch_rad', True), ('task_state_machine_node', 'camera_pitch_rad', True)], [URDF]),
    GeoItem('camera_yaw', G_CAMERA, 'rad', -3.1416, 3.1416, 0.005, 'Camera yaw. ' + NOT_USED, [], [URDF]),
    GeoItem('camera_hfov', G_CAMERA, 'rad', 0.5, 2.5, 0.0005, 'Horizontal field of view. From the checkerboard calibration (guide 9).',
            [('lane_estimator_node', 'hfov', False), ('local_planner_node', 'tape_view_hfov', True)], [URDF, 'camera_node (used when no focal length is set)']),
    GeoItem('camera_focal_px', G_CAMERA, 'px', 100.0, 2000.0, 0.1, 'Focal length in pixels. From the checkerboard calibration.',
            [('camera_node', 'camera_focal_length_px', False), ('task_state_machine_node', 'camera_focal_px', True)], []),
    GeoItem('camera_width_px', G_CAMERA, 'px', 160.0, 4000.0, 1.0, 'Image width.', [('task_state_machine_node', 'camera_width_px', True)], []),
    GeoItem('camera_height_px', G_CAMERA, 'px', 90.0, 3000.0, 1.0, 'Image height.', [('task_state_machine_node', 'camera_height_px', True)], []),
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

# Hard-coded values that stay fixed on purpose (listed in the GUI help and the report).
LEFT_FIXED = [
    ('src/igvc_description/urdf/rover.urdf.xacro rocker-bogie joint origins (-0.18, 0.09, 0.27 m ...)', 'visual model of the simulator only; no node reads it'),
    ('src/igvc_planning/igvc_planning/grasp_plan.py ARM_BASE_X, FOOT_HALF_L/W', 'read once at import by pure helper functions; the arm is off for the PoC'),
    ('src/igvc_planning/igvc_planning/local_planner_node.py fallback self mask (0.425 / 0.507 / 0.3965)', 'used only when igvc_description is not installed'),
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
