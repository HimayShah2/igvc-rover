"""Every place that hard-codes the rover's geometry must agree, so a number from the mech team is changed everywhere or the test fails.

Source of truth: src/igvc_description/config/robot_geometry.yaml (read by the URDF via xacro.load_yaml, by the Python nodes as parameter
defaults, and turned into firmware/mega_controller/include/geometry_gen.h by tools/geometry/gen_firmware_geometry.py).
Reads (never imports) the URDF, rover_params.yaml, the Mega firmware config.h, the simulated bridge, the slip detector, the pose
estimator and the planner footprint.
Derived footprint: overall length = wheelbase + 2 * wheel_radius, overall width = track_width + wheel_width (0.98 x 0.71 m, robot_geometry footprint_length / footprint_width; 0.954 x 0.733 m was the PDF footprint).
"""
import os
import re
import subprocess
import sys

import yaml

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))


GEO_YAML = 'src/igvc_description/config/robot_geometry.yaml'


def read(rel):
    with open(os.path.join(ROOT, rel)) as f:
        return f.read()


def first_float(pattern, text, what):
    m = re.search(pattern, text, re.M)
    assert m, f'could not find {what}'
    return float(m.group(1))


def xacro_prop(name):
    """The URDF's property comes from the yaml (the xacro maps name -> geo[name]); assert that mapping, then return the yaml value."""
    assert re.search(r'<xacro:property name="%s"\s+value="\$\{geo\[\'%s\'\]\}"' % (name, name), read('src/igvc_description/urdf/rover.urdf.xacro')), f'xacro {name} is not read from robot_geometry.yaml'
    return float(yaml.safe_load(read(GEO_YAML))['robot_geometry'][name])


def param_default(rel, name):
    return first_float(r"""declare_parameter\('%s',\s*geo\('%s',\s*([0-9.]+)""" % (name, name), read(rel), f'{name} default in {rel}')


def radii():
    return {
        'urdf': xacro_prop('wheel_radius'),
        'rover_params.yaml': first_float(r'^\s*wheel_radius:\s*([0-9.]+)', read('src/igvc_bringup/config/rover_params.yaml'), 'wheel_radius'),
        'mega geometry_gen.h': first_float(r'WHEEL_RADIUS\s*=\s*([0-9.]+)f', read('firmware/mega_controller/include/geometry_gen.h'), 'WHEEL_RADIUS'),
        'simulated bridge': param_default('src/igvc_simulation/igvc_simulation/simulated_mega_bridge.py', 'wheel_radius'),
        'slip detector': param_default('src/igvc_localization/igvc_localization/slip_detector_node.py', 'wheel_radius'),
        'pose estimator': param_default('src/igvc_localization/igvc_localization/pose_estimator_node.py', 'wheel_radius'),
    }


def tracks():
    return {
        'urdf': xacro_prop('track_width'),
        'rover_params.yaml': first_float(r'^\s*wheel_separation:\s*([0-9.]+)', read('src/igvc_bringup/config/rover_params.yaml'), 'wheel_separation'),
        'mega geometry_gen.h': first_float(r'TRACK_WIDTH\s*=\s*([0-9.]+)f', read('firmware/mega_controller/include/geometry_gen.h'), 'TRACK_WIDTH'),
        'simulated bridge': param_default('src/igvc_simulation/igvc_simulation/simulated_mega_bridge.py', 'track_width'),
    }


def assert_all_equal(values, what):
    ref = values['urdf']
    off = {k: v for k, v in values.items() if abs(v - ref) > 1e-9}
    assert not off, f'{what} differs from the URDF value {ref}: {off}'


def test_wheel_radius_is_the_same_everywhere():
    assert_all_equal(radii(), 'wheel radius')


def test_track_width_is_the_same_everywhere():
    assert_all_equal(tracks(), 'track width')


def test_planner_footprint_matches_the_derived_overall_size():
    g = yaml.safe_load(read(GEO_YAML))['robot_geometry']
    half_l, half_w = g['footprint_length'] / 2, g['footprint_width'] / 2
    length = xacro_prop('wheelbase') + 2 * xacro_prop('wheel_radius')
    width = xacro_prop('track_width') + xacro_prop('wheel_width')
    assert abs(2 * half_l - length) < 1e-3, f'planner length {2 * half_l:.3f} vs URDF overall length {length:.3f}'
    assert abs(2 * half_w - width) < 1e-3, f'planner width {2 * half_w:.3f} vs URDF overall width {width:.3f}'


def geo():
    return yaml.safe_load(read(GEO_YAML))['robot_geometry']


def test_yaml_matches_every_consumer():
    g = geo()
    assert_all_equal({'urdf': g['wheel_radius'], **{k: v for k, v in radii().items() if k != 'urdf'}}, 'wheel radius vs yaml')
    assert_all_equal({'urdf': g['track_width'], **{k: v for k, v in tracks().items() if k != 'urdf'}}, 'track width vs yaml')
    # the URDF reads the yaml (no duplicated literals left)
    assert 'robot_geometry.yaml' in read('src/igvc_description/urdf/rover.urdf.xacro')
    # derived numbers in the yaml agree with each other
    assert abs(g['wheelbase'] + 2 * g['wheel_radius'] - g['footprint_length']) < 1e-9
    assert abs(g['track_width'] + g['wheel_width'] - g['footprint_width']) < 1e-9
    # lidar_x and camera_x are tape-measured on the real rover since 2026-12-17 (no longer chassis_length/2 +- 0.05)
    # planner footprint and lidar offset
    planner = read('src/igvc_planning/igvc_planning/local_planner_node.py')
    assert "geo('footprint_length'" in planner and "geo('footprint_width'" in planner and "geo('lidar_x'" in planner
    assert first_float(r"geo\('lidar_x',\s*([0-9.]+)\)", planner, 'LIDAR_X fallback') == g['lidar_x']
    assert first_float(r"geo\('footprint_length',\s*([0-9.]+)\)", planner, 'footprint_length fallback') == g['footprint_length']
    assert first_float(r"geo\('footprint_width',\s*([0-9.]+)\)", planner, 'footprint_width fallback') == g['footprint_width']


def test_firmware_header_is_generated_from_the_yaml():
    script = os.path.join(ROOT, 'tools', 'geometry', 'gen_firmware_geometry.py')
    assert subprocess.run([sys.executable, script, '--check']).returncode == 0, 'geometry_gen.h is stale: run tools/geometry/gen_firmware_geometry.py'
    assert '#include "geometry_gen.h"' in read('firmware/mega_controller/include/config.h')


# ------------------------------------------------------------------------------------------------- every geo() default and xacro key
GEO_CONSUMERS = [
    'src/igvc_planning/igvc_planning/grasp_plan.py',
    'src/igvc_planning/igvc_planning/task_state_machine_node.py',
    'src/igvc_planning/igvc_planning/local_planner_node.py',
    'src/igvc_perception/igvc_perception/arm_view.py',
    'src/igvc_perception/igvc_perception/camera_node.py',
    'src/igvc_perception/igvc_perception/lane_estimator_node.py',
    'src/igvc_control/igvc_control/arm_ik_solver_node.py',
    'src/igvc_control/igvc_control/arm_manipulator_node.py',
    'src/igvc_localization/igvc_localization/pose_estimator_node.py',
    'src/igvc_localization/igvc_localization/slip_detector_node.py',
    'src/igvc_simulation/igvc_simulation/simulated_mega_bridge.py',
    'src/igvc_perception/igvc_perception/lidar_obstacle_node.py',
    'src/igvc_perception/igvc_perception/dynamic_obstacle_node.py',
    'tools/validation/robust/s2_camera.py',
]
XACRO = 'src/igvc_description/urdf/rover.urdf.xacro'


def test_every_geo_default_equals_the_yaml():
    """geo('key', <default>) everywhere: the key exists in the yaml and the fallback default is the yaml value (scalars and lists)."""
    g = geo()
    seen = 0
    for rel in GEO_CONSUMERS:
        for key, default in re.findall(r"""geo\(['"](\w+)['"],\s*(-?[0-9.]+|\[[^\]]*\])""", read(rel)):
            assert key in g, f'{rel}: geo key {key!r} is not in {GEO_YAML}'
            want = yaml.safe_load(default)
            if isinstance(want, list):
                assert [float(v) for v in g[key]] == [float(v) for v in want], f'{rel}: {key} default {want} != yaml {g[key]}'
            else:
                assert abs(float(g[key]) - float(want)) < 1e-12, f'{rel}: {key} default {want} != yaml {g[key]}'
            seen += 1
    assert seen >= 60, f'only {seen} geo() defaults found: did a consumer stop reading the yaml?'


def test_every_xacro_geo_key_exists():
    g = geo()
    keys = set(re.findall(r"geo\['(\w+)'\]", read(XACRO)))
    missing = keys - set(g)
    assert not missing, f'xacro reads keys missing from the yaml: {missing}'
    for k in ('lidar_z', 'imu_x', 'imu_y', 'imu_z', 'camera_z', 'arm_base_x', 'arm_base_z', 'arm_waist_z', 'arm_shoulder_z',
              'arm_upper_arm_length', 'arm_forearm_length', 'servo_effort_nm', 'gripper_finger_length', 'gripper_finger_width',
              'gripper_finger_thickness', 'gripper_finger_offset', 'gripper_finger_radius', 'gripper_finger_z',
              'gripper_finger_min', 'gripper_finger_max', 'gripper_finger_effort_nm', 'camera_hfov', 'camera_width_px',
              'camera_height_px', 'arm_waist_min', 'arm_waist_max', 'arm_shoulder_min', 'arm_shoulder_max', 'arm_elbow_min',
              'arm_elbow_max', 'arm_wrist_min', 'arm_wrist_max'):
        assert k in keys, f'xacro does not read {k} from robot_geometry.yaml'


def test_no_stray_geometry_literals_left():
    x = read(XACRO)
    for old in ('wheel_radius + 0.05', 'wheel_radius + 0.10', 'chassis_height + wheel_radius + 0.05', 'chassis_length/2 - 0.10',
                'lower="-0.78"', 'lower="-2.09"', 'upper="0.52"', 'effort="1.1"', 'lower="-0.6"', 'length="0.15"',
                'length="0.14"', 'size="0.012 0.015 0.07"', '0.025 * cos', '<horizontal_fov>1.48', '<width>640', '<height>480'):
        assert old not in x, f'hard-coded geometry {old!r} still in the xacro'
    gp = read('src/igvc_planning/igvc_planning/grasp_plan.py')
    for old in ('ARM_BASE_X = 0.', 'ARM_BASE_Z = 0.', 'LINKS = (0.', 'H0 = 0.', 'JOINT_MIN = (-', 'JOINT_MAX = (1', 'SERVO_LIMIT_NM = 1',
                'DECK_HALF_WIDTH = 0.', 'DECK_FRONT_X = 0.', "'x': 0.03"):
        assert old not in gp, f'grasp_plan.py still hard-codes {old!r}'
    av = read('src/igvc_perception/igvc_perception/arm_view.py')
    assert 'arm_base=(0.275' not in av and '(0.15, 0.14, 0.08))' not in av and "get('h0', 0.12)" not in av
    ik = read('src/igvc_control/igvc_control/arm_ik_solver_node.py')
    for name in ('link_1', 'link_2', 'link_3', 'waist_height'):
        assert re.search(r"declare_parameter\('%s',\s*(round\()?geo\(" % name, ik), f'arm_ik_solver_node {name} default is not read from the yaml'
    for rel, params in (('src/igvc_perception/igvc_perception/camera_node.py',
                         ('camera_x_m', 'camera_z_m', 'camera_pitch_rad', 'arm_base_x_m', 'arm_base_z_m', 'payload_radius_m',
                          'payload_height_m', 'payload_base_z_m', 'camera_focal_length_px', 'grasp_object_height_m')),
                        ('src/igvc_planning/igvc_planning/task_state_machine_node.py',
                         ('camera_x_m', 'camera_z_m', 'camera_pitch_rad', 'camera_focal_px', 'camera_width_px', 'camera_height_px',
                          'arm_base_z_m', 'payload_radius_m', 'payload_base_z_m', 'grasp_object_height_m'))):
        txt = read(rel)
        for p in params:
            assert re.search(r"declare_parameter\('%s',\s*geo\(" % p, txt), f'{rel}: {p} default is not read from the yaml'
    assert re.search(r"declare_parameter\('grasp_object_width_m',\s*2 \* geo\('payload_radius'", read('src/igvc_perception/igvc_perception/camera_node.py'))


def test_python_constants_equal_the_yaml():
    """Import the pure modules and compare the loaded constants with the yaml (the loader falls back to defaults without the
    installed package, so this also holds then, because the defaults equal the yaml by test_every_geo_default_equals_the_yaml)."""
    import math
    sys.path[:0] = [os.path.join(ROOT, 'src', 'igvc_planning'), os.path.join(ROOT, 'src', 'igvc_perception')]
    from igvc_planning import grasp_plan as gp
    from igvc_perception import arm_view as av
    g = geo()
    assert gp.ARM_BASE_X == g['arm_base_x'] and gp.ARM_BASE_Z == g['arm_base_z']
    assert gp.LINKS == (g['arm_upper_arm_length'], g['arm_forearm_length'], g['arm_wrist_to_grasp']) == av.ARM_LINKS
    assert abs(gp.H0 - (g['arm_waist_z'] + g['arm_shoulder_z'])) < 1e-9 and gp.H0 == av.ARM_H0
    assert av.ARM_BASE == (g['arm_base_x'], 0.0, g['arm_base_z'])
    assert gp.JOINT_MIN == (g['arm_waist_min'], g['arm_shoulder_min'], g['arm_elbow_min'], g['arm_wrist_min'])
    assert gp.JOINT_MAX == (g['arm_waist_max'], g['arm_shoulder_max'], g['arm_elbow_max'], g['arm_wrist_max'])
    assert gp.SERVO_LIMIT_NM == g['servo_effort_nm']
    assert gp.DECK_HALF_WIDTH == g['chassis_width'] / 2 and gp.DECK_FRONT_X == g['chassis_length'] / 2
    stow = tuple(math.radians(a) for a in g['arm_stow_deg'])
    if g.get('arm_dof', 4) == 3:
        stow = stow[:3] + (g['arm_wrist_fixed'],)     # no wrist servo: the wrist slot is the fixed gripper mount angle
    assert gp.STOW == stow
    assert gp.ARM_DOF == g['arm_dof'] and gp.WRIST_FIXED == g['arm_wrist_fixed']
    assert gp.HOLDING_AREA == {'x': g['holding_x'], 'y': g['holding_y'], 'phi': g['holding_phi'], 'clear_m': g['holding_clear_m'],
                               'radius_m': g['payload_radius'], 'height_m': g['payload_height']}


def test_literal_geometry_fallbacks_equal_the_yaml():
    """Places that keep a plain number (pure modules, tuner catalogue, s4_params.yaml) must hold the yaml value."""
    import inspect
    sys.path[:0] = [os.path.join(ROOT, 'src', 'igvc_perception'), os.path.join(ROOT, 'tools', 'tuning')]
    from igvc_perception.lane_geometry import GroundProjector
    from igvc_perception.payload_shape import CameraModel
    from igvc_perception.zone_edge import ZoneEdgeDetector
    g = geo()

    def default(fn, name):
        return inspect.signature(fn).parameters[name].default

    assert default(GroundProjector, 'cam_x') == g['camera_x'] and default(GroundProjector, 'cam_z') == g['camera_z']
    assert default(CameraModel, 'cam_x') == g['camera_x'] and default(CameraModel, 'cam_z') == g['camera_z']
    assert default(ZoneEdgeDetector, 'cam_x') == g['camera_down_x'] and default(ZoneEdgeDetector, 'cam_z') == g['camera_down_z']
    assert default(GroundProjector, 'pitch') == g['camera_pitch'] and default(CameraModel, 'pitch') == g['camera_pitch']
    cat = read('tools/tuning/tuner_catalog.py')
    for name, key in (('cam_x', 'camera_x'), ('cam_z', 'camera_z'), ('down_cam_x', 'camera_down_x'), ('down_cam_y', 'camera_down_y'),
                      ('down_cam_z', 'camera_down_z'), ('down_cam_pitch', 'camera_down_pitch'), ('lidar_x', 'lidar_x')):
        assert first_float(r"'%s', (-?[0-9.]+)," % name, cat, name) == g[key], f'tuner_catalog {name} default != yaml {key}'
    s4 = yaml.safe_load(read('tools/validation/robust/s4_params.yaml'))
    assert s4['servo']['max_effort_nm'] == g['servo_effort_nm']
