"""Every place that hard-codes the rover's geometry must agree, so a number from the mech team is changed everywhere or the test fails.

Source of truth: src/igvc_description/config/robot_geometry.yaml (read by the URDF via xacro.load_yaml, by the Python nodes as parameter
defaults, and turned into firmware/mega_controller/include/geometry_gen.h by tools/geometry/gen_firmware_geometry.py).
Reads (never imports) the URDF, rover_params.yaml, the Mega firmware config.h, the simulated bridge, the slip detector, the pose
estimator and the planner footprint.
Derived footprint: overall length = wheelbase + 2 * wheel_radius, overall width = track_width + wheel_width (0.954 x 0.733 m per the PDFs).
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
        'simulated bridge': param_default('src/igvc_simulation/igvc_simulation/simulated_esp32_bridge.py', 'wheel_radius'),
        'slip detector': param_default('src/igvc_localization/igvc_localization/slip_detector_node.py', 'wheel_radius'),
        'pose estimator': param_default('src/igvc_localization/igvc_localization/pose_estimator_node.py', 'wheel_radius'),
    }


def tracks():
    return {
        'urdf': xacro_prop('track_width'),
        'rover_params.yaml': first_float(r'^\s*wheel_separation:\s*([0-9.]+)', read('src/igvc_bringup/config/rover_params.yaml'), 'wheel_separation'),
        'mega geometry_gen.h': first_float(r'TRACK_WIDTH\s*=\s*([0-9.]+)f', read('firmware/mega_controller/include/geometry_gen.h'), 'TRACK_WIDTH'),
        'simulated bridge': param_default('src/igvc_simulation/igvc_simulation/simulated_esp32_bridge.py', 'track_width'),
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
    assert abs(g['chassis_length'] / 2 + 0.05 - g['lidar_x']) < 1e-9
    assert abs(g['chassis_length'] / 2 - 0.05 - g['camera_x']) < 1e-9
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
