"""Every place that hard-codes the rover's geometry must agree, so a number from the mech team is changed everywhere or the test fails.

Reads (never imports) the URDF, rover_params.yaml, the Mega firmware config.h, the simulated bridge, the slip detector, the pose
estimator and the planner footprint. Source of truth today: the URDF xacro properties (wheel_radius, track_width, wheel_width, wheelbase).
Derived footprint: overall length = wheelbase + 2 * wheel_radius, overall width = track_width + wheel_width (0.954 x 0.733 m per the PDFs).
"""
import os
import re

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))


def read(rel):
    with open(os.path.join(ROOT, rel)) as f:
        return f.read()


def first_float(pattern, text, what):
    m = re.search(pattern, text, re.M)
    assert m, f'could not find {what}'
    return float(m.group(1))


def xacro_prop(name):
    return first_float(r'<xacro:property name="%s"\s+value="([0-9.]+)"' % name, read('src/igvc_description/urdf/rover.urdf.xacro'), f'xacro {name}')


def param_default(rel, name):
    return first_float(r"declare_parameter\('%s',\s*([0-9.]+)\)" % name, read(rel), f'{name} default in {rel}')


def radii():
    return {
        'urdf': xacro_prop('wheel_radius'),
        'rover_params.yaml': first_float(r'^\s*wheel_radius:\s*([0-9.]+)', read('src/igvc_bringup/config/rover_params.yaml'), 'wheel_radius'),
        'mega config.h': first_float(r'WHEEL_RADIUS\s*=\s*([0-9.]+)f', read('firmware/mega_controller/include/config.h'), 'WHEEL_RADIUS'),
        'simulated bridge': param_default('src/igvc_simulation/igvc_simulation/simulated_esp32_bridge.py', 'wheel_radius'),
        'slip detector': param_default('src/igvc_localization/igvc_localization/slip_detector_node.py', 'wheel_radius'),
        'pose estimator': param_default('src/igvc_localization/igvc_localization/pose_estimator_node.py', 'wheel_radius'),
    }


def tracks():
    return {
        'urdf': xacro_prop('track_width'),
        'rover_params.yaml': first_float(r'^\s*wheel_separation:\s*([0-9.]+)', read('src/igvc_bringup/config/rover_params.yaml'), 'wheel_separation'),
        'mega config.h': first_float(r'TRACK_WIDTH\s*=\s*([0-9.]+)f', read('firmware/mega_controller/include/config.h'), 'TRACK_WIDTH'),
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
    planner = read('src/igvc_planning/igvc_planning/local_planner_node.py')
    half_l = first_float(r'HALF_L\s*=\s*([0-9.]+)', planner, 'HALF_L')
    half_w = first_float(r'HALF_W\s*=\s*([0-9.]+)', planner, 'HALF_W')
    length = xacro_prop('wheelbase') + 2 * xacro_prop('wheel_radius')
    width = xacro_prop('track_width') + xacro_prop('wheel_width')
    assert abs(2 * half_l - length) < 1e-3, f'planner length {2 * half_l:.3f} vs URDF overall length {length:.3f}'
    assert abs(2 * half_w - width) < 1e-3, f'planner width {2 * half_w:.3f} vs URDF overall width {width:.3f}'
