"""Geometry tab of the tuning GUI: every geometry value is editable, the node parameters that replaced hard-coded constants keep the
old default, and the YAML editor changes only the number of a key."""
import ast
import os
import re
import sys

import yaml

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'tools', 'tuning'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'igvc_description'))
sys.path.insert(0, os.path.dirname(__file__))

import tuner_catalog as C       # noqa: E402
import tuner_geometry as G      # noqa: E402
import tuner_profiles as P      # noqa: E402
from test_tuner_profiles import SCANS, NONLITERAL       # noqa: E402

YAML_PATH = os.path.join(ROOT, 'src', 'igvc_description', 'config', 'robot_geometry.yaml')
GEO = yaml.safe_load(open(YAML_PATH))['robot_geometry']

# (node, parameter) -> the constant that was hard-coded (or the geo() fallback) before this change
OLD_CONSTANTS = {   # lidar_x, lidar_z and the footprint were re-measured on the real rover on 2026-12-17
    ('dynamic_obstacle_node', 'lidar_x'): 0.28,                  # was `ob.x + 0.425` in _to_track_frame
    ('local_planner_node', 'footprint_length'): 0.98,            # was class constant HALF_L = geo(...) / 2
    ('local_planner_node', 'footprint_width'): 0.71,
    ('local_planner_node', 'lidar_x'): 0.28,                     # was class constant LIDAR_X
    ('local_planner_node', 'tape_view_hfov'): 1.229,             # was a literal duplicate of camera_hfov
    ('lidar_obstacle_node', 'footprint_length'): 0.98, 
    ('lidar_obstacle_node', 'footprint_width'): 0.71, 
    ('lidar_obstacle_node', 'lidar_x'): 0.28, 
    ('lidar_obstacle_node', 'lidar_self_margin'): 0.03,
    ('lane_estimator_node', 'lidar_x'): 0.28,                    # was the literal 0.425
    ('checkpoint_correction_node', 'lidar_x'): 0.28, 
    ('checkpoint_correction_node', 'lidar_z'): 0.30,             # was geo('wheel_radius') + 0.05
    ('task_state_machine_node', 'lidar_x'): 0.28,                # was geo('lidar_x', 0.425) inside obs_cb
}


def declared_default_call(node, param):
    """The AST of the default argument of declare_parameter(param, <default>) in the node source."""
    tree = ast.parse(open(os.path.join(ROOT, C.NODE_SOURCES[node]), encoding='utf-8').read())
    for n in ast.walk(tree):
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == 'declare_parameter' \
                and n.args and isinstance(n.args[0], ast.Constant) and n.args[0].value == param:
            return n.args[1]
    raise AssertionError('%s does not declare %s' % (node, param))


def test_every_geometry_item_is_in_the_yaml():
    for it in G.ITEMS:
        assert it.key in GEO, it.key
        assert it.lo <= GEO[it.key] <= it.hi, '%s = %r outside [%r, %r]' % (it.key, GEO[it.key], it.lo, it.hi)


def test_xacro_reads_only_keys_that_exist_and_sensor_poses_are_complete():
    text = open(os.path.join(ROOT, 'src/igvc_description/urdf/rover.urdf.xacro'), encoding='utf-8').read()
    for key in set(re.findall(r"geo\['([a-z_0-9]+)'\]", text)):
        assert key in GEO, 'xacro reads geo[%s] but the yaml has no such key' % key
    for name, keys in G.SENSORS.items():
        for k in keys:
            assert k in G.ITEMS_BY_KEY and k in GEO, k
            assert "geo['%s']" % k in text, 'the URDF does not use %s' % k       # x, y, z, roll, pitch, yaw all reach the URDF


def test_new_sensor_pose_keys_default_to_zero():
    for name, keys in G.SENSORS.items():
        for k in keys:
            if k.endswith(('_y', '_roll', '_yaw')) or (name != 'camera' and k.endswith('_pitch')):
                if k not in ('imu_y', 'camera_y'):     # camera_y tape-measured 2026-12-17 (0.145 m left)
                    assert GEO[k] == 0.0, k


def test_targets_are_declared_and_follow_the_yaml_key():
    for it in G.ITEMS:
        for node, param, live in it.targets:
            d = declared_default_call(node, param)
            # the default must come from geo('<key>', <old value>) (possibly nested), so the yaml is the source of truth
            geo_keys = [c.args[0].value for c in ast.walk(d) if isinstance(c, ast.Call) and getattr(c.func, 'id', '') == 'geo'
                        and c.args and isinstance(c.args[0], ast.Constant)]
            assert it.key in geo_keys, '%s.%s default does not read geometry key %s (%s)' % (node, param, it.key, ast.unparse(d))


def test_live_flag_matches_the_code():
    for it in G.ITEMS:
        for node, param, live in it.targets:
            _, reads = SCANS[node]
            later = any(f not in ('__init__', None) for f in reads.get(param, set()))
            if (node, param) in C.STARTUP_ONLY_EVEN_IF_READ_LATER:
                later = False
            if (node, param) in C.LIVE_VIA_CALLBACK:
                later = True            # read in __init__ and kept live by the node's set-parameters callback
            assert live == later, '%s.%s: live=%s but the code says %s' % (node, param, live, later)


def test_new_parameters_keep_the_old_default():
    for (node, param), old in OLD_CONSTANTS.items():
        d = declared_default_call(node, param)
        geo_calls = [c for c in ast.walk(d) if isinstance(c, ast.Call) and getattr(c.func, 'id', '') == 'geo']
        assert geo_calls, '%s.%s is not read from the geometry yaml' % (node, param)
        for c in geo_calls:
            if len(c.args) > 1:
                try:
                    fb = ast.literal_eval(c.args[1])
                except Exception:      # noqa: BLE001
                    continue            # nested geo(...) + 0.05: checked through the yaml value below
                if c.args[0].value != 'wheel_radius':
                    assert abs(fb - old) < 1e-12, '%s.%s fallback %r != old constant %r' % (node, param, fb, old)
        key = geo_calls[0].args[0].value
        assert abs(GEO[key] - old) < 1e-9, '%s: yaml value %r != old constant %r (default would change)' % (key, GEO[key], old)


def test_no_hardcoded_lidar_offset_left_in_dynamic_obstacle_node():
    src = open(os.path.join(ROOT, C.NODE_SOURCES['dynamic_obstacle_node'])).read()
    code = '\n'.join(l.split('#')[0] for l in src.splitlines())
    assert '0.425' not in code.replace("geo('lidar_x', 0.425)", '')


def test_stale_rover_params_keys_have_no_reader():
    """rover_params.yaml still has wheel_base 0.720 / wheel_separation (conflicts with robot_geometry.yaml wheelbase 0.754): nothing reads them."""
    for d in ('igvc_planning', 'igvc_localization', 'igvc_perception', 'igvc_control', 'igvc_bringup', 'igvc_description'):
        for dp, _, fs in os.walk(os.path.join(ROOT, 'src', d)):
            for f in fs:
                if f.endswith('.py'):
                    t = open(os.path.join(dp, f), encoding='utf-8').read()
                    assert 'wheel_base' not in t and 'wheel_separation' not in t, f


def test_lidar_self_mask_explicit_values_equal_defaults():
    import numpy as np
    from igvc_description.geometry import lidar_self_mask
    x = np.linspace(-1.5, 1.5, 61)
    y = np.linspace(-0.8, 0.8, 61)
    a = lidar_self_mask(x, y)
    b = lidar_self_mask(x, y, 0.03, 0.98, 0.71, 0.28)     # tape-measured values (2026-12-17)
    assert (a == b).all()


# ------------------------------------------------------------------ yaml text editing
def test_update_yaml_text_changes_only_the_number():
    old = open(YAML_PATH, encoding='utf-8').read()
    new = G.update_yaml_text(old, {'footprint_length': 1.0, 'lidar_x': 0.5, 'camera_pitch': 0.1})
    assert new != old
    ol, nl = old.splitlines(), new.splitlines()
    assert len(ol) == len(nl)
    changed = [(a, b) for a, b in zip(ol, nl) if a != b]
    assert len(changed) == 3
    for a, b in changed:
        assert a.split(':')[0] == b.split(':')[0]
        ca, cb = a.partition('#')[2], b.partition('#')[2]
        assert ca == cb, 'comment changed'
    v = yaml.safe_load(new)['robot_geometry']
    assert v['footprint_length'] == 1.0 and v['lidar_x'] == 0.5 and v['camera_pitch'] == 0.1
    assert {k: x for k, x in v.items() if k not in ('footprint_length', 'lidar_x', 'camera_pitch')} == \
        {k: x for k, x in GEO.items() if k not in ('footprint_length', 'lidar_x', 'camera_pitch')}


def test_update_yaml_text_idempotent_and_missing_key():
    old = open(YAML_PATH, encoding='utf-8').read()
    vals = G.read_values(YAML_PATH)
    assert G.update_yaml_text(old, {k: vals[k] for k in ('wheel_radius', 'camera_hfov', 'camera_focal_px')}) == old
    try:
        G.update_yaml_text(old, {'no_such_key': 1.0})
        assert False
    except KeyError:
        pass


def test_fmt_number():
    assert G.fmt_number(0.1) == '0.1'
    assert G.fmt_number(2.0) == '2.0'
    assert G.fmt_number(640.0, int_style=True) == '640'
    assert float(G.fmt_number(0.000123)) == 0.000123
    assert float(G.fmt_number(1.2290)) == 1.229


def test_every_sensor_key_of_the_yaml_has_a_geometry_item():
    """Every lidar_ / imu_ / camera_ / ultrasonic_ key (and the body and arm-base keys) of robot_geometry.yaml is editable in the GUI."""
    for k in GEO:
        if k.startswith(G.UNEDITED_PREFIXES):
            continue
        assert k in G.ITEMS_BY_KEY, 'robot_geometry.yaml key %s has no GeoItem (not editable in the Geometry tab)' % k


def test_ultrasonic_group_is_complete_and_matches_the_planner_pose_model():
    keys = [i.key for i in G.ITEMS if i.group == G.G_ULTRA]
    assert set(keys) == {k for k in GEO if k.startswith('ultrasonic_')}
    import tuner_views as V
    sys.path.insert(0, os.path.join(ROOT, 'src', 'igvc_planning'))
    from igvc_planning.ultrasonic_avoidance import compute_sensor_poses
    yaws = {n: GEO['ultrasonic_%s_yaw' % n] for n in ('fl', 'fr', 'rl', 'rr', 'rear')}
    want = compute_sensor_poses(GEO['chassis_length'], GEO['chassis_width'], GEO['ultrasonic_corner_inset_x'],
                                GEO['ultrasonic_corner_inset_y'], GEO['ultrasonic_rear_inset_x'], yaws)
    got = V.ultrasonic_poses(GEO)
    assert set(got) == set(want)
    for n in want:
        assert all(abs(a - b) < 1e-9 for a, b in zip(got[n], want[n])), n


def test_ultrasonic_help_names_the_model_limit():
    what, find, how = G.help_for(G.ITEMS_BY_KEY['ultrasonic_corner_inset_x'])
    assert 'cannot place a sensor' in what and 'Tape-measure' in find
    assert 'protractor' in G.help_for(G.ITEMS_BY_KEY['ultrasonic_fl_yaw'])[1].lower()


def test_every_yaml_value_survives_the_editor_rounding():
    """The editor rounds to the decimals of the step: a value with more decimals would be rewritten by Save to YAML without the user touching it."""
    for it in G.ITEMS:
        assert abs(round(GEO[it.key], it.decimals) - GEO[it.key]) < 1e-9, '%s = %r has more decimals than the step %r' % (it.key, GEO[it.key], it.step)
