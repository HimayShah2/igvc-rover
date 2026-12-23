"""Tests for the pure parts of the IGVC tuning GUI (tools/tuning): profiles, config export, parameter catalogue."""
import ast
import collections
import os
import sys

import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'tools', 'tuning'))

import tuner_catalog as C       # noqa: E402
import tuner_profiles as P      # noqa: E402
import tuner_steps as S         # noqa: E402


# ------------------------------------------------------------------ source scan (declare_parameter / get_parameter)
def scan_node(path):
    """({name: literal default or NONLITERAL}, {name: set of function names that read it})."""
    tree = ast.parse(open(os.path.join(ROOT, path), encoding='utf-8').read())
    decl, reads = {}, collections.defaultdict(set)

    def visit(node, fn):
        for ch in ast.iter_child_nodes(node):
            nf = ch.name if isinstance(ch, ast.FunctionDef) else fn
            if isinstance(ch, ast.Call):
                if isinstance(ch.func, ast.Attribute) and ch.func.attr == 'declare_parameter' and ch.args \
                        and isinstance(ch.args[0], ast.Constant):
                    d = ch.args[1] if len(ch.args) > 1 else None
                    try:
                        decl[ch.args[0].value] = ast.literal_eval(d)
                    except Exception:      # noqa: BLE001
                        decl[ch.args[0].value] = NONLITERAL
                elif ch.args and isinstance(ch.args[0], ast.Constant) and isinstance(ch.args[0].value, str):
                    f = ch.func
                    if (isinstance(f, ast.Attribute) and f.attr in ('get_parameter', 'get_parameter_or')) or \
                            (isinstance(f, ast.Name) and f.id != 'geo'):
                        reads[ch.args[0].value].add(fn)
            visit(ch, nf)
    visit(tree, None)
    return decl, reads


NONLITERAL = object()
SCANS = {n: scan_node(p) for n, p in C.NODE_SOURCES.items()}


# ------------------------------------------------------------------ catalogue
def test_catalog_not_empty_and_unique():
    assert len(C.CATALOG) > 100
    assert len(set(p.key for p in C.CATALOG)) == len(C.CATALOG)
    assert [t for t in C.TABS if not C.params_for_tab(t)] == []


def test_every_catalogued_name_is_declared_in_src():
    for p in C.CATALOG:
        assert p.node in SCANS, 'no source file for ' + p.node
        decl, _ = SCANS[p.node]
        assert p.name in decl, '%s / %s is not declared by %s' % (p.node, p.name, C.NODE_SOURCES[p.node])


def test_literal_defaults_equal_the_code():
    for p in C.CATALOG:
        d = SCANS[p.node][0][p.name]
        if d is NONLITERAL or d is None:
            continue
        assert P.values_equal(d, p.default), '%s / %s: code default %r, catalogue %r' % (p.node, p.name, d, p.default)


def test_restart_flag_matches_the_code():
    for p in C.CATALOG:
        _, reads = SCANS[p.node]
        later = any(f not in ('__init__', None) for f in reads.get(p.name, set()))
        expect_restart = not later
        if p.key in C.STARTUP_ONLY_EVEN_IF_READ_LATER:
            expect_restart = True
        if p.key in C.LIVE_VIA_CALLBACK:
            expect_restart = False
        assert p.restart == expect_restart, '%s / %s: restart=%s but the code says %s' % (p.node, p.name, p.restart, expect_restart)


def test_editor_limits_are_sane():
    for p in C.CATALOG:
        assert p.kind in ('float', 'int', 'bool', 'str', 'choice')
        if p.kind in ('float', 'int'):
            assert p.lo < p.hi and p.step > 0, p.key
            assert p.lo <= p.default <= p.hi, '%s default %r outside [%r, %r]' % (p.key, p.default, p.lo, p.hi)
        if p.kind == 'choice':
            assert p.default in p.choices
        if p.kind == 'bool':
            assert isinstance(p.default, bool)
        assert p.desc and len(p.desc) < 200, p.key
        assert p.desc.rstrip()[-1] in '.)', 'description of %s should end with a full stop' % (p.key,)


def test_expected_nodes_are_the_ten_of_the_brief():
    assert sorted(C.EXPECTED_NODES) == sorted([
        'serial_bridge_node', 'pose_estimator_node', 'local_planner_node', 'task_state_machine_node', 'lane_estimator_node',
        'lidar_obstacle_node', 'dynamic_obstacle_node', 'camera_node', 'checkpoint_correction_node', 'slip_detector_node'])


def test_steps_refer_to_catalogue_and_real_scripts():
    ids = [s['id'] for s in S.STEPS]
    assert len(ids) == len(set(ids))
    for s in S.STEPS:
        for k in s['params']:
            assert tuple(k) in C.CATALOG_BY_KEY, 'step %s: unknown parameter %s' % (s['id'], k)
        for c in s['commands']:
            if c['needs'] and not c['needs'].startswith('tools/real/'):     # tools/real/* exist only on origin/real-rover
                assert os.path.exists(os.path.join(ROOT, c['needs'])), c['needs']
    # the 13 numbered steps of the guide are all there
    for n in range(0, 14):
        assert any(i == str(n) or i.startswith(str(n)) for i in ids)


def test_monitor_state():
    ms = C.monitor_state
    assert ms('/imu/data', 100, 99.0, object(), 1)[0] == 'green'
    assert ms('/imu/data', 100, 70.0, object(), 1)[0] == 'amber'
    assert ms('/imu/data', 100, 20.0, object(), 1)[0] == 'red'
    assert ms('/imu/data', 100, 0.0, None, 0) == ('red', 'no publisher')
    assert ms('/scan', 10, 0.0, None, 1)[0] == 'red'

    class V:
        class vector:
            z = 0.5
    assert ms('/vo_speed', None, 10.0, V, 1)[0] == 'green'
    V.vector.z = 0.1
    assert ms('/vo_speed', None, 10.0, V, 1)[0] == 'amber'
    assert ms('/vo_speed', None, 0.0, None, 0)[0] == 'red'

    class B:
        data = True
    assert ms('/estop', None, 0.0, B, 1)[0] == 'red'
    B.data = False
    assert ms('/estop', None, 0.0, B, 1)[0] == 'green'


# ------------------------------------------------------------------ profiles
def test_values_equal():
    assert P.values_equal(1, 1.0)
    assert P.values_equal(0.1 + 0.2, 0.3)
    assert not P.values_equal(True, 1)
    assert not P.values_equal(0.5, 0.6)
    assert P.values_equal([1, 2.0], [1.0, 2])
    assert P.values_equal('a', 'a')


def test_profile_roundtrip_and_meta(tmp_path):
    path = str(tmp_path / 'sub' / 'p.yaml')
    params = {'local_planner_node': {'max_v': 0.5, 'corridor_mode': False}, 'pose_estimator_node': {'speed_source': 'flow', 'yaw_tare_samples': 25}}
    P.save_profile(path, params, {'steps_done': ['0', '3c']})
    got, meta = P.load_profile(path)
    assert got == params
    assert meta == {'steps_done': ['0', '3c']}
    # format: ROS 2 parameter file
    import yaml
    doc = yaml.safe_load(open(path))
    assert doc['local_planner_node']['ros__parameters']['max_v'] == 0.5
    # meta update keeps the values
    P.update_meta(path, steps_done=['0'])
    got2, meta2 = P.load_profile(path)
    assert got2 == params and meta2['steps_done'] == ['0']
    # meta into a new file
    p2 = str(tmp_path / 'new.yaml')
    P.update_meta(p2, steps_done=['1'])
    assert P.load_profile(p2) == ({}, {'steps_done': ['1']})


def test_read_normalises_names_and_rejects_bad_files(tmp_path):
    f = tmp_path / 'a.yaml'
    f.write_text("/ns/local_planner_node:\n  ros__parameters:\n    max_v: 0.4\n    grp:\n      sub: 3\n/**:\n  ros__parameters:\n    x: 1\n")
    got = P.read_yaml_params(str(f))
    assert got['local_planner_node'] == {'max_v': 0.4, 'grp.sub': 3}
    assert got['**'] == {'x': 1}
    bad = tmp_path / 'b.yaml'
    bad.write_text('local_planner_node:\n  max_v: 0.4\n')
    with pytest.raises(ValueError):
        P.read_yaml_params(str(bad))
    bad.write_text('- a\n- b\n')
    with pytest.raises(ValueError):
        P.read_yaml_params(str(bad))


def test_profile_file_is_valid_for_ros2_params_loader(tmp_path):
    """The file (with the igvc_tuner section) must still be a mapping node -> ros__parameters, the only shape rcl accepts."""
    import yaml
    path = str(tmp_path / 'p.yaml')
    P.save_profile(path, {'local_planner_node': {'max_v': 0.5}}, {'steps_done': ['1']})
    doc = yaml.safe_load(open(path))
    assert all(set(v) == {'ros__parameters'} for v in doc.values())


def test_diff_params():
    a = {'n1': {'x': 1.0, 'y': 2, 'z': True}, 'igvc_tuner': {'steps_done': []}}
    b = {'n1': {'x': 1.0, 'y': 3, 'w': 'a'}, 'n2': {'q': 1}}
    rows = P.diff_params(a, b)
    d = {(n, k): (va, vb) for n, k, va, vb in rows}
    assert d[('n1', 'y')] == (2, 3)
    assert d[('n1', 'z')] == (True, P.MISSING)
    assert d[('n1', 'w')] == (P.MISSING, 'a')
    assert ('n1', 'x') not in d
    assert ('n2', 'q') in d
    assert not any(n == 'igvc_tuner' for n, *_ in rows)
    assert 'No differences' in P.format_diff([])
    assert 'y' in P.format_diff(rows)
    assert P.diff_params({'n': {'a': 1}}, {'n': {'a': 1.0}}) == []
    assert P.diff_params(a, b, nodes=['n2']) == [('n2', 'q', P.MISSING, 1)]


def test_config_baseline_wildcard_and_node_override(tmp_path):
    f = tmp_path / 'c.yaml'
    f.write_text("/**:\n  ros__parameters:\n    min_range: 0.2\n    gap_threshold: 0.3\nlidar_obstacle_node:\n  ros__parameters:\n    min_range: 0.5\n")
    b = P.config_baseline(str(f), {'lidar_obstacle_node', 'local_planner_node'})
    assert b['lidar_obstacle_node'] == {'min_range': 0.5, 'gap_threshold': 0.3}
    assert b['local_planner_node'] == {'min_range': 0.2, 'gap_threshold': 0.3}
    assert P.config_baseline(str(tmp_path / 'missing.yaml')) == {}


def test_real_config_file_parses_and_has_lidar_values():
    b = P.config_baseline(P.CONFIG_FILE, {'lidar_obstacle_node'})
    assert b['lidar_obstacle_node']['scan_fov_deg'] == 200.0   # owner 2026-12-24: use 200 deg (the real LiDAR sees 230)


def test_export_to_config_keeps_old_text_and_is_idempotent():
    old = "/**:\n  ros__parameters:\n    # a comment\n    wheel_radius: 0.100   # m\n    max_range: 8.0\n"
    new1 = P.export_to_config_text(old, {'local_planner_node': {'max_v': 0.5}})
    assert new1.startswith(old.rstrip('\n'))
    assert '# a comment' in new1 and 'wheel_radius: 0.100   # m' in new1
    assert P.BLOCK_BEGIN in new1 and P.BLOCK_END in new1
    # merge with a second export, update of the same key
    new2 = P.export_to_config_text(new1, {'local_planner_node': {'max_v': 0.45, 'max_w': 1.0}, 'pose_estimator_node': {'motor_gain': 0.9}})
    import yaml
    doc = P.parse_params_doc(yaml.safe_load(new2))
    assert doc['local_planner_node'] == {'max_v': 0.45, 'max_w': 1.0}
    assert doc['pose_estimator_node'] == {'motor_gain': 0.9}
    assert doc['**']['wheel_radius'] == 0.1
    assert new2.count(P.BLOCK_BEGIN) == 1
    assert P.export_to_config_text(new2, {'local_planner_node': {'max_v': 0.45}}) == new2
    assert 'max_v' in P.unified_diff(old, new1)


def test_export_refuses_hand_written_node_section():
    old = "/**:\n  ros__parameters:\n    a: 1\nlocal_planner_node:\n  ros__parameters:\n    max_v: 0.3\n"
    with pytest.raises(ValueError):
        P.export_to_config_text(old, {'local_planner_node': {'max_v': 0.5}})


def test_backup_file(tmp_path):
    f = tmp_path / 'c.yaml'
    f.write_text('abc')
    dst = P.backup_file(str(f), str(tmp_path / 'bk'))
    assert open(dst).read() == 'abc'


def test_example_profile_loads():
    params, meta = P.load_profile(os.path.join(P.PROFILE_DIR, 'example_profile.yaml'))
    assert params['pose_estimator_node']['motor_gain'] == 0.92
    assert meta['steps_done'] == ['0', '1', '2']
    for node, vals in params.items():
        for name in vals:
            assert (node, name) in C.CATALOG_BY_KEY, 'example profile names an unknown parameter %s / %s' % (node, name)
