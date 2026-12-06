"""Help texts of the tuning GUI: every parameter and geometry value has the three parts, and the generated doc is current."""
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'tools', 'tuning'))

import gen_tuning_docs as D     # noqa: E402
import tuner_catalog as C       # noqa: E402
import tuner_geometry as G      # noqa: E402


def test_every_parameter_has_the_three_help_parts():
    assert set(C.HELP) == set(C.CATALOG_BY_KEY)
    for p in C.CATALOG:
        what, find, how = C.help_for(p)
        for part, name in ((what, 'what'), (find, 'find'), (how, 'set')):
            assert part and part.strip() and len(part.strip()) > 15, '%s / %s: empty or too short "%s" part' % (p.node, p.name, name)
        assert ('Restart needed' in how) == p.restart and ('Live.' in how) == (not p.restart), '%s / %s: set text disagrees with the restart flag' % p.key


def test_every_geometry_value_has_the_three_help_parts():
    for it in G.ITEMS:
        what, find, how = G.help_for(it)
        assert what.strip() and find.strip() and how.strip(), it.key
        assert 'Editor range' in how and 'robot_geometry.yaml' in how


def test_find_part_never_invents_a_method():
    """A parameter without a documented method says so and gives a keep-the-default rule."""
    for p in C.CATALOG:
        _, find, _ = C.help_for(p)
        if find.startswith(C.NODOC):
            assert 'Keep' in find or 'Leave' in find or 'Turn off' in find, p.key


def test_pose_sensors_use_rep103_words():
    for k in ('lidar_roll', 'lidar_pitch', 'camera_pitch', 'camera_roll', 'imu_pitch'):
        what, find, how = G.help_for(G.ITEMS_BY_KEY[k])
        assert 'REP 103' in find or 'REP 103' in what or 'REP 103' in how, k
    assert 'REP 103' in G.help_for(G.ITEMS_BY_KEY['lidar_x'])[1]


def test_radius_before_track_order_is_stated():
    assert 'BEFORE the track width' in G.help_for(G.ITEMS_BY_KEY['wheel_radius'])[2]
    assert 'AFTER wheel_radius' in G.help_for(G.ITEMS_BY_KEY['track_width'])[2]
    assert 'v^2 / (2 x stopping distance)' in C.help_for(C.CATALOG_BY_KEY[('local_planner_node', 'max_decel')])[1]


def test_generated_doc_is_current():
    path = D.OUT
    assert os.path.exists(path), 'run python3 tools/tuning/gen_tuning_docs.py'
    assert open(path, encoding='utf-8').read() == D.render(), 'docs/bringup/TUNING_PARAMETERS.md is out of date: run tools/tuning/gen_tuning_docs.py'
