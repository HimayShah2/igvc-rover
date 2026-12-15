"""Single-axis pose fixes (axis_fix.py): zone-edge fix, ramp-foot fix, pitch rise detector, estimator gate. Pure logic, no ROS."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_localization'))
from igvc_localization import axis_fix as af  # noqa: E402

MAP = os.path.join(os.path.dirname(__file__), '..', 'tools', 'real', 'routes', 'competition_2026_map.yaml')


@pytest.fixture(scope='module')
def fm():
    return af.load_fix_map(MAP)


def test_map_frame(fm):
    e = {x['name']: x for x in fm['edges']}
    assert e['start_exit']['axis'] == 'x' and e['start_exit']['pos'] == pytest.approx(1.0)       # drawing 2.5 - 1.5
    assert e['nav_entry']['pos'] == pytest.approx(3.0) and e['park_entry']['pos'] == pytest.approx(7.55)
    assert e['nav_top']['axis'] == 'y' and e['nav_top']['pos'] == pytest.approx(1.0)
    assert (e['start_exit']['lo'], e['start_exit']['hi']) == pytest.approx((-1.0, 1.0))
    assert {r['name']: r['pos'] for r in fm['ramps']}['ramp_foot_east'] == pytest.approx(7.0)


def test_edge_fix_corrects_x_only(fm):
    # true x = 0.0, estimate x = 0.4: the edge (x 1.0) is seen 1.0 m + half tape (far side) ahead
    r = af.edge_fix((0.4, 0.0, 0.0), 1.0 + 0.025, fm['edges'])
    assert r['axis'] == 'x' and r['name'] == 'start_exit'
    assert r['value'] == pytest.approx(0.0, abs=1e-6) and r['delta'] == pytest.approx(-0.4, abs=1e-6)


def test_edge_fix_with_heading(fm):
    yaw = math.radians(8)
    d = (1.0 - 0.0) / math.cos(yaw)                       # true pose x 0 -> edge at distance d along the heading
    r = af.edge_fix((0.3, 0.0, yaw), d + 0.025, fm['edges'])
    assert r['value'] == pytest.approx(0.0, abs=1e-6)


def test_edge_fix_y_edge(fm):
    # leaving NAV STOP heading 57 deg: the north line y = 1.0
    yaw = math.radians(57)
    true = (4.5, 0.2)
    d = (1.0 - true[1]) / math.sin(yaw)
    est = (true[0] + 0.1, true[1] - 0.3)
    r = af.edge_fix((est[0], est[1], yaw), d + 0.025, fm['edges'])
    assert r is not None and r['axis'] == 'y' and r['value'] == pytest.approx(true[1], abs=1e-6)


def test_edge_gate_rejects_far_mismatch(fm):
    # the measurement says the edge is 0.6 m closer than predicted by 1.2 m: outside the 0.8 m gate
    one = [e for e in fm['edges'] if e['name'] == 'start_exit']
    assert af.edge_fix((-0.2, 0.0, 0.0), 1.2 + 0.9, one) is None        # predicted 1.2 m, seen 2.1 m: 0.9 m off, gate 0.8
    assert af.edge_fix((-0.2, 0.0, 0.0), 1.2 + 0.7, one) is not None
    assert af.edge_fix((0.0, 0.0, 0.0), 0.2, one, gate_m=0.5) is None


def test_edge_ignores_oblique_and_off_span(fm):
    assert af.edge_fix((0.0, 0.0, math.radians(50)), 1.5, [e for e in fm['edges'] if e['name'] == 'start_exit']) is None
    assert af.edge_fix((0.0, 3.0, 0.0), 1.0, fm['edges']) is None                    # heading line passes far above the START box


def test_edge_ambiguity_is_refused():
    edges = [dict(name='a', axis='x', pos=1.0, lo=-1, hi=1, max_off_deg=25), dict(name='b', axis='x', pos=1.15, lo=-1, hi=1, max_off_deg=25)]
    assert af.edge_fix((0.0, 0.0, 0.0), 1.1, edges) is None


def test_ramp_fix_east_foot(fm):
    # driving west, true base x = 7.0 + 0.45 at the pitch edge, estimate 0.3 m ahead of the truth
    r = af.ramp_fix((7.15, 2.3, math.pi), fm['ramps'], 0.45)
    assert r['name'] == 'ramp_foot_east' and r['axis'] == 'x'
    assert r['value'] == pytest.approx(7.45) and r['delta'] == pytest.approx(0.3)


def test_ramp_fix_gate_heading_and_span(fm):
    assert af.ramp_fix((6.0, 2.3, math.pi), fm['ramps'], 0.45, gate_m=0.8) is None      # estimate 1.45 m from the foot: outside the gate
    assert af.ramp_fix((7.4, 2.3, 0.0), fm['ramps'], 0.45) is None                      # driving east: wrong direction for the east foot
    assert af.ramp_fix((7.4, 0.0, math.pi), fm['ramps'], 0.45) is None                  # y outside the ramp strip


def test_pitch_rise_needs_flat_then_sustained():
    p = af.PitchRise(on_deg=3.5, off_deg=1.5, flat_s=0.5, hold_s=0.15)
    t, fired = 0.0, []
    for _ in range(100):                                    # 1 s flat
        fired.append(p.update(t, 0.0)); t += 0.01
    for _ in range(30):                                     # 0.3 s at 7 deg
        fired.append(p.update(t, math.radians(7))); t += 0.01
    assert sum(fired) == 1


def test_pitch_rise_ignores_block_bump_and_start_on_slope():
    p = af.PitchRise()
    t = 0.0
    for _ in range(100):
        p.update(t, 0.0); t += 0.01
    fired = [p.update(t + 0.01 * k, math.radians(2.3)) for k in range(30)]      # 30 mm block: 2.3 deg max
    assert not any(fired)
    q = af.PitchRise()
    assert not any(q.update(0.01 * k, math.radians(7)) for k in range(100))      # never flat first: not armed


def test_estimator_gate():
    assert af.apply_axis_fix(0.4, 0.2, 210, 0.0, 99.0) == pytest.approx((0.0, 0.2, -0.4))      # x only, y untouched
    assert af.apply_axis_fix(0.4, 0.2, 211, 99.0, 0.5)[:2] == pytest.approx((0.4, 0.5))        # y only
    assert af.apply_axis_fix(0.4, 0.2, 99, 0.0, 0.0) is None                                    # not an axis fix
    with pytest.raises(ValueError):
        af.apply_axis_fix(0.4, 0.2, 212, 1.5, 0.0, gate_m=0.8)
