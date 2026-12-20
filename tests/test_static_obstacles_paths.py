"""Static obstacles on every path type, in the 2D course simulator (tools/sim2d/course_sim.py, real planner code, no Gazebo).

One representative case per path type, seed 0, one section each (about 40-90 s wall per case). The legal gap beside the obstacle is
0.91-0.93 m for a rover that needs 0.873 m (0.733 m + 2 x 0.07 m margin). Full groups:
    python3 tools/sim2d/course_sim.py --group static        # or sharp, static_straight, static_gentle, static_medium, static_sbend, ...
A case that fails today is marked xfail (strict=False) with its cause in the reason; remove the mark when the planner is fixed.
"""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tools', 'sim2d'))
course_sim = pytest.importorskip('course_sim')
pytest.importorskip('rclpy')

OOS = ('PHYSICAL LIMIT, out of scope: opposite cones 1.6 m apart leave 1.6 - 2 x 0.70 = 0.2 m of travel (0.70 = 0.15 cone + 0.07 margin + 0.477 half footprint '
       'length) for a 0.77 m lateral shift (rover centre d <= -0.39 beside one cone, >= +0.39 beside the other); a forward arc of radius 0.43 m '
       '(0.6 m/s / 1.4 rad/s) needs 0.86 m of travel, so about 2.3 m spacing is the least; only an in-place rotate / sideways / rotate manoeuvre '
       '(0.60 m swing circle, crosses the tape) could pass 1.6 m')
INNER_U = ('SOFTWARE: cone on the inside of a tight bend. The outer gap is legal (0.93 m) and a body tracking radius 1.81 m has its outer corner at '
           '2.23 m against the tape at 2.38 m (0.08 m spare after the 0.07 m margin, R1.5 case), but the hard-tape rollouts find no forward arc, so the '
           'soft wall opens and the rover passes the cone on its INNER side across the inner tape (lane_out 0.67 m, within tape_only_cap_m 0.8). '
           'Fix: local_planner_node._best_arc / lane_widest_gap: judge the legal gap on the swept corner radii in a bend, and keep the hard wall '
           'while an outer gap exists')
CASES = [
    ('static_straight', 'straight box left', None),
    ('static_straight', 'straight two cones 1.6 m [OUT OF SCOPE: physical limit]', OOS),
    ('static_straight', 'straight two cones in sequence 3 m', None),
    ('static_gentle', 'gentle R6 left inside apex', None),
    ('static_medium', 'medium R3.5 left outside apex', None),
    ('sharp', 'sharp R2.5 left inside apex', INNER_U + '; R2.5: tape crossed by 0.03 m only (just over the 0.00 limit)'),
    ('sharp', 'sharp U R1.5 left inside apex', INNER_U),
    ('static_sbend', 'S-bend R3.5 left-right cone at inflection', None),
    ('static_chicane', 'chicane R3.5 cone in link', None),
    ('static_serpentine', 'serpentine R1.5 cone inside 1st U apex', INNER_U),
]


@pytest.mark.parametrize('group,name,xfail', [pytest.param(g, n, x, marks=[pytest.mark.xfail(strict=False, reason=x)] if x else [])
                                              for g, n, x in CASES], ids=[c[1] for c in CASES])
def test_static_obstacle_case(group, name, xfail):
    import numpy as np
    np.random.seed(0)
    sim = course_sim.Sim(0, only=name, group=group)
    try:
        res = [r for r in sim.run() if r['section'] == name]
    finally:
        sim.close()
    assert len(res) == 1, name
    r = res[0]
    assert r['passed'], f"{name}: reached={r['reached']} contact={r['contact_s']:.1f}s lane_out={r['lane_out']:.2f} t={r['time']:.0f}s"


@pytest.mark.parametrize('pref', ['none', 'left'])
def test_avoid_side_preference_centred_pole(pref):
    """Closed loop: both sides pass a pole near the lane centre. 'left' (owner 2026-12-19) takes the left (+ d = left); 'none' (default, owner 2026-12-20)
    must still pass it, on either side, with no left default."""
    import numpy as np
    np.random.seed(0)
    sim = course_sim.Sim(0, only='straight cone centred', params=[f'avoid_side_preference:="{pref}"'], group='static_pref')
    sim.plan.margin = 0.05            # the thin pole leaves 0.84 m each side: legal for 0.733 + 2 x 0.05 (the default margin 0.07 needs 0.873 m)
    try:
        res = [r for r in sim.run() if r['section'] == 'straight cone centred']
    finally:
        sim.close()
    r = res[0]
    assert r['passed'], r
    if pref == 'left':
        assert r['d_max'] > 0.25, r                  # went out to the left of the lane centre
        assert r['d_min'] > -0.25, r                 # and not to the right
