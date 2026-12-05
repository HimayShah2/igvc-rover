"""Stuck before a static obstacle: the back-off distance is COMPUTED (smallest straight reverse after which a forward arc past the
obstacle is clear), not a fixed 2.5 s x 0.15 m/s = 0.375 m. User 2026-12-05: 'if we need x to steer around it, back track by x'."""
import math
import os
import sys

import numpy as np
import pytest

pytest.importorskip('rclpy')
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tools', 'sim2d'))
cs = pytest.importorskip('course_sim')

OLD_BACKOFF_M = 2.5 * 0.15


def _box(front_x, y0, y1, depth=0.3):
    """Obstacle points (x, y, r) of a box whose near face is at base_link x = front_x, spanning y0..y1."""
    xs = np.arange(front_x, front_x + depth + 1e-6, 0.05)
    ys = np.arange(y0, y1 + 1e-6, 0.05)
    return np.array([[x, y, 0.05] for x in xs for y in ys])


def _node():
    sim = cs.Sim(0, 'warmup', 0.0, [], False)
    sim.place(0.0)
    sim.plan.get_logger().set_level(40)
    return sim


def _clear_arcs(p, goal_b, obs, off):
    v = float(p.v_samples[3])
    n = 0
    for w in p.w_samples:
        x, y, th = p._rollout(v, float(w))
        if p._backoff_arc_goes_on(x, y, th, goal_b[0] + off, goal_b[1], obs):
            n += 1
    return n


def test_backoff_is_computed_and_frees_a_forward_arc():
    sim = _node()
    p = sim.plan
    obs = _box(p.HALF_L + 0.40, -0.35, 0.65)                 # 0.4 m in front of the nose, a little to the left of the centre line
    goal_b = (4.0, 0.0)
    plan = p._backoff_plan(goal_b, obs, (sim.x, sim.y, 0.0), sim.t)
    assert plan is not None
    dist, side, cut = plan
    assert not cut and dist > OLD_BACKOFF_M + 1e-6 and dist <= 1.5 + 1e-6
    assert _clear_arcs(p, goal_b, obs, 0.0) == 0             # nothing forward is clear now: that is why the rover is stuck
    ob = obs.copy()
    ob[:, 0] += dist
    assert _clear_arcs(p, goal_b, ob, dist) > 0              # one is clear after the computed reverse
    if dist - 0.1 >= 0.2 - 1e-6:                             # and x is the smallest step that works
        ob2 = obs.copy()
        ob2[:, 0] += dist - 0.1
        assert _clear_arcs(p, goal_b, ob2, dist - 0.1) == 0
    sim.close()


def test_start_backoff_commits_to_a_side_and_ends_by_distance():
    sim = _node()
    p = sim.plan
    obs = _box(p.HALF_L + 0.40, -0.35, 0.65)
    p.detour = None
    p.escape_goal = None
    p._start_backoff(sim.t, 2.5, ((4.0, 0.0), obs, (sim.x, sim.y, 0.0)))
    assert p.backout_plan is not None and p.backout_plan['dist'] > OLD_BACKOFF_M
    side, dist = p.backout_plan['side'], p.backout_plan['dist']
    p._backoff_tick(sim.x - dist, sim.y, sim.t + 1.0)        # the distance is driven
    assert p.backout_plan is None and p.backout_until == 0.0
    if side != 0.0:
        assert p.detour is not None and p.detour[0] == side
    sim.close()


def test_three_cycles_per_obstacle_then_the_old_logic():
    sim = _node()
    p = sim.plan
    obs = _box(p.HALF_L + 0.40, -0.35, 0.65)
    pose = (sim.x, sim.y, 0.0)
    for k in range(3):
        p.backout_plan = None
        p._start_backoff(sim.t + k, 2.5, ((4.0, 0.0), obs, pose))
        assert p.backout_plan is not None
    p.backout_plan = None
    p._start_backoff(sim.t + 3, 2.5, ((4.0, 0.0), obs, pose))
    assert p.backout_plan is None and abs(p.backout_until - (sim.t + 3 + 2.5)) < 1e-9
    sim.close()
