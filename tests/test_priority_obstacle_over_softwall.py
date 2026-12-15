"""Owner priority rule: real obstacle avoidance (LiDAR / ultrasonics, hard veto) first, then the boundary hard cut, then the soft walls as guidance only.

* The only clear arc crosses a soft wall: the planner takes it (even with an absurd soft weight).
* The soft cost is a score subtraction on arcs that already passed the vetoes (cut / stop-distance), it is bounded by soft_map_w and it can
  never exceed the clearance term it competes with.
"""
import math
import os
import sys

import numpy as np
import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'igvc_planning'))

WALL_YAML = 'origin: [0.0, 0.0]\nsegments:\n  - [0.0, -0.25, 3.0, -0.25]\n'      # a soft wall across the right-hand escape: y = -0.25, x 0 .. 3 (every right arc crosses it)


def make_node(tmp_path, soft_w, with_map=True):
    import rclpy
    if rclpy.ok():
        rclpy.shutdown()
    p = tmp_path / 'wall.yaml'
    p.write_text(WALL_YAML)
    args = ['--ros-args', '-p', f'soft_map_w:={soft_w}', '-p', 'lane_enabled:=false', '-p', 'tape_map_enabled:=false']
    if with_map:
        args += ['-p', f'soft_map_file:={p}']
    rclpy.init(args=args)
    from igvc_planning.local_planner_node import LocalPlannerNode
    return LocalPlannerNode()


# LiDAR obstacle circles (x, y, r) in base_link: a row across the straight and left arcs at x = 1.0, y 0.3 .. 1.6, y -0.15 .. 1.6. Free: the right side only.
OBS = np.array([[1.0, y, 0.08] for y in np.arange(0.3, 1.65, 0.1)], dtype=float)
GOAL_B = (3.0, 0.0)          # straight ahead, behind the row


@pytest.mark.parametrize('soft_w', [0.25, 0.5])      # the real weight and twice it
def test_only_clear_arc_crosses_the_soft_wall_and_is_taken(tmp_path, soft_w):
    n = make_node(tmp_path, soft_w)
    try:
        v, w, found = n._best_arc(GOAL_B, OBS.copy(), 0.0, pose=(0.0, 0.0, 0.0), now=1.0)
        assert found and v > 0.0, 'a clear arc exists (to the right): the planner must drive it'
        assert w < -0.1, 'the clear arc is to the right, across the soft wall y = -0.25'
    finally:
        n.destroy_node()


def test_same_choice_without_the_soft_map(tmp_path):
    n = make_node(tmp_path, 0.25, with_map=False)
    try:
        v, w, found = n._best_arc(GOAL_B, OBS.copy(), 0.0, pose=(0.0, 0.0, 0.0), now=1.0)
        assert found and v > 0.0 and w < -0.1
    finally:
        n.destroy_node()


def test_soft_cost_is_bounded_below_the_clearance_term(tmp_path):
    n = make_node(tmp_path, 0.25)
    try:
        # score = ... + 0.7 * min(clr, 0.8) / 0.8 + far_clear_w * far_clr ... - soft_w * penalty(0..1)
        near_term_max = 0.7
        assert n.soft_w * 1.0 < 0.8, 'and below the 0.8 truncated-arc penalty (an arc cut short by an obstacle is never preferred for its soft score)'
        assert n.soft_w * 1.0 < near_term_max, 'the largest possible soft cost must stay below the largest near-clearance term'
        # an arc 0.36 m closer to an obstacle loses as much near-clearance score (0.7 * 0.36 / 0.8) as the whole soft wall can cost: the soft wall may
        # break ties between SAFE arcs but not choose an arc that the clearance vetoes (that arc is gone before scoring)
        assert 0.7 * (0.8 - 0.07) / 0.8 > n.soft_w
    finally:
        n.destroy_node()


def test_soft_term_is_after_the_vetoes_in_the_source():
    src = open(os.path.join(ROOT, 'src', 'igvc_planning', 'igvc_planning', 'local_planner_node.py')).read()
    i_veto = src.index('cannot stop in time')
    i_soft = src.index('score -= self.soft_w * soft_map_penalty')
    i_clear = src.index('score = (1.6 * progress')
    assert i_veto < i_clear < i_soft, 'vetoes (cut / stop distance) first, then the clearance score, then the soft cost'
