"""grid_path: A* over the LiDAR obstacle memory finds the open side (L course 2026-12-18: wall on the left, box ahead, wide gap right)."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning import grid_path  # noqa: E402

HW, M = 0.355, 0.07


def _line(x0, y0, x1, y1, step=0.05):
    n = max(2, int(np.hypot(x1 - x0, y1 - y0) / step))
    return np.stack([np.linspace(x0, x1, n), np.linspace(y0, y1, n)], axis=1)


def test_clear_way_goes_straight():
    wp, _, _ = grid_path.plan(np.zeros((0, 2)), (3.0, 0.0), HW, M)
    assert wp[0] > 1.0 and abs(wp[1]) < 0.15


def test_wall_left_box_ahead_goes_right():
    wall = _line(-1.0, 0.45, 4.0, 0.45)                  # wall 7 cm beside the left body side
    box = _line(0.6, -0.2, 0.6, 0.45)                    # box ahead, touching the wall
    wp, _, _ = grid_path.plan(np.vstack([wall, box]), (3.0, 0.0), HW, M)
    assert wp[1] < -0.3                                  # the open side is right


def test_gap_too_narrow_on_both_sides_returns_none():
    wall_l = _line(-1.0, 0.6, 4.0, 0.6)
    wall_r = _line(-1.0, -0.6, 4.0, -0.6)
    box = _line(1.0, -0.6, 1.0, 0.6)
    assert grid_path.plan(np.vstack([wall_l, wall_r, box]), (3.0, 0.0), HW, M) is None


def test_far_goal_is_clipped_to_the_grid():
    wp, _, _ = grid_path.plan(np.zeros((0, 2)), (20.0, 0.0), HW, M)
    assert wp[0] > 1.0


def test_corridor_of_the_l_route():
    from igvc_planning.soft_map import corridor_segments
    s = corridor_segments([(7.0, 0.0), (7.0, -2.5)], 1.0)
    assert s.shape == (4, 4)
    left, right = s[:2], s[2:]
    assert abs(left[0][1] - 0.5) < 1e-9 and abs(right[0][1] + 0.5) < 1e-9          # leg 1 walls at y = +-0.5
    assert abs(left[0][2] - 7.5) < 1e-9 and abs(left[0][3] - 0.5) < 1e-9            # outer corner at (7.5, 0.5)
    assert abs(right[0][2] - 6.5) < 1e-9 and abs(right[0][3] + 0.5) < 1e-9          # inner corner at (6.5, -0.5)
    assert abs(left[1][2] - 7.5) < 1e-9 and abs(left[1][3] + 2.5) < 1e-9            # leg 2 outer wall at x = 7.5


# ---- avoid_side_preference (owner 2026-12-19: try the left side first) ----------------------------------------------------------
@pytest.mark.parametrize('pref', ['none', 'left'])
def test_off_centre_box_none_takes_the_shorter_side_left_takes_left(pref):
    box = _line(1.2, 0.0, 1.2, 0.6)                        # box mostly LEFT of the line: the right route is shorter, the left is still open
    wp, L, side = grid_path.plan(box, (3.0, 0.0), HW, M, prefer=pref)
    if pref == 'none':
        assert side == 'none' and wp[1] < 0.0              # no preference: the shortest route, no left default
        assert grid_path.route_side((3.0, 0.0), wp) == 'right'
    else:
        assert side == 'left' and wp[1] > 0.0              # left-heavy: the left wins while it is less than prefer_bias_m longer


def test_none_mirrored_box_takes_the_mirrored_side():
    a = grid_path.plan(_line(1.2, 0.0, 1.2, 0.6), (3.0, 0.0), HW, M, prefer='none')
    b = grid_path.plan(_line(1.2, -0.6, 1.2, 0.0), (3.0, 0.0), HW, M, prefer='none')
    assert a[0][1] < 0.0 < b[0][1] and abs(a[1] - b[1]) < 0.3


def test_route_side_relative_to_the_goal_line():
    assert grid_path.route_side((3.0, 0.0), (1.0, 0.5)) == 'left'
    assert grid_path.route_side((3.0, 0.0), (1.0, -0.5)) == 'right'
    assert grid_path.route_side((3.0, 0.0), (1.0, 0.05)) is None
    assert grid_path.route_side((2.0, -2.0), (1.0, -0.5)) == 'left'      # goal front-right: left of the rover->goal line, although the point is right of the heading
    assert grid_path.route_side((2.0, -2.0), (1.0, -1.5)) == 'right'


def test_centred_obstacle_prefers_left():
    box = _line(1.2, -0.3, 1.2, 0.3)                       # centred: both sides are open
    wp, _, side = grid_path.plan(box, (3.0, 0.0), HW, M, prefer='left')
    assert side == 'left' and wp[1] > 0.0
    wp, _, side = grid_path.plan(box, (3.0, 0.0), HW, M, prefer='right')
    assert side == 'right' and wp[1] < 0.0
    assert grid_path.plan(box, (3.0, 0.0), HW, M)[2] == 'none'


def test_left_blocked_by_a_wall_goes_right():
    wall = _line(-1.0, 0.45, 4.0, 0.45)                    # wall beside the left body side
    box = _line(0.6, -0.2, 0.6, 0.45)
    wp, _, side = grid_path.plan(np.vstack([wall, box]), (3.0, 0.0), HW, M, prefer='left')
    assert side == 'right (left blocked)' and wp[1] < -0.3


def test_preference_does_not_hide_a_goal_on_the_other_side():
    wp, _, side = grid_path.plan(np.zeros((0, 2)), (2.0, -2.0), HW, M, prefer='left')     # goal to the right: sides are relative to the goal line
    assert side == 'left' and wp[1] < 0.0                                                   # nothing blocks: straight at the goal


def test_side_is_relative_to_the_goal_line_not_the_heading():
    # rover already turned 45 deg left around a box: goal now front-right, box between. Left (of the goal line) is still open.
    box = _line(1.0, -0.9, 1.4, -0.5)                      # box on the rover->goal line (goal at (2.5,-2.5))
    wp, _, side = grid_path.plan(box, (2.5, -2.5), HW, M, prefer='left')
    assert side == 'left'


def test_box_on_the_preferred_side_takes_the_open_side():
    box = _line(1.2, 0.1, 1.2, 0.7)                        # box mostly LEFT of the line (field: box at y +0.42)
    wall = _line(-1.0, 0.95, 4.0, 0.95)                    # wall leaves only a squeeze on the left
    wp, _, side = grid_path.plan(np.vstack([box, wall]), (3.0, 0.0), HW, M, prefer='left')
    assert side.startswith('right') and wp[1] < 0.0
