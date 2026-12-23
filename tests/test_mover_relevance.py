"""mover_relevance: a mover matters by geometry against the PLANNED path (arc on a curve), not by zone."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning.mover_relevance import planned_path, relevance, on_map_wall  # noqa: E402

from igvc_description.geometry import geo
HW, R = geo('footprint_width', 0.71) / 2.0, 0.25     # robot_geometry.yaml (Block 2b)


def test_straight_crossing_is_crossing():
    p = planned_path(0, 0, 0, 0.4, 0.0, goal=(10, 0))
    cls, yaw = relevance(3.0, 1.8, 0.0, -0.4, p, HW, R)
    assert cls == 'crossing' and abs(yaw) < 1e-6


def test_moving_away_is_ignored():
    p = planned_path(0, 0, 0, 0.4, 0.0, goal=(10, 0))
    assert relevance(3.0, 1.5, 0.0, 0.4, p, HW, R)[0] == 'ignore'


def test_parallel_outside_the_corridor_is_ignored():
    p = planned_path(0, 0, 0, 0.4, 0.0, goal=(10, 0))
    assert relevance(4.0, 1.6, -0.3, 0.0, p, HW, R)[0] == 'ignore'


def test_head_on_in_the_corridor_is_along():
    p = planned_path(0, 0, 0, 0.4, 0.0, goal=(10, 0))
    assert relevance(4.0, 0.2, -0.3, 0.0, p, HW, R)[0] == 'along'


def test_curve_uses_the_arc_not_the_heading():
    """Rover on a left curve (R 2 m): a mover crossing the bend ahead-left is relevant although it never meets the straight heading line;
    a mover beside the straight line on the right (outside the bend) is not."""
    p = planned_path(0, 0, 0, 0.4, 0.2)        # radius 2 m, centre (0, 2)
    cls, yaw = relevance(2.0 + 1.0, 2.0, -0.35, 0.0, p, HW, R, horizon_s=6.0)   # moving -x through (2, 2) = on the arc, path yaw there ~90 deg
    assert cls == 'crossing' and abs(yaw - math.pi / 2) < 0.4
    assert relevance(2.5, -1.2, 0.3, 0.0, p, HW, R, horizon_s=6.0)[0] == 'ignore'


def test_stopped_rover_looks_towards_the_goal():
    p = planned_path(0, 0, 0, 0.0, 0.0, goal=(0, 10))
    assert relevance(1.5, 2.0, -0.4, 0.0, p, HW, R)[0] == 'crossing'


def test_map_wall_veto():
    segs = [(0.0, 1.0, 10.0, 1.0)]
    assert on_map_wall(5.0, 1.1, 0.2, segs)
    assert not on_map_wall(5.0, 0.0, 0.2, segs)
    assert not on_map_wall(5.0, 1.1, 0.2, None)
