"""lane_end_cost: pure lane-keeping cost of a rollout end pose (local_planner_node)."""
import math
from igvc_planning.local_planner_node import lane_end_cost


def test_on_centre_straight_is_free():
    assert lane_end_cost(0.0, 0.0, 1.5, 0.0, 0.0) == (0.0, 0.0)


def test_offset_left_straight_costs_offset():
    c, h = lane_end_cost(0.4, 0.0, 1.5, 0.0, 0.0)
    assert abs(c - 0.5) < 1e-9 and h == 0.0


def test_arc_back_to_centre_is_cheaper():
    # rover 0.6 m left of the lane, pointing along it; an arc ending 0.4 m to the right (ye = -0.4) halves the offset
    straight, _ = lane_end_cost(0.6, 0.0, 1.5, 0.0, 0.0)
    back, _ = lane_end_cost(0.6, 0.0, 1.4, -0.4, -0.3)
    assert back < straight


def test_heading_uses_lane_frame_and_caps():
    c, h = lane_end_cost(0.0, 0.3, 0.0, 0.0, -0.3)      # rover 0.3 left of lane direction, arc turns it back: aligned
    assert h < 1e-9 and c == 0.0
    assert lane_end_cost(5.0, 0.0, 0.0, 0.0, 0.0)[0] == 1.0
    assert abs(lane_end_cost(0.0, math.pi, 0.0, 0.0, 0.0)[1] - 1.0) < 1e-9
