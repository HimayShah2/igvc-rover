import math
import numpy as np
from igvc_planning.local_planner_node import points_outside_zones

ZONE = [(13.6, -3.3, 23.8, -1.7)]


def test_empty_zones_keep_everything():
    P = np.array([[1.0, 0.0], [2.0, 0.5]])
    assert points_outside_zones(P, 0.0, 0.0, 0.0, []).shape == (2, 2)


def test_ramp_points_ahead_are_dropped():
    P = np.array([[2.4, 0.0], [0.5, 0.0]])            # rover at (17.2, -2.5) facing +x: the first lies on the ramp (x 19.6), the second too
    assert points_outside_zones(P, 17.2, -2.5, 0.0, ZONE).shape[0] == 0


def test_points_beside_the_zone_are_kept():
    P = np.array([[2.0, 1.2], [2.0, -0.1]])           # y = -1.3 (outside, zone ends at -1.7) and y = -2.6 (inside)
    out = points_outside_zones(P, 17.2, -2.5, 0.0, ZONE)
    assert out.shape[0] == 1 and abs(out[0, 1] - 1.2) < 1e-9


def test_yaw_is_applied():
    P = np.array([[2.0, 0.0]])                        # facing +y from (20, -2.5): the point is at (20, -0.5), outside the zone
    out = points_outside_zones(P, 20.0, -2.5, math.pi / 2, ZONE)
    assert out.shape[0] == 1


def test_pitch_range_gate():
    import math
    from igvc_planning.local_planner_node import pitch_range_gate
    assert pitch_range_gate(0.0, 0.15, 4.0) == math.inf
    assert pitch_range_gate(math.radians(3.9), 0.15, 4.0) == math.inf
    assert pitch_range_gate(-0.2, 0.15, 4.0) == math.inf                  # nose up: no floor hits
    assert pitch_range_gate(0.2, 0.15, 0.0) == math.inf                   # gate off
    assert abs(pitch_range_gate(math.radians(5.0), 0.15, 4.0) - 0.9 * 0.15 / math.tan(math.radians(5.0))) < 1e-9
    assert pitch_range_gate(math.radians(12.0), 0.15, 4.0) == 0.8         # floor at the minimum range
    assert pitch_range_gate(math.radians(1.2), 0.15, 1.0) == math.inf        # floor hit 6.4 m ahead: beyond the 5 m used range
    assert pitch_range_gate(math.radians(3.9), 0.15, 1.0) < 2.0             # S1 ramp exit: floor 2.2 m ahead must be gated
