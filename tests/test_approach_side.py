"""Approach side for the next object of a pick-all run: the empty pedestal of an object already picked must stay clear of the rover footprint.

S4b 2026-12-02 (Gazebo truth): 2 objects from the west, pick 2 stopped at rover (34.436, 0.113, yaw 0.26) with the empty pedestal of object 1 at
(35.0, 0.0) against the front-right wheel; the wheel odometry kept counting, /pose ran 0.07 m ahead and the arm closed on air."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning import grasp_plan as gp

STANDOFF = 0.235 + gp.ARM_BASE_X          # grasp_arm_x_m + arm base: object centre ahead of base_link


def test_footprint_hits_rectangle():
    r = (0.0, 0.0, 0.0)
    assert gp.footprint_hits(r, (0.3, 0.0, 0.05))                  # inside the body
    assert gp.footprint_hits(r, (0.50, 0.0, 0.05))                 # touches the front (0.477 + radius)
    assert not gp.footprint_hits(r, (0.56, 0.0, 0.05))
    assert gp.footprint_hits(r, (0.0, 0.40, 0.05))                 # beside the wheels (0.3665)
    assert not gp.footprint_hits(r, (0.0, 0.43, 0.05))
    assert gp.footprint_hits((1.0, 1.0, math.pi / 2), (1.0, 1.5, 0.05))   # rotated rover: the front points +y


def test_measured_stop_touches_the_pedestal():
    # the rover pose of the blocked stop (truth) against object 1's empty pedestal
    assert gp.footprint_hits((34.436, 0.113, 0.261), (35.0, 0.0, gp.PEDESTAL_R), margin=0.02)


def test_single_object_is_unchanged():
    # nothing known beside the target: the direct bearing, no staging, whatever the start
    for start in [(32.5, 0.0), (37.5, 0.0), (33.8, -0.45)]:
        th, st = gp.choose_approach(start, (35.0, 0.0), [], STANDOFF)
        assert st is None
        assert abs(th - math.atan2(0.0 - start[1], 35.0 - start[0])) < 1e-9


def test_own_pedestal_is_ignored():
    # the pedestal under the target itself (the payload sits on it) is never a keep-out
    th, st = gp.choose_approach((33.9, 0.0), (35.0, 0.0), [(35.0, 0.0, gp.PEDESTAL_R)], STANDOFF)
    assert st is None


def test_far_pedestal_is_ignored():
    th, st = gp.choose_approach((33.9, 0.0), (35.0, 0.3), [(35.0, -1.0, gp.PEDESTAL_R)], STANDOFF)
    assert st is None


def test_two_objects_from_the_west_picks_another_side():
    ped1 = [(35.0, 0.0, gp.PEDESTAL_R)]
    target, start = (35.0, 0.30), (33.9, 0.0)
    th0 = math.atan2(target[1] - start[1], target[0] - start[0])
    assert not gp.approach_clear(target, th0, ped1, STANDOFF, margin=0.03)           # the straight line is the measured blocked one
    th, st = gp.choose_approach(start, target, ped1, STANDOFF)
    assert st is not None
    assert gp.approach_clear(target, th, ped1, STANDOFF)
    # the staging point lies on the clear line, stage_m behind the standoff pose, and is itself clear of the pedestal
    sx, sy, _ = gp.approach_pose(target, th, STANDOFF, extra=0.55)
    assert abs(st[0] - sx) < 1e-9 and abs(st[1] - sy) < 1e-9
    assert not gp.footprint_hits((sx, sy, th), ped1[0], 0.03)
    # the final pose keeps the footprint off the pedestal by more than the margin
    fx, fy, fth = gp.approach_pose(target, th, STANDOFF)
    assert not gp.footprint_hits((fx, fy, fth), ped1[0], 0.03)


def test_three_objects_cylinder_behind_two_pedestals_from_the_east():
    known = [(35.0, 0.0, gp.PEDESTAL_R), (35.0, 0.32, gp.PEDESTAL_R)]
    th, st = gp.choose_approach((36.0, 0.0), (34.72, 0.16), known, STANDOFF)
    assert st is not None and gp.approach_clear((34.72, 0.16), th, known, STANDOFF)


def test_nothing_clear_keeps_the_direct_bearing():
    ring = [(35.0 + 0.5 * math.cos(a), 0.0 + 0.5 * math.sin(a), 0.3) for a in [i * math.pi / 8 for i in range(16)]]
    th, st = gp.choose_approach((33.0, 0.0), (35.0, 0.0), ring + [(35.0, 0.0, 0.05)], STANDOFF)
    assert st is None and abs(th) < 1e-9


def test_lidar_to_world_and_memory():
    rover = (35.5, 0.0, math.pi)                       # facing west
    # a cluster 0.4 m ahead of the lidar (lidar_x 0.425 ahead of base_link): odom x = 35.5 - 0.825
    out = gp.lidar_to_world(rover, [(0.4, 0.0, 0.10), (0.4, 0.3, 0.12), (-0.3, 0.0, 0.1)], 0.425)
    assert len(out) == 2                              # the cluster at x' 0.125 is the rover's own body
    assert abs(out[0][0] - 34.675) < 1e-6 and abs(out[0][1]) < 1e-6 and abs(out[0][2] - gp.PEDESTAL_R) < 1e-9
    assert abs(out[1][1] + 0.3) < 1e-6 and abs(out[1][2] - 0.07) < 1e-9     # left of the rover = -y when facing west; radius 0.12 - 0.05 pad
    assert gp.lidar_to_world(rover, [(0.4, 0.15, 0.27)], 0.425) == []        # two pedestals merged into one blob (radius 0.22): dropped
    mem = gp.ObstacleMemory(hold_s=8.0, merge_m=0.1)
    mem.add(0.0, [(1.0, 1.0, 0.05)])
    mem.add(1.0, [(1.04, 1.0, 0.05), (2.0, 2.0, 0.05)])   # the same cluster seen again: merged
    assert len(mem.circles(1.0)) == 2
    mem.add(5.0, [(3.0, 3.0, 0.05)])
    assert len(mem.circles(8.5)) == 3 and len(mem.circles(9.5)) == 1     # the two seen at t=1 expire after 8 s, the one seen at t=5 stays


def test_chosen_side_survives_the_arrival_error_at_the_staging_point():
    # the rover reaches the staging point about 0.1 m / 0.15 rad off: with the node's margin (0.06) the line stays clear for +-0.15 rad
    cases = [((33.9, 0.0), (35.0, 0.30), [(35.0, 0.0, gp.PEDESTAL_R)]),
             ((36.0, 0.0), (34.72, 0.16), [(35.0, 0.0, gp.PEDESTAL_R), (35.0, 0.32, gp.PEDESTAL_R)]),
             ((36.0, 0.0), (35.0, 0.32), [(35.0, 0.0, gp.PEDESTAL_R), (34.72, 0.16, gp.PEDESTAL_R)])]
    for start, target, known in cases:
        th, st = gp.choose_approach(start, target, known, STANDOFF, margin=0.06)
        assert st is not None
        for d in (-0.15, 0.0, 0.15):
            assert gp.approach_clear(target, th + d, known, STANDOFF, margin=0.0)
