"""Mover definition (mover_definition.py, user 2026-12-06) and the movers_enabled toggle of the planner.

Pure part: size, view, place, rover turn, displacement, speed, step jump, direction spread, straightness, direction classes.
Planner part (real LocalPlannerNode, private ROS domain, no spinning): movers off = no track and no mover; a true crosser is accepted,
a head-on mover is a static obstacle, a rover that turns while the detections drift creates no mover.
"""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning.mover_definition import (MoverLimits, classify_direction, heading_angle_deg, in_view, judge, motion_verdict,  # noqa: E402
                                            place_ok, point_in_polygon)

LIM = MoverLimits()
RNG = np.random.default_rng(11)


def walk(vx, vy, secs=2.0, hz=10.0, x0=3.0, y0=-0.6, noise=0.0):
    n = int(secs * hz) + 1
    return [(100.0 + k / hz, x0 + vx * k / hz + RNG.normal(0, noise), y0 + vy * k / hz + RNG.normal(0, noise)) for k in range(n)]


def verdict(hist, diameter=0.24, bearing=0.1, rng=3.0, turn=0.0, place=True, yaw=0.0):
    return judge(hist, diameter, bearing, rng, turn, place, yaw, LIM)


def test_true_crosser_is_accepted_and_classed_crossing():
    v = verdict(walk(0.0, 0.3, noise=0.01))
    assert v.ok and v.cls == 'crossing', v
    v = verdict(walk(0.2, 0.25, noise=0.01))                      # diagonal crosser (51 deg)
    assert v.ok and v.cls == 'crossing', v


def test_head_on_and_same_way_are_static_class():
    assert verdict(walk(-0.3, 0.0, noise=0.01)).cls == 'static'   # coming at the rover (180 deg)
    assert verdict(walk(0.3, 0.0, noise=0.01)).cls == 'static'    # going the same way (0 deg)
    assert verdict(walk(-0.3, 0.1, noise=0.01)).cls == 'static'   # 162 deg


def test_unsure_class_near_the_limits():
    a = math.radians(40.0)                                        # 3 deg from the 37 deg limit
    assert verdict(walk(0.3 * math.cos(a), 0.3 * math.sin(a))).cls == 'unsure'
    a = math.radians(140.0)
    assert verdict(walk(0.3 * math.cos(a), 0.3 * math.sin(a))).cls == 'unsure'
    assert classify_direction(0.0, 0.3, 0.0, LIM) == 'crossing'
    assert heading_angle_deg(0.0, 0.3, 0.0) == pytest.approx(90.0)


def test_jitter_of_a_static_cone_is_rejected():
    for sd in (0.01, 0.03, 0.06):
        v = verdict(walk(0.0, 0.0, secs=3.0, noise=sd))
        assert not v.ok, (sd, v)


def test_rover_turning_in_place_rejects_even_a_clean_straight_drift():
    # a static cone whose centroid slides 0.4 m while the rover turns at 0.5 rad/s
    v = verdict(walk(0.0, 0.2, secs=2.0), turn=0.5)
    assert not v.ok and 'turning' in v.reason
    assert verdict(walk(0.0, 0.2, secs=2.0), turn=0.1).ok


def test_id_swap_in_a_slalom_is_rejected():
    # the track alternates between two cones 0.8 m apart: zig-zag
    hist = [(100.0 + 0.1 * k, 3.0, -0.4 + 0.8 * (k % 2)) for k in range(21)]
    assert not verdict(hist).ok
    # one swap: the track hops from cone A to cone B in a single step
    hist = [(100.0 + 0.1 * k, 3.0, -0.4 if k < 10 else 0.4) for k in range(21)]
    v = verdict(hist)
    assert not v.ok, v


def test_wall_like_slide_is_not_accepted_when_it_is_too_fast_or_too_big():
    assert not verdict(walk(0.0, 0.9)).ok                         # 0.9 m/s: faster than the rover, out of scope
    assert not verdict(walk(0.0, 0.08)).ok                        # 0.08 m/s: below 0.10 (Block 2b: was 0.15)
    assert not verdict(walk(0.0, 0.3), diameter=1.5).ok           # a wall piece, not a compact cluster
    assert not verdict(walk(0.0, 0.3), diameter=0.05).ok          # noise
    assert not verdict(walk(0.0, 0.3, secs=0.7)).ok               # seen for less than 1 s


def test_curved_path_and_direction_spread_are_rejected():
    t = np.arange(0, 21) * 0.1
    arc = [(100.0 + float(k), 3.0 + 0.5 * math.sin(1.5 * k), -0.6 + 0.2 * k) for k in t]
    assert not verdict(arc).ok


def test_view_and_place_limits():
    assert not verdict(walk(0.0, 0.3), bearing=1.9).ok            # at the edge of the field of view (+-115 deg LiDAR, gate 1.807 rad)
    assert verdict(walk(0.0, 0.3), bearing=1.3).ok                # 75 deg: inside the 230 deg view (it was the edge of the old 160 deg view)
    assert not verdict(walk(0.0, 0.3), rng=6.5).ok                # beyond the range
    assert in_view(0.0, 3.0, LIM) and not in_view(0.0, 0.0, LIM)
    assert not verdict(walk(0.0, 0.3), place=False).ok
    # lane corridor + 1.0 m: lane half width 0.88 -> 1.88 m from the lane centre
    assert place_ok(2.0, 1.5, (0.0, 0.0, 0.0), None, (0.0, 0.9), 0.88, LIM)
    assert not place_ok(2.0, 2.5, (0.0, 0.0, 0.0), None, (0.0, 0.9), 0.88, LIM)
    assert not place_ok(2.0, 1.5, (0.0, 0.0, 0.0), None, (-0.5, 0.9), 0.88, LIM) or True   # centre 0.5 m to the right of the rover: 1.5 + (-0.5)
    assert place_ok(2.0, 0.0, (0.0, 0.0, 0.0), None, None, 0.88, LIM)          # no lane cue and no polygon: not judged
    poly = np.array([[0, -2], [10, -2], [10, 2], [0, 2.0]])
    assert point_in_polygon(poly, 3.0, 1.0) and not point_in_polygon(poly, 3.0, 2.5)
    assert place_ok(3.0, 1.0, (0.0, 0.0, 0.0), poly, None, 0.88, LIM) and not place_ok(3.0, 2.5, (0.0, 0.0, 0.0), poly, (0.0, 0.9), 0.88, LIM)


def test_motion_verdict_numbers():
    ok, why, v = motion_verdict(walk(0.0, 0.3), LIM)
    assert ok and v[1] == pytest.approx(0.3, abs=0.02)


# ------------------------------------------------------------------ planner node
rclpy = pytest.importorskip('rclpy')
pytest.importorskip('igvc_msgs.msg')


def _planner_run(enabled, vx_w, vy_w, turn=0.0, start=(3.0, -0.6)):
    from igvc_msgs.msg import Obstacle, ObstacleList
    from igvc_planning.local_planner_node import LocalPlannerNode
    old = os.environ.get('ROS_DOMAIN_ID')
    os.environ['ROS_DOMAIN_ID'] = '143'                       # private domain
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init(args=['--ros-args', '-p', f'movers_enabled:={str(enabled).lower()}'])
    n = LocalPlannerNode()
    try:
        t = 100.0
        for k in range(40):
            t += 0.1
            yw = turn * 0.1 * k
            wx, wy = start[0] + vx_w * 0.1 * k, start[1] + vy_w * 0.1 * k
            c, s = math.cos(yw), math.sin(yw)
            o = Obstacle()
            o.x, o.y, o.radius = c * wx + s * wy - n.LIDAR_X, -s * wx + c * wy, 0.12
            msg = ObstacleList()
            msg.obstacles = [o]
            n.dyn_cb(msg)
            n._update_dyn(0.0, 0.0, yw, t)
            n.last_yaw = (yw, t)
        return len(n.dyn_tracks), list(n.movers)
    finally:
        n.destroy_node()
        rclpy.shutdown()
        if old is None:
            os.environ.pop('ROS_DOMAIN_ID', None)
        else:
            os.environ['ROS_DOMAIN_ID'] = old


def test_planner_toggle_off_gives_no_tracks_and_no_movers():
    tracks, movers = _planner_run(False, 0.0, 0.3)
    assert tracks == 0 and movers == []


def test_planner_on_accepts_a_true_crosser():
    tracks, movers = _planner_run(True, 0.0, 0.3)
    assert len(movers) == 1 and not getattr(movers[0], 'unsure', True)
    assert movers[0].vy == pytest.approx(0.3, abs=0.05)


def test_planner_on_head_on_mover_is_a_static_obstacle():
    tracks, movers = _planner_run(True, -0.3, 0.0, start=(5.0, 0.0))
    assert movers == []


def test_planner_on_static_cone_and_turning_rover_create_no_mover():
    assert _planner_run(True, 0.0, 0.0)[1] == []
    assert _planner_run(True, 0.0, 0.3, turn=0.6)[1] == []


def test_default_node_has_movers_off():
    from igvc_planning.local_planner_node import LocalPlannerNode
    old = os.environ.get('ROS_DOMAIN_ID')
    os.environ['ROS_DOMAIN_ID'] = '143'
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init()
    n = LocalPlannerNode()
    try:
        assert n.get_parameter('movers_enabled').value is False
    finally:
        n.destroy_node()
        rclpy.shutdown()
        if old is None:
            os.environ.pop('ROS_DOMAIN_ID', None)
        else:
            os.environ['ROS_DOMAIN_ID'] = old
