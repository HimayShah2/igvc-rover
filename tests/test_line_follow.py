"""Line following between two waypoints (owner 2026-12-19): pure function + closed loop through the real planner."""
import math
import os
import sys

import pytest

from igvc_planning.line_follow import line_pursuit_point


def test_on_the_line():
    px, py, e, s, leg = line_pursuit_point(0, 0, 10, 0, 3, 0, 1.0)
    assert (px, py) == pytest.approx((4.0, 0.0)) and e == pytest.approx(0.0) and s == pytest.approx(3.0) and leg == pytest.approx(10.0)


def test_left_of_the_line_is_positive_and_the_point_stays_on_the_line():
    px, py, e, s, _ = line_pursuit_point(0, 0, 10, 0, 3, 0.3, 1.0)
    assert e == pytest.approx(0.3) and (px, py) == pytest.approx((4.0, 0.0)) and s == pytest.approx(3.0)


def test_right_of_the_line_is_negative():
    _, _, e, _, _ = line_pursuit_point(0, 0, 10, 0, 3, -0.4, 1.0)
    assert e == pytest.approx(-0.4)


def test_sign_follows_the_leg_direction():
    # leg pointing along +y: left of the line is -x
    _, _, e, _, _ = line_pursuit_point(0, 0, 0, 10, -0.2, 5, 1.0)
    assert e == pytest.approx(0.2)


def test_within_lookahead_of_b_the_point_is_b():
    px, py, _, _, _ = line_pursuit_point(0, 0, 10, 0, 9.5, 0.2, 1.0)
    assert (px, py) == (10, 0)
    px, py, _, _, _ = line_pursuit_point(0, 0, 10, 0, 11.0, 0.0, 1.0)      # past B
    assert (px, py) == (10, 0)


def test_behind_a_the_point_is_not_before_a():
    px, py, _, s, _ = line_pursuit_point(0, 0, 10, 0, -2.0, 0.5, 1.0)
    assert s == pytest.approx(-2.0) and (px, py) == pytest.approx((0.0, 0.0))


def test_zero_length_leg():
    px, py, e, s, leg = line_pursuit_point(2, 3, 2, 3, 0, 0, 1.0)
    assert (px, py, e, s, leg) == (2, 3, 0.0, 0.0, 0.0)


def test_diagonal_leg():
    px, py, e, s, leg = line_pursuit_point(0, 0, 6, 8, 3, 4, 2.0)
    assert leg == pytest.approx(10.0) and e == pytest.approx(0.0) and s == pytest.approx(5.0)
    assert (px, py) == pytest.approx((4.2, 5.6))


# ---- closed loop through the real planner (kinematic rover, IMU yaw = true yaw, no obstacles)
pytest.importorskip('rclpy')
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tools', 'sim2d'))
cs = pytest.importorskip('course_sim')


def _drive(enabled, y0=0.3, yaw0_deg=6.0, dist=6.0, v_cap=0.4):
    """Leg (0,0)->(15,0); the rover starts left of the line pointing further left. Returns {x: cross-track e} sampled each 0.5 m."""
    import random
    import numpy as np
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import Imu
    random.seed(1)
    np.random.seed(0)
    sim = cs.Sim(0, 'warmup', 0.0, [f'line_follow_enabled:={"true" if enabled else "false"}', f'max_v:={v_cap}'], False)
    sim.static = []
    sim.place(0.0)
    sim.x, sim.y, sim.h = 0.0, y0, math.radians(yaw0_deg)
    sim.ex, sim.ey = sim.x, sim.y
    imu = Imu(); imu.orientation.w = 1.0
    first = True
    track, step = {}, 0
    while sim.t < 40 and sim.x < dist:
        if step % 5 == 0:
            pm = sim._pose_msg(); sim.plan.pose_cb(pm); sim.plan.imu_cb(imu)
            sm = sim._scan([]); sim.lidar.scan_callback(sm); sim.plan.scan_cb(sm)
            if first:
                for gx in (0.0, 15.0):                     # previous waypoint (0,0) reached, then the current one (15,0)
                    wp = PoseStamped(); wp.header.frame_id = 'odom'; wp.pose.position.x = gx
                    sim.plan.wp_cb(wp)
                first = False
            sim.plan.plan_step()
        tv, tw = sim.cmd
        sim.v += max(-cs.ACC_LIN * cs.DT, min(cs.ACC_LIN * cs.DT, tv - sim.v))
        sim.w += max(-cs.ACC_ANG * cs.DT, min(cs.ACC_ANG * cs.DT, tw - sim.w))
        sim.h += sim.w * cs.DT
        sim.x += sim.v * cs.DT * math.cos(sim.h); sim.y += sim.v * cs.DT * math.sin(sim.h)
        sim.ex, sim.ey = sim.x, sim.y
        sim.t += cs.DT; step += 1
        track[round(sim.x * 2) / 2] = sim.y
    sim.close()
    return track


def test_line_follow_closes_the_cross_track_error():
    on, off = _drive(True), _drive(False)
    e_on, e_off = abs(on[2.5]), abs(off[2.5])
    print(f'cross-track at x=2.5 m: with line follow {e_on:.3f} m, without {e_off:.3f} m')
    print('with   :', {k: round(v, 3) for k, v in sorted(on.items()) if k in (0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0)})
    print('without:', {k: round(v, 3) for k, v in sorted(off.items()) if k in (0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0)})
    assert e_on < 0.10
