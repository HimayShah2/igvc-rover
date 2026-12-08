"""A misplaced tape wall (map / held lane edge) with NO LiDAR obstacle must never stop the rover (S9 run 7: 126 s of back-outs, n_obs=0).
Runs the real planner in the 2D course sim with a fake tape wall injected across the lane ahead."""
import math
import os
import sys

import pytest

pytest.importorskip('rclpy')
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tools', 'sim2d'))
cs = pytest.importorskip('course_sim')


def _run(extra=(), cone=None):
    import random
    import numpy as np
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import Imu
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header
    random.seed(1)
    np.random.seed(0)                       # the sim LiDAR noise is np.random: fixed so the result does not depend on test order
    sim = cs.Sim(0, 'warmup', 0.0, list(extra), False)
    if cone:
        sim.static = list(sim.static) + [cone]
    sc = sim.secs[1]
    sim.place(0.0)
    imu = Imu(); imu.orientation.w = 1.0
    wp = PoseStamped(); wp.header.frame_id = 'odom'
    gx, gy, _ = sim.course.at(sc['s1'], 0.0)
    step = 0
    sim.cone_gap = 9.0                                         # smallest footprint gap to the injected cone
    while sim.t < 40:
        if step % 5 == 0:
            pm = sim._pose_msg(); sim.plan.pose_cb(pm); sim.dyn.pose_callback(pm); sim.plan.imu_cb(imu)
            sm = sim._scan(sim.static); sim.lidar.scan_callback(sm); sim.plan.scan_cb(sm)
            cue, cloud = sim._camera(sim.static); sim.plan.lane_cb(cue)
            bx = 4.0 - sim.x                                   # fake tape across the lane at world x = 4
            if 0.5 < bx < 2.6:
                hdr = Header(frame_id='base_link'); hdr.stamp.sec = int(sim.t); hdr.stamp.nanosec = int((sim.t - int(sim.t)) * 1e9)
                sim.plan.tape_cb(point_cloud2.create_cloud_xyz32(hdr, [(float(bx), float(y), 0.0) for y in np.arange(-1.2, 1.2, 0.05)]))
            elif cloud is not None:
                sim.plan.tape_cb(cloud)
            wp.pose.position.x, wp.pose.position.y = gx, gy
            sim.plan.wp_cb(wp); sim.plan.plan_step()
        tv, tw = sim.cmd
        sim.v += max(-cs.ACC_LIN * cs.DT, min(cs.ACC_LIN * cs.DT, tv - sim.v))
        sim.w += max(-cs.ACC_ANG * cs.DT, min(cs.ACC_ANG * cs.DT, tw - sim.w))
        sim.h += sim.w * cs.DT
        sim.x += sim.v * cs.DT * math.cos(sim.h); sim.y += sim.v * cs.DT * math.sin(sim.h)
        sim.ex, sim.ey = sim.x, sim.y
        sim.t += cs.DT; step += 1
        if cone:
            sim.cone_gap = min(sim.cone_gap, cs.foot_circle_gap(sim.x, sim.y, sim.h, *cone))
    sim.close()
    _run.cone_gap = sim.cone_gap
    return sim.x


def test_misplaced_tape_wall_without_obstacle_does_not_stop_the_rover():
    assert _run() > 8.0                       # drove through (it stood at x = 3.4 for 30 s before the fix)


def test_without_the_fallback_the_rover_stands():
    assert _run(['tape_only_cap_m:=0.0']) < 4.5


def test_misplaced_tape_with_a_legal_gap_beside_a_far_cone_does_not_stop_the_rover():
    # S9 run 9 (U-turn exit, 56 s): obstacles 2 m ahead in the lane, a legal gap exists, yet every arc was cut by misplaced tape.
    # The soft pass used to stay closed ('gap exists'); now tape alone never stops the rover. The cone stays a hard obstacle.
    assert _run(cone=(5.4, 0.62, 0.15)) > 8.0


def test_a_cone_in_the_middle_still_blocks():
    # LiDAR obstacles stay hard: the soft pass never drives through them. Before the blocked-nose reverse (2026-12-08) the rover stood at
    # x < 5 m; with the reverse it gets turning room and passes the cone by the soft pass (tape crossed, allowed when no legal gap exists)
    # without touching it. The hard rule is the footprint gap to the cone, not whether the rover stands.
    _run(cone=(5.2, 0.0, 0.15))
    assert _run.cone_gap > 0.05
