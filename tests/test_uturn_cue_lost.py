"""U-turn apex with the camera lane cue lost at the turn entry (S9 Gazebo 2026-12-04): the held straight lane edge must not veto every
right-turning arc. Runs the real planner in the 2D course sim (tools/sim2d); the rover must drive the apex inside the tape."""
import math
import os
import sys

import pytest

pytest.importorskip('rclpy')
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tools', 'sim2d'))
cs = pytest.importorskip('course_sim')


def _drive(cue_off_s=1.5):
    import random
    random.seed(1)                       # escape legs draw random angles
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import Imu
    sim = cs.Sim(0, 'U-turn', 0.0, [], False)
    sc = sim.secs[1]
    goals = [sc['s0'] + 2.0 + 1.5 * math.pi / 2, sc['s1']]      # apex, exit
    sim.place(sc['s0'])
    imu = Imu(); imu.orientation.w = 1.0
    wp = PoseStamped(); wp.header.frame_id = 'odom'
    gi, step, maxout, apex_out = 0, 0, -9.0, None
    while sim.t < 70 and gi < len(goals):
        gx, gy, _ = sim.course.at(goals[gi], 0.0)
        if step % 5 == 0:
            pm = sim._pose_msg(); sim.plan.pose_cb(pm); sim.dyn.pose_callback(pm); sim.plan.imu_cb(imu)
            sm = sim._scan(sim.static); sim.lidar.scan_callback(sm); sim.plan.scan_cb(sm)
            cue, cloud = sim._camera(sim.static)
            if sim.s - sc['s0'] >= cue_off_s:
                cue.z, cloud = 0.0, None                           # camera lost the lane (and sends no tape points)
            sim.plan.lane_cb(cue)
            if cloud is not None:
                sim.plan.tape_cb(cloud)
            wp.pose.position.x, wp.pose.position.y = gx, gy
            sim.plan.wp_cb(wp); sim.plan.plan_step()
        tv, tw = sim.cmd
        sim.v += max(-cs.ACC_LIN * cs.DT, min(cs.ACC_LIN * cs.DT, tv - sim.v))
        sim.w += max(-cs.ACC_ANG * cs.DT, min(cs.ACC_ANG * cs.DT, tw - sim.w))
        sim.h += sim.w * cs.DT
        sim.x += sim.v * cs.DT * math.cos(sim.h); sim.y += sim.v * cs.DT * math.sin(sim.h)
        sim.ex, sim.ey = sim.x, sim.y
        sim.s, _, _ = sim.course.project(sim.x, sim.y, sim.s)
        sim.t += cs.DT; step += 1
        maxout = max(maxout, max(abs(sim.course.project(cx, cy, sim.s)[1]) for cx, cy in cs.foot_corners(sim.x, sim.y, sim.h)) - cs.HALF_LANE)
        if math.hypot(gx - sim.x, gy - sim.y) < cs.GOAL_TOL:
            gi += 1
            if gi == 1:
                apex_out = maxout
    sim.close()
    return gi, apex_out


def test_uturn_apex_inside_tape_with_cue_lost():
    gi, maxout = _drive()
    assert gi == 2                       # apex and exit reached
    assert maxout < 0.02                 # up to the apex the footprint corners stayed inside the tape (before the fix: 0.80 m over)
