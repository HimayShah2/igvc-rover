"""A pole touching the body (inside the nominal footprint skin) must stay in the planner's memory and make the rover back away.
S9 run 8: the memory hygiene deleted points deeper than 5 cm inside the footprint, the planner then saw nothing and pressed on a decision
signpost for 400 s."""
import math
import os
import sys

import numpy as np
import pytest

pytest.importorskip('rclpy')
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tools', 'sim2d'))
cs = pytest.importorskip('course_sim')


def _sim_with_pole(bx, by=0.0):
    sim = cs.Sim(0, 'warmup', 0.0, [], False)
    sim.place(0.0)
    sim.plan.get_logger().set_level(40)
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import Imu
    imu = Imu(); imu.orientation.w = 1.0
    wp = PoseStamped(); wp.header.frame_id = 'odom'; wp.pose.position.x = 6.0
    pm = sim._pose_msg(); sim.plan.pose_cb(pm); sim.plan.imu_cb(imu)
    sm = sim._scan([]); sim.lidar.scan_callback(sm); sim.plan.scan_cb(sm)
    sim.plan.wp_cb(wp)
    key = (int((sim.x + bx) // sim.plan.CELL), int((sim.y + by) // sim.plan.CELL))
    sim.plan.mem[key] = (sim.x + bx, sim.y + by, sim.t, sim.t, False)         # remembered pole (seen on the approach)
    return sim


def test_pole_in_the_skin_stays_in_memory():
    sim = _sim_with_pole(0.40)                              # 0.077 m inside the nominal nose (0.477), deeper than the old 0.05 skin
    obs = sim.plan._update_memory(sim.x, sim.y, 0.0, 0.0)
    assert obs.shape[0] and float(np.min(np.hypot(obs[:, 0] - 0.40, obs[:, 1]))) < 1e-6
    sim.close()


def test_deep_ghost_is_still_dropped():
    sim = _sim_with_pole(0.15)                              # 0.33 m deep: the body is there, it cannot be real
    obs = sim.plan._update_memory(sim.x, sim.y, 0.0, 0.0)
    assert not obs.shape[0] or float(np.min(np.hypot(obs[:, 0] - 0.15, obs[:, 1]))) > 1e-3
    sim.close()


def test_rover_backs_away_from_a_touching_pole():
    sim = _sim_with_pole(0.40)
    sim.plan.plan_step()
    assert sim.cmd[0] < 0.0                                  # reverse, not a fast arc into it
    sim.close()
