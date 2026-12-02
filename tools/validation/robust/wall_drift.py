#!/usr/bin/env python3
"""Blocked-rover drift probe: the rover creeps into a wall and keeps its wheels turning (as at the S4b pick station when it touches the
pedestal). Encoders keep integrating distance the body never covers; the StallGuard (pose_estimator_node, needs /vo_speed evidence) is meant to stop that.

Runs the stripped test world plus a wall at x = 2.5, encoders as the speed source, the simulated flow sensor on (IGVC_SIM_FLOW=1) and
the stall guard OFF and ON. Drives (v = --speed) for --push seconds after contact, then stops and waits 3 s.
Prints truth x, /pose x and the error (/pose - truth) at the end of each run.
Env: IGVC_TEST_DOMAIN / IGVC_GZ_PARTITION (harness), WALL_LOGS=<dir>. Usage: wall_drift.py [--speed 0.11] [--push 8] [guard params, e.g. stall_v_min:=0.05]
"""
import math, os, sys, time
import xml.etree.ElementTree as ET
sys.path.insert(0, os.path.dirname(__file__))
import rclpy
from geometry_msgs.msg import Twist
from harness import Sim
from common import Rc
import odo_fused

WALL_X = 2.5
HIT_X = 1.70                      # truth x (base_link) at which the rover touches the wall: it stops at about 1.77


def make_world():
    path = odo_fused.make_world(False, 'wall')
    tree = ET.parse(path)
    world = tree.getroot().find('world')
    world.append(ET.fromstring(
        '<model name="blocking_wall"><static>true</static><pose>%.2f 0 0.25 0 0 0</pose><link name="l"><collision name="c"><geometry><box><size>0.2 3 0.5</size></box></geometry></collision>'
        '<visual name="v"><geometry><box><size>0.2 3 0.5</size></box></geometry></visual></link></model>' % WALL_X))
    tree.write(path)
    return path


def run(guard, speed, push, extra):
    world = make_world()
    params = ['speed_source:=encoders', 'test_mode:=true', f'stall_guard_enable:={"true" if guard else "false"}'] + extra
    sim = Sim(stack=True, skip=('local_planner_node',), log_dir=os.environ.get('WALL_LOGS'), world_file=world,
              node_params={'pose_estimator_node': params}, extra_env={'IGVC_SIM_FLOW': '1'})
    res = None
    try:
        rclpy.init()
        sim.start(); time.sleep(4)
        n = Rc(sim.gt); n.spin_for(2)
        n.teleport(0.0, 0.0, 0.0); n.wait_sim(2.0)
        cmd = Twist(); cmd.linear.x = speed
        t_hit = None; w0 = time.time()
        while time.time() - w0 < 240:
            n.cmd_pub.publish(cmd); rclpy.spin_once(n, timeout_sec=0.04)
            p = n.rover()
            if p and t_hit is None and p[0] >= HIT_X:
                t_hit = n.sim_now()
            if t_hit is not None and n.sim_now() - t_hit > push:
                break
        n.cmd_pub.publish(Twist()); n.wait_sim(3.0)
        p, e = n.rover(), n.est
        res = (p[0], e.pose.position.x)
        n.destroy_node()
    finally:
        try: rclpy.shutdown()
        except Exception: pass
        sim.stop()
        try: os.remove(world)
        except OSError: pass
    return res


def main():
    a = sys.argv[1:]
    speed = float(a[a.index('--speed') + 1]) if '--speed' in a else 0.11
    push = float(a[a.index('--push') + 1]) if '--push' in a else 8.0
    extra = [x for x in a if ':=' in x]
    for guard in (False, True):
        tx, ex = run(guard, speed, push, extra)
        print(f'stall guard {"ON " if guard else "OFF"}: truth x {tx:.3f} m, /pose x {ex:.3f} m, error {ex - tx:+.3f} m after {push:.0f} s pushing the wall at {speed} m/s', flush=True)


if __name__ == '__main__':
    main()
