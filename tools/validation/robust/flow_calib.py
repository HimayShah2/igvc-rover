#!/usr/bin/env python3
"""Flow sensor scale calibration (PX4 SENS_FLOW_SCALE style): drive a KNOWN straight distance, compare it with the distance the flow
sensor integrates, print the value for `flow_scale_init` (pose_estimator_node parameter).

  scale = flow distance / true distance          (the filter divides the flow by it)

Two modes:
  sim   (default)  Gazebo ground truth is the true distance. Runs the stack with the simulated flow sensor on the stripped test world,
                   drives open loop straight at --speed until the truth distance reaches --distance. Repeats --runs times, prints the
                   median. The sim sensor's scale error is whatever sim_flow_sensor_node says; nothing is assumed here.
  real             The real rover: a taped distance passed as --distance (metres). Start this tool with the rover at the first mark and
                   /vo_speed running (serial_bridge_node enable_flow_vo:=true), press Enter, drive the rover (teleop or by hand) to the
                   second mark, press Enter again. Flow distance = integral of /vo_speed.x (quality >= 0.3) over that time.

Usage: flow_calib.py [sim|real] --distance 6.0 [--speed 0.3] [--runs 3]
Output ends with:  flow_scale_init: <value>   (set it as the flow_scale_init parameter of pose_estimator_node: rover_params.yaml has only a "/**" ros__parameters block)
Env (sim): IGVC_TEST_DOMAIN / IGVC_GZ_PARTITION (harness).  The real mode needs the ROS 2 environment sourced and no Gazebo.
"""
import argparse
import math
import os
import statistics
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def integrate_flow(samples, t0, t1, q_min=0.3, max_hold=0.1):
    """Distance (m) from (t, vx, quality) samples between t0 and t1. The last GOOD sample (quality >= q_min) is held for at most max_hold s,
    so isolated dropouts (a few samples) are bridged, but a real gap of the flow is not measured and not invented (compare coverage())."""
    d, last = 0.0, None                                  # last = (t, vx) of the last good sample
    t_prev = None
    for t, vx, q in samples:
        if t < t0 or t > t1:
            continue
        if t_prev is not None and last is not None:
            d += last[1] * max(0.0, min(t - t_prev, max_hold - (t_prev - last[0])))
        if q >= q_min:
            last = (t, vx)
        t_prev = t
    return d


def scale_from(flow_distance, true_distance):
    if true_distance <= 0.0:
        raise ValueError('true distance must be positive')
    return flow_distance / true_distance


def coverage(samples, t0, t1, q_min=0.3):
    """Share of the leg during which a usable flow sample existed (a low share means the scale is measured on part of the path only)."""
    n = [s for s in samples if t0 <= s[0] <= t1]
    return sum(1 for s in n if s[2] >= q_min) / len(n) if n else 0.0


def run_sim(distance, speed, runs):
    import rclpy
    from geometry_msgs.msg import Twist, Vector3Stamped
    os.environ['IGVC_TEST_SPEED_SOURCE'] = 'flow'
    import odo_fused
    from common import Rc
    from harness import Sim
    world = odo_fused.make_world(False, 'calib')
    sim = Sim(stack=True, skip=('local_planner_node',), log_dir=os.environ.get('CALIB_LOGS'), world_file=world,
              node_params={'pose_estimator_node': ['speed_source:=flow']})
    scales = []
    try:
        rclpy.init()
        sim.start()
        time.sleep(4)
        n = Rc(sim.gt)
        n.spin_for(2)
        samples = []
        n.create_subscription(Vector3Stamped, '/vo_speed', lambda m: samples.append((n.sim_now(), m.vector.x, m.vector.z)), 10)
        for k in range(runs):
            n.teleport(0.0, 0.0, 0.0)
            n.wait_sim(2.0)
            samples.clear()
            p0 = n.rover()
            t0 = n.sim_now()
            cmd = Twist()
            cmd.linear.x = speed
            w0 = time.time()
            while time.time() - w0 < 120:
                n.cmd_pub.publish(cmd)
                rclpy.spin_once(n, timeout_sec=0.04)
                p = n.rover()
                if p and math.hypot(p[0] - p0[0], p[1] - p0[1]) >= distance:
                    break
            n.cmd_pub.publish(Twist())
            n.wait_sim(1.0)                                   # the rover coasts to a stop; both measures include it
            t1 = n.sim_now()
            p1 = n.rover()
            true_d = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            flow_d = integrate_flow(samples, t0, t1)
            s = scale_from(flow_d, true_d)
            scales.append(s)
            print(f'run {k + 1}: true {true_d:.3f} m, flow {flow_d:.3f} m, scale {s:.4f}, coverage {100 * coverage(samples, t0, t1):.0f} %', flush=True)
        n.destroy_node()
    finally:
        try:
            rclpy.shutdown()
        except Exception:
            pass
        sim.stop()
        try:
            os.remove(world)
        except OSError:
            pass
    return scales


def run_real(distance):
    import rclpy
    from geometry_msgs.msg import Vector3Stamped
    from rclpy.node import Node
    rclpy.init()
    node = Node('flow_calib')
    samples = []
    node.create_subscription(Vector3Stamped, '/vo_speed', lambda m: samples.append((time.time(), m.vector.x, m.vector.z)), 10)
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.05)
    input(f'Rover at the first mark, /vo_speed running. Press Enter, drive exactly {distance} m straight, press Enter at the second mark ')
    t0 = time.time()
    import threading
    done = threading.Event()
    threading.Thread(target=lambda: (input(), done.set()), daemon=True).start()
    while not done.is_set():
        rclpy.spin_once(node, timeout_sec=0.05)
    t1 = time.time()
    node.destroy_node()
    rclpy.shutdown()
    flow_d = integrate_flow(samples, t0, t1)
    print(f'flow distance {flow_d:.3f} m over a true {distance} m, coverage {100 * coverage(samples, t0, t1):.0f} %')
    return [scale_from(flow_d, distance)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', nargs='?', default='sim', choices=['sim', 'real'])
    ap.add_argument('--distance', type=float, default=6.0)
    ap.add_argument('--speed', type=float, default=0.3)
    ap.add_argument('--runs', type=int, default=3)
    a = ap.parse_args()
    scales = run_sim(a.distance, a.speed, a.runs) if a.mode == 'sim' else run_real(a.distance)
    med = statistics.median(scales)
    print(f'flow_scale_init: {med:.4f}   (spread {max(scales) - min(scales):.4f} over {len(scales)} run(s))')
    if max(scales) - min(scales) > 0.02:
        print('WARNING: runs disagree by more than 2 %: lengthen the leg or check the floor texture before using this value')


if __name__ == '__main__':
    main()
