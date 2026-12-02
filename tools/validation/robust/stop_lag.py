#!/usr/bin/env python3
"""Stop-lag probe: does /pose keep adding distance after the rover has stopped in Gazebo?

Drives open loop (v, w) for a few seconds, then commands 0 and records for 4 s: Gazebo truth speed, the Gazebo DiffDrive odometry
twist (what simulated_esp32_bridge turns into encoder ticks), the encoder-derived /pose speed, and the extra distance /pose adds
after the truth speed fell below 0.01 m/s. Env: IGVC_TEST_DOMAIN / IGVC_GZ_PARTITION (harness), STOP_LOGS=<dir>.
argv: none. Cases are (v, w, seconds).
"""
import math, os, sys, time
sys.path.insert(0, os.path.dirname(__file__))
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from harness import Sim
from common import Rc
import odo_fused

CASES = [(0.11, 0.0, 6.0), (0.11, -0.2, 6.0), (0.30, 0.0, 6.0), (0.05, 0.0, 6.0), (0.11, 0.3, 4.0),
         (0.0, 0.3, 3.0), (0.0, -0.3, 3.0), (0.0, -0.8, 2.0)]    # turns on the spot: wheel odometry vs truth translation


def main():
    world = odo_fused.make_world(False, 'stoplag')
    sim = Sim(stack=True, skip=('local_planner_node',), log_dir=os.environ.get('STOP_LOGS'), world_file=world)
    try:
        rclpy.init()
        sim.start(); time.sleep(4)
        n = Rc(sim.gt); n.spin_for(2)
        rows = []
        n.create_subscription(Odometry, '/model/igvc_rover/odometry', lambda m: rows.append(('odom', n.sim_now(), m.twist.twist.linear.x, m.twist.twist.angular.z)), 10)
        for v, w, secs in CASES:
            n.teleport(0.0, 0.0, 0.0); n.wait_sim(2.0)
            rows.clear(); tr = []
            p_a, e_a = n.rover(), n.est
            cmd = Twist(); cmd.linear.x = v; cmd.angular.z = w
            t0 = n.sim_now()
            while n.sim_now() - t0 < secs:
                n.cmd_pub.publish(cmd); rclpy.spin_once(n, timeout_sec=0.04)
            t_stop = n.sim_now()
            z = Twist()
            while n.sim_now() - t_stop < 4.0:
                n.cmd_pub.publish(z); rclpy.spin_once(n, timeout_sec=0.02)
                p = n.rover(); e = n.est
                if p and e:
                    tr.append((n.sim_now() - t_stop, p[0], p[1], p[3], e.pose.position.x, e.pose.position.y))
            # truth-stopped time: first sample after which the truth moves < 1 mm over 0.3 s
            i_stop = next((i for i in range(len(tr) - 15) if math.hypot(tr[i + 15][1] - tr[i][1], tr[i + 15][2] - tr[i][2]) < 0.001), len(tr) - 1)
            t_s = tr[i_stop][0]
            est_extra = math.hypot(tr[-1][4] - tr[i_stop][4], tr[-1][5] - tr[i_stop][5])
            od = [r for r in rows if r[1] >= t_stop + t_s + 0.3]
            odom_v = max([abs(r[2]) for r in od] or [0.0])
            p_b, e_b = n.rover(), n.est
            d_t = (p_b[0] - p_a[0], p_b[1] - p_a[1]); d_e = (e_b.pose.position.x - e_a.pose.position.x, e_b.pose.position.y - e_a.pose.position.y)
            print(f'  whole case: truth moved ({d_t[0]:.3f}, {d_t[1]:.3f}) m, /pose moved ({d_e[0]:.3f}, {d_e[1]:.3f}) m', flush=True)
            print(f'v={v} w={w}: truth stopped {t_s:.2f} s after the stop command; /pose adds {est_extra * 1000:.1f} mm afterwards; '
                  f'max |odometry vx| after that {odom_v:.3f} m/s', flush=True)
        n.destroy_node()
    finally:
        try: rclpy.shutdown()
        except Exception: pass
        sim.stop()
        try: os.remove(world)
        except OSError: pass


if __name__ == '__main__':
    main()
