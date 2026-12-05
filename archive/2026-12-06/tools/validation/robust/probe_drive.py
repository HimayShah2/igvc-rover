#!/usr/bin/env python3
"""Drive-physics probe (no autonomy): yaw rate + centre drift for an in-place turn, and straight-line speed/drift."""
import math, os, sys, time
sys.path.insert(0, os.path.dirname(__file__))
import rclpy
from harness import Sim
from common import Rc
from geometry_msgs.msg import Twist

def main():
    sim = Sim(stack=False); rclpy.init()
    try:
        sim.start(); time.sleep(2); n = Rc(sim.gt); n.spin_for(2)
        out = {}
        for w in (0.5, 1.0, 1.5):
            n.teleport(-6, 0, 0, sync=False); n.spin_for(1)
            a = n.rover_xyyaw(); acc, prev = 0.0, a[2]; c = Twist(); c.angular.z = w; t0 = n.sim_now()
            while n.sim_now() - t0 < 4.0:
                n.cmd_pub.publish(c); n.spin_for(0.05); y = n.rover_xyyaw()[2]
                acc += (y - prev + math.pi) % (2 * math.pi) - math.pi; prev = y
            n.cmd_pub.publish(Twist()); n.wait_sim(1.0); b = n.rover_xyyaw()
            out[f'spin cmd {w} rad/s'] = f'actual {acc / 4.0:.2f} rad/s, drift {math.hypot(a[0]-b[0], a[1]-b[1]):.2f} m over {math.degrees(acc):.0f} deg'
        n.teleport(-6, 0, 0, sync=False); n.spin_for(1); a = n.rover_xyyaw(); c = Twist(); c.linear.x = 0.5; t0 = n.sim_now()
        while n.sim_now() - t0 < 4.0: n.cmd_pub.publish(c); n.spin_for(0.05)
        b = n.rover_xyyaw(); out['straight 0.5 m/s'] = f'{math.hypot(b[0]-a[0], b[1]-a[1])/4.0:.3f} m/s, heading change {math.degrees(b[2]-a[2]):.2f} deg, lateral {b[1]-a[1]:+.3f} m'
        for k, v in out.items(): print(f'{k}: {v}')
        n.destroy_node()
    finally:
        rclpy.shutdown(); sim.stop()
main()
