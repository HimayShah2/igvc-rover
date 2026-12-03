#!/usr/bin/env python3
"""S13 LiDAR static-landmark position fix (checkpoint_correction_node + scan_match.py), judged on Gazebo ground truth.
Each case puts the rover at a true pose, then shifts the ESTIMATE by a known offset (test checkpoint id 99) and holds still
(or drives a leg). Pass = the error along the constrained directions drops below the limit, and nothing is corrected where
no landmark is in view."""
import math, os, sys, time
sys.path.insert(0, os.path.dirname(__file__))
import rclpy
from harness import Sim, write_result
from common import Rc
from igvc_msgs.msg import CheckpointCorrection

# name, true pose (x, y, yaw), estimate offset (dx, dy), drive goal or None, check: 'lat' (y error only) / 'xy' / 'none' (offset must stay)
CASES = [
    ('tunnel lateral 0.4 m, still', (25.0, -2.6, 0.0), (0.0, 0.4), None, 'lat', 0.10),
    ('tunnel lateral 1.2 m + 0.6 m along, still', (24.6, -2.6, 0.0), (0.6, 1.2), None, 'lat', 0.10),
    ('tunnel lateral 0.5 m, driving', (24.1, -2.6, 0.0), (0.0, -0.5), (29.0, -2.6), 'lat', 0.12),
    ('parking pylons 0.4/0.3 m, still', (39.6, -5.0, 0.0), (-0.4, 0.3), None, 'xy', 0.12),
    ('open course, no landmark', (6.0, 0.0, 0.0), (0.3, 0.3), None, 'none', 0.05),
]


def main():
    only = sys.argv[1:]
    sim = Sim(stack=True, log_dir=os.environ.get('S13_LOGS'), node_params={'local_planner_node': ['traversable_zones:=[17.3,-3.2,23.8,-1.8]']})
    rclpy.init(); res = []
    try:
        sim.start(); time.sleep(4); n = Rc(sim.gt); n.spin_for(2)
        for name, (sx, sy, syaw), (ox, oy), goal, check, lim in CASES:
            if only and not any(o in name for o in only): continue
            print(f'CASE_START {name} {time.time():.3f}', flush=True)
            n.teleport(sx, sy, syaw); n.wait_sim(1.0)
            cp = CheckpointCorrection(); cp.checkpoint_id = 99; cp.x = float(sx + ox); cp.y = float(sy + oy)
            for _ in range(3):
                n.cp_pub.publish(cp); n.spin_for(0.1)
            m = {}
            if goal:
                m = n.drive_to(goal[0], goal[1], timeout_s=60, tol=0.45, line_from=(sx, sy))   # without a fix the rover steers 0.5 m off, into a wall
                n.wait_sim(1.0)
            else:
                n.wait_sim(4.0)
            e, g = n.est.pose.position, n.rover()
            ex, ey = e.x - g[0], e.y - g[1]
            if check == 'lat':
                ok = abs(ey) < lim
            elif check == 'xy':
                ok = math.hypot(ex, ey) < lim
            else:
                ok = abs(ex - ox) < lim and abs(ey - oy) < lim          # no landmark: the offset must be kept, no false fix
            if goal:
                ok = ok and m.get('min_clearance', 0) > 0.0
            m.update(case=name, passed=bool(ok), est_err_x=round(ex, 3), est_err_y=round(ey, 3), offset=(ox, oy))
            res.append(m)
            print(f"[{'PASS' if ok else 'FAIL'}] {name}: est_err=({ex:+.2f}, {ey:+.2f}) from offset ({ox:+.2f}, {oy:+.2f}) "
                  f"clr={m.get('min_clearance', -1):.2f}", flush=True)
        n.destroy_node()
    finally:
        rclpy.shutdown(); sim.stop()
    write_result(os.path.join(os.environ.get('ROBUST_RESULTS', os.path.join(os.path.dirname(__file__), 'results')), 's13_lidar_fix.json'), res)
    print(f"S13: {sum(r['passed'] for r in res)}/{len(res)} passed")


main()
