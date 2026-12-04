#!/usr/bin/env python3
"""S1 robust navigation suite: many start poses / legs per stage, judged on Gazebo ground truth.
Pass = reached within tol, no contact (clearance > 0), roll < 25 deg, lateral deviation bound for the leg."""
import json, math, os, sys, time
sys.path.insert(0, os.path.dirname(__file__))
import rclpy
from harness import Sim, write_result
from common import Rc
from tape_check import check_trace

# name, start(x,y,yaw[,z]), goal(x,y), tol, max_lat_dev   (z: spawn height, default 0.15 m; on the 0.36 m plateau use 0.51)
CASES = [
 ('straight 5.8m',            (0, 0, 0),        (5.8, 0),     0.35, 1.2),
 ('straight, 20deg yaw start', (0, 0, 0.35),    (5.8, 0),     0.35, 1.2),
 ('straight, 0.3m lateral',   (0, 0.3, 0),      (5.8, 0),     0.35, 1.2),
 ('straight, reversed start', (5.8, 0, math.pi), (0.0, 0),    0.35, 1.5),
 ('left-turn leg',            (6, 0, 0),        (12.5, 3.2),  0.40, 1.2),
 ('cones+barrels',            (5.5, 0, 0),      (13.5, 0),    0.45, 2.0),
 ('narrow bridge',            (13.5, -2.5, 0),  (17.6, -2.5), 0.40, 0.45),
 ('ramp up/down',             (18.25, -2.5, 0), (23.5, -2.5), 0.45, 0.6),
 ('tunnel',                   (24.1, -2.6, 0),  (29.0, -2.6), 0.45, 0.45),
 # S9 drives down the ramp straight into the tunnel (0.8 m gap): the scan plane is still rocking at the mouth (S9 2026-12-01 failure)
 ('ramp exit into tunnel',    (21.0, -2.5, 0, 0.51), (29.0, -2.6), 0.45, 0.45),
 ('rough patch',              (29.5, -1.9, 0),  (33.5, -1.9), 0.45, 0.8),
 ('slick tile zone',          (29.5, -5.0, 0),  (33.5, -5.0), 0.45, 0.8),
 ('parking approach',         (39.5, -5.0, 0),  (42.0, -5.0), 0.30, 0.4),
]

def main():
    only = sys.argv[1:] 
    # A 2D LiDAR cannot tell a ramp from a wall, so the mission layer must declare climbable structures. This arena's incline + bridge exit:
    sim = Sim(stack=True, log_dir=os.environ.get('S1_LOGS'), node_params={'local_planner_node': ['traversable_zones:=[17.3,-3.2,23.8,-1.8]']}); rclpy.init(); res = []
    try:
        sim.start(); time.sleep(4); n = Rc(sim.gt); n.spin_for(2)
        for name, start, (gx, gy), tol, lat in CASES:
            sx, sy, syaw = start[:3]
            if only and not any(o in name for o in only): continue
            print(f'CASE_START {name} {time.time():.3f}', flush=True)
            n.teleport(sx, sy, syaw, *start[3:]); n.wait_sim(1.0)
            m = n.drive_to(gx, gy, timeout_s=90, tol=tol, line_from=(sx, sy))
            n.wait_sim(1.0)
            if os.environ.get('S1_TRACE'): e=n.est.pose.position if n.est else None; print('  trace(every 10s):', [(round(q['t']),round(q['x'],2),round(q['y'],2),round(q['yaw'],2)) for i,q in enumerate(n.last_trace) if i%max(1,len(n.last_trace)//18)==0], 'final /pose est:', (round(e.x,2),round(e.y,2)) if e else None)
            tape = check_trace(n.last_trace) if getattr(n, 'last_trace', None) else {}
            m['tape'] = tape                  # ground truth: a footprint corner on / over the lane tape (tape_check.py)
            ok = (m.get('reached') and m['min_clearance'] > 0.0 and m['max_abs_roll_deg'] < 25 and m['max_lat_dev'] < lat
                  and (tape.get('max_over_m') is None or tape['max_over_m'] <= 0.0))
            e, g = n.est, n.rover()      # estimator error: /pose against Gazebo truth at the end of the case
            m['est_err'] = math.hypot(e.pose.position.x - g[0], e.pose.position.y - g[1]) if (e and g) else None
            m.update(case=name, passed=bool(ok), lat_limit=lat); res.append(m)
            print(f"[{'PASS' if ok else 'FAIL'}] {name}: reached={m.get('reached')} err={m.get('final_err',-1):.2f} lat={m.get('max_lat_dev',-1):.2f}/{lat} "
                  f"est_err={(m.get('est_err') if m.get('est_err') is not None else -1):.2f} clr={m.get('min_clearance',-1):.2f}({m.get('clr_obstacle')}) roll={m.get('max_abs_roll_deg',0):.1f} pitch={m.get('max_abs_pitch_deg',0):.1f} t={m.get('duration_sim_s',0):.0f}s "
                  f"tape_over={tape.get('max_over_m')}m for {tape.get('over_s')}s at {tape.get('worst')}", flush=True)
        n.destroy_node()
    finally:
        rclpy.shutdown(); sim.stop()
    write_result(os.path.join(os.environ.get('ROBUST_RESULTS', os.path.join(os.path.dirname(__file__), 'results')), 's1_navigation.json'), res)
    print(f"S1: {sum(r['passed'] for r in res)}/{len(res)} passed")
main()
