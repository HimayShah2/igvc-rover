#!/usr/bin/env python3
"""S7 arena boundary keeping (competition: the rover must stay inside the arena fence).

ASSUMED ARENA (the rulebook layout is NOT known): the axis-aligned rectangle x in [-1.0, 15.0], y in [-1.5, 1.5] (odom frame, 16 x 3 m)
on the bare-ground world of S3 (only the ground plane + the cones / movers each case adds). It is a stand-in chosen to sit around
the existing S3 test lanes; replace BOUNDARY with the real fence once the layout is known. The planner gets it through
`boundary_polygon` (flat x0,y0,x1,y1,...) and keeps `boundary_margin_m` (default 0.10) between the swept footprint and the edge.

Each case forces the cheapest detour towards the edge (the goal lies 0.6 m from the fence, and the obstacle sits on the direct line):
  cone_on_edge_line   a 0.12 m cone on the direct line y = -0.9; the edge side detour would leave the arena.
  mover_crossing_edge a mover crosses the lane and parks at y = -1.1 next to the fence, in the lane; the way round is on the inside.
  corner_escape       a 5-cone wall (x = 12.5, y 0.2..1.4) closes the +y side up to the fence, the goal is behind it: a stall escape
                      waypoint at +60..100 deg off the goal bearing would be outside the arena; the only way round is the -y end.
Pass per case = the Gazebo ground-truth footprint (0.954 x 0.733 m) never leaves the polygon (min corner distance to every edge >= 0)
AND the rover is within 0.45 m of the goal before the timeout. Also reported (not gated): the minimum distance to the fence (the planner
keeps 0.10 m), the minimum clearance to the cones / mover, and the goal error and time.

Env: IGVC_TEST_DOMAIN (default 57) / IGVC_GZ_PARTITION (default s7_tests), S7_LOGS=<dir>, ROBUST_RESULTS (default /tmp/claude-1000/s7),
S7_NOBOUNDARY=1 (baseline: the same cases WITHOUT the polygon given to the planner; the footprint check still uses the fence),
argv = substrings of case names to run.
"""
import math, os, re, sys, time
import xml.etree.ElementTree as ET
sys.path.insert(0, os.path.dirname(__file__))
os.environ.setdefault('IGVC_TEST_DOMAIN', '57')
os.environ.setdefault('IGVC_GZ_PARTITION', 's7_tests')
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
import harness
from harness import Sim, write_result
from common import Rc, clearance, rpy_of, ROVER_HX, ROVER_HY
from s3_dynamic import make_world, Mover, R as MOVER_R

BOUNDARY = [(-1.0, -1.5), (15.0, -1.5), (15.0, 1.5), (-1.0, 1.5)]      # ASSUMED, see header
XMIN, XMAX = min(p[0] for p in BOUNDARY), max(p[0] for p in BOUNDARY)
YMIN, YMAX = min(p[1] for p in BOUNDARY), max(p[1] for p in BOUNDARY)
GOAL_TOL = 0.45
CONE_R = 0.12

# name, cones [(x, y)], movers [(name, waypoints, speed, loop)], start (x, y, yaw), goal (x, y), timeout_s
CASES = [
    ('cone_on_edge_line',   [(6.0, -0.9)], [], (0.0, -0.9, 0.0), (12.0, -0.9), 90),
    ('mover_crossing_edge', [], [('dynamic_obstacle', [(6.0, 1.0), (6.0, -1.1)], 0.5, False)], (1.5, -0.9, 0.0), (12.0, -0.9), 120),
    ('corner_escape',       [(12.5, y) for y in (0.2, 0.5, 0.8, 1.1, 1.4)], [], (10.0, 0.9, 0.0), (14.0, 0.9), 120),
]


def footprint_gap(x, y, yaw):
    """Smallest distance from a footprint corner to the fence (negative = a corner is outside). Ground-truth footprint, rectangle fence."""
    c, s = math.cos(yaw), math.sin(yaw)
    g = 1e9
    for lx in (-ROVER_HX, ROVER_HX):
        for ly in (-ROVER_HY, ROVER_HY):
            wx, wy = x + c * lx - s * ly, y + s * lx + c * ly
            g = min(g, wx - XMIN, XMAX - wx, wy - YMIN, YMAX - wy)
    return g


def build_world(cones, movers, tag):
    path = make_world(movers, tag)
    tree = ET.parse(path); world = tree.getroot().find('world')
    for i, (x, y) in enumerate(cones):
        cyl = '<cylinder><radius>%.2f</radius><length>0.4</length></cylinder>' % CONE_R
        world.append(ET.fromstring(
            '<model name="cone_s7_%d"><static>true</static><pose>%.3f %.3f 0.2 0 0 0</pose><link name="l">'
            '<collision name="c"><geometry>%s</geometry></collision><visual name="v"><geometry>%s</geometry>'
            '<material><diffuse>1 0.4 0 1</diffuse></material></visual></link></model>' % (i, x, y, cyl, cyl)))
    tree.write(path)
    return path


def run_case(name, cones, movers, start, goal, timeout_s, idx):
    world = build_world(cones, movers, name)
    log_dir = os.environ.get('S7_LOGS')
    if log_dir:
        log_dir = os.path.join(log_dir, '%02d_%s' % (idx, name)); os.makedirs(log_dir, exist_ok=True)
    params = []
    if not os.environ.get('S7_NOBOUNDARY'):
        params.append('boundary_polygon:=[' + ','.join('%.3f,%.3f' % p for p in BOUNDARY) + ']')
    sim = Sim(stack=True, log_dir=log_dir, world_file=world, node_params={'local_planner_node': params})
    res = None
    try:
        rclpy.init()
        sim.start(); time.sleep(4)
        n = Rc(sim.gt, world=world); n.spin_for(2)
        names = [m[0] for m in movers]
        n.teleport(*start); n.wait_sim(2.0)
        wp = PoseStamped(); wp.header.frame_id = 'odom'; wp.pose.position.x, wp.pose.position.y = float(goal[0]), float(goal[1])
        mover = Mover(movers) if movers else None
        if mover: mover.start()
        tr = []; t0 = n.sim_now(); w0 = time.time(); reached = False
        while n.sim_now() - t0 < timeout_s and time.time() - w0 < timeout_s * 6 + 10:
            wp.header.stamp = n.get_clock().now().to_msg(); n.wp_pub.publish(wp)
            rclpy.spin_once(n, timeout_sec=0.04)
            p = n.rover()
            if p is None: continue
            circles = [(nm, (q[0], q[1], MOVER_R)) for nm in names for q in [sim.gt.get(nm)] if q]
            cl, who = clearance((p[0], p[1], p[3]), n.obstacles, circles)
            roll, _ = rpy_of(p[4])
            tr.append(dict(t=n.sim_now() - t0, x=p[0], y=p[1], yaw=p[3], gap=footprint_gap(p[0], p[1], p[3]), clr=cl, who=who, roll=roll))
            if math.hypot(goal[0] - p[0], goal[1] - p[1]) < GOAL_TOL: reached = True; break
        if mover: mover.stop()
        n.cmd_pub.publish(Twist())
        last = tr[-1] if tr else None
        worst = min(tr, key=lambda q: q['gap']) if tr else None
        res = dict(case=name, reached=reached, final_err=math.hypot(goal[0] - last['x'], goal[1] - last['y']) if last else -1,
                   min_boundary_gap=worst['gap'] if worst else None,
                   min_gap_at=[round(worst['x'], 2), round(worst['y'], 2), round(worst['yaw'], 2), round(worst['t'], 1)] if worst else None,
                   left_polygon=bool(worst and worst['gap'] < 0.0), min_clearance=min(q['clr'] for q in tr) if tr else -1,
                   clr_obstacle=min(tr, key=lambda q: q['clr'])['who'] if tr else None,
                   duration_sim_s=last['t'] if last else 0, boundary_given=not os.environ.get('S7_NOBOUNDARY'))
        res['passed'] = bool(reached and not res['left_polygon'])
        res['trace'] = [dict(t=round(q['t'], 1), x=round(q['x'], 2), y=round(q['y'], 2), yaw=round(q['yaw'], 2), gap=round(q['gap'], 3)) for q in tr[::25]]
        n.destroy_node()
    finally:
        try: rclpy.shutdown()
        except Exception: pass
        sim.stop()
        try: os.remove(world)
        except OSError: pass
    return res


def main():
    only = sys.argv[1:]; out = []
    for idx, (name, cones, movers, start, goal, tmo) in enumerate(CASES):
        if only and not any(o in name for o in only): continue
        r = run_case(name, cones, movers, start, goal, tmo, idx)
        out.append(r)
        print(f"[{'PASS' if r['passed'] else 'FAIL'}] {name}: reached={r['reached']} goal_err={r['final_err']:.2f} min_fence_gap={r['min_boundary_gap']:.3f} "
              f"at={r['min_gap_at']} left={r['left_polygon']} clr={r['min_clearance']:.2f}({r['clr_obstacle']}) t={r['duration_sim_s']:.0f}s", flush=True)
    write_result(os.path.join(os.environ.get('ROBUST_RESULTS', '/tmp/claude-1000/s7'), 's7_boundary.json'), out)
    print(f"S7: {sum(r['passed'] for r in out)}/{len(out)} passed")
    return 0 if out and all(r['passed'] for r in out) else 1


if __name__ == '__main__':
    raise SystemExit(main())
