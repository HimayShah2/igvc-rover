#!/usr/bin/env python3
"""S11 cone in the lane, return to the line, judged on Gazebo ground truth. TEST ONLY: no node code is changed.

World (generated at run time under /tmp/claude-1000/s11/): the ground plane of the arena and three straight lanes (8 m apart in y), one per case.
Lane: tapes 1.76 m apart (centres), tape width 0.09, so the inner edges are LANE_IN = 0.835 m from the centre line (same lane as S1c).
The rover starts on the centre line, heading along it. One waypoint, the goal on the centre line, is sent (as S1 does). Cones: radius 0.15 m,
as the arena cones. The lane cue (/lane_offset_v2) is ON (lane_estimator_node + planner lane_enabled) or OFF (baseline).

Cases (s = metres along the lane from the start): 1 cone on the centre line at s=4. 2 cone 0.3 m left of the centre at s=4.
3 two cones 3 m apart on alternate sides: s=4 at +0.3 (left), s=7 at -0.3 (right).
The goal is 6.5 m after the last cone.

Measured (ground truth): min clearance to each cone (footprint to cone, same function as S1), max |lateral offset| (rover centre),
lateral offset 2 m and 4 m after the last cone, lane-line excursion = how far a footprint corner goes beyond the tape inner edge (m, 0 = inside),
time to the goal.

Pass = goal reached (0.35 m) AND min clearance > 0 (no contact) AND |lateral offset 4 m after the last cone| < 0.15 AND lane excursion <= the
minimum the geometry needs + LANE_SLACK. The lane is narrower than the rover plus the cone, so some excursion cannot be avoided: for a cone at
offset c the free span beside the cone is (LANE_IN - (c + R)) on the right and (LANE_IN + c - R) on the left (R = 0.15), the rover is footprint_width (0.71 m) wide;
excursion_min = max(0, footprint_width + SAFETY - span) with the planner's safety margin SAFETY = 0.07 (also printed without the margin). The best side per cone is used.

Env: S11_LOOKAHEAD (m, diagnostic) S11_PLANNER_PARAMS (diagnostic) IGVC_TEST_DOMAIN (63) IGVC_GZ_PARTITION (s11_tests) ROBUST_RESULTS (/tmp/claude-1000/s11) S11_LOGS (<results>/logs) S11_CUE=on|off|both (both)
argv = case-name substrings.  Run: flock /tmp/claude-1000/gz.lock python3 tools/validation/robust/s11_lane_return.py
"""
import math, os, sys, time
import xml.etree.ElementTree as ET
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'sim2d'))
from scan2d import geometry as _geometry  # noqa: E402  (robot_geometry.yaml of this source tree)
_G = _geometry()
os.environ.setdefault('IGVC_TEST_DOMAIN', '63')
os.environ.setdefault('IGVC_GZ_PARTITION', 's11_tests')
os.environ.setdefault('ROBUST_RESULTS', '/tmp/claude-1000/s11')

ARENA = os.path.join(HERE, '..', '..', '..', 'src', 'igvc_simulation', 'worlds', 'igvc_arena.sdf')
HALF_W, TAPE_W = 0.88, 0.09
LANE_IN = HALF_W - TAPE_W / 2            # 0.835: inner edge of the tape
ROVER_W = _G['footprint_width']
CONE_R, SAFETY = 0.15, 0.07
LANE_SLACK = 0.03                        # allowed excursion above the geometric minimum (fixed before the first run)
LAT_LIMIT, GOAL_TOL = 0.15, 0.35
START_X, LANE_LEN, AFTER_LAST = -9.0, 17.0, 6.5
LANE_DY = 8.0
LOOKAHEAD = float(os.environ.get('S11_LOOKAHEAD', '0'))      # diagnostic: > 0 sends a centre-line waypoint this far ahead of the rover (as S1c) instead of the far goal

# name, lane index, cones as (s, lateral offset, + = left)
CASES = [
    ('1 cone on centre line', 0, [(4.0, 0.0)]),
    ('2 cone 0.3 m left', 1, [(4.0, 0.3)]),
    ('3 two cones alternate sides', 2, [(4.0, 0.3), (7.0, -0.3)]),
]


def lane_y(k): return LANE_DY * (k - 1)


def build_world(out_dir):
    tree = ET.parse(ARENA); world = tree.getroot().find('world')
    for m in list(world.findall('model')):
        if m.get('name') != 'ground_plane': world.remove(m)
    for pl in list(world.findall('plugin')):
        if 'trajectory-follower' in pl.get('filename', ''): world.remove(pl)
    def col(c): return '%.3f %.3f %.3f 1' % c
    YEL, BLU = (0.98, 0.85, 0.05), (0.05, 0.45, 0.98)
    vis = []
    for k, (name, li, cones) in enumerate(CASES):
        y0 = lane_y(li)
        for i in range(int(LANE_LEN / 0.3)):
            x = START_X + 0.15 + 0.3 * i
            for tag, dy, c in (('l', HALF_W, YEL), ('r', -HALF_W, BLU)):
                vis.append('<visual name="%s%d_%d"><pose>%.4f %.4f 0.0025 0 0 0</pose><geometry><box><size>0.45 0.09 0.005</size></box></geometry>'
                           '<material><ambient>%s</ambient><diffuse>%s</diffuse></material></visual>' % (tag, li, i, x, y0 + dy, col(c), col(c)))
    world.append(ET.fromstring('<model name="lane_course"><static>true</static><link name="l">%s</link></model>' % ''.join(vis)))
    n = 0
    for name, li, cones in CASES:
        for s, off in cones:
            n += 1
            world.append(ET.fromstring(
                '<model name="cone_%d"><static>true</static><pose>%.3f %.3f 0.3 0 0 0</pose><link name="link">'
                '<collision name="c"><geometry><cylinder><radius>%.2f</radius><length>0.6</length></cylinder></geometry></collision>'
                '<visual name="v"><geometry><cylinder><radius>%.2f</radius><length>0.6</length></cylinder></geometry>'
                '<material><diffuse>1.0 0.4 0.0 1</diffuse></material></visual></link></model>' % (n, START_X + s, lane_y(li) + off, CONE_R, CONE_R)))
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, 's11_world.sdf'); tree.write(path)
    return path


def excursion_min(cones, safety):
    """Smallest lane-line excursion (m) needed to pass the worst cone, best side per cone."""
    worst = 0.0
    for s, c in cones:
        right = LANE_IN + c - CONE_R                          # free span right of the cone (c = cone offset, + = left)
        left = LANE_IN - c - CONE_R
        need = min(max(0.0, ROVER_W + safety - right), max(0.0, ROVER_W + safety - left))
        worst = max(worst, need)
    return worst


def corners(x, y, yaw, hx=_G['footprint_length'] / 2.0, hy=ROVER_W / 2.0):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * dx - s * dy, y + s * dx + c * dy) for dx in (hx, -hx) for dy in (hy, -hy)]


def analyse(trace, y0, cones, goal_x):
    """Pure function of a trace [dict(t, x, y, yaw, clr, who)] (ground truth). Lateral offset is y - y0 (the lane runs along +x)."""
    last_x = START_X + cones[-1][0]
    r = dict(max_lat=max(abs(p['y'] - y0) for p in trace), min_clearance=min(p['clr'] for p in trace))
    for d in (2.0, 4.0):
        q = next((p for p in trace if p['x'] >= last_x + d), None)
        r['lat_after_%dm' % d] = None if q is None else q['y'] - y0
    exc = 0.0
    for p in trace:
        for (cx, cy) in corners(p['x'], p['y'], p['yaw']):
            exc = max(exc, abs(cy - y0) - LANE_IN)
    r['lane_excursion'] = exc
    r['excursion_min_geometry'] = excursion_min(cones, SAFETY)
    r['excursion_min_no_margin'] = excursion_min(cones, 0.0)
    r['time'] = trace[-1]['t']
    return r


def judge(r, reached):
    lat4 = r.get('lat_after_4m')
    return bool(reached and r['min_clearance'] > 0.0 and lat4 is not None and abs(lat4) < LAT_LIMIT
                and r['lane_excursion'] <= r['excursion_min_geometry'] + LANE_SLACK)


def run_case(n, case, y0, goal_x, timeout_s=90.0):
    from geometry_msgs.msg import PoseStamped, Twist
    import rclpy
    from common import clearance
    name, li, cones = case
    n.teleport(START_X, y0, 0.0); n.wait_sim(1.0)
    wp = PoseStamped(); wp.header.frame_id = 'odom'; wp.pose.position.x = float(goal_x); wp.pose.position.y = float(y0)
    trace, reached = [], False
    t0, w0 = n.sim_now(), time.time()
    circles = [('cone_%d' % i, (START_X + s, y0 + c, CONE_R)) for i, (s, c) in enumerate(cones)]
    cone_clr = {k: 1e9 for k, _ in circles}
    est = {}
    from geometry_msgs.msg import Vector3
    subs = [n.create_subscription(Vector3, '/lane_offset_v2', lambda m: est.update(lat=m.x, hdg=m.y, conf=m.z), 10),     # diagnostics only
            n.create_subscription(Twist, '/cmd_vel', lambda m: est.update(v=m.linear.x, w=m.angular.z), 10)]
    while n.sim_now() - t0 < timeout_s and time.time() - w0 < timeout_s * 6 + 10:
        if LOOKAHEAD > 0.0 and trace:
            wp.pose.position.x = float(min(goal_x, trace[-1]['x'] + LOOKAHEAD))
        wp.header.stamp = n.get_clock().now().to_msg(); n.wp_pub.publish(wp)
        rclpy.spin_once(n, timeout_sec=0.04)
        p = n.rover()
        if p is None: continue
        cl, who = clearance((p[0], p[1], p[3]), [], circles)
        for k, c in circles:
            d, _ = clearance((p[0], p[1], p[3]), [], [(k, c)]); cone_clr[k] = min(cone_clr[k], d)
        trace.append(dict(t=n.sim_now() - t0, x=p[0], y=p[1], yaw=p[3], clr=cl, who=who, **est))
        if math.hypot(goal_x - p[0], y0 - p[1]) < GOAL_TOL: reached = True; break
    for sb in subs: n.destroy_subscription(sb)
    n.cmd_pub.publish(Twist())
    r = analyse(trace, y0, cones, goal_x) if trace else None
    if r is not None: r['clearance_per_cone'] = cone_clr
    return r, reached, trace


def run_mode(cue, only, log_dir, world):
    import rclpy
    from harness import Sim
    from common import Rc
    lane_p = ['lane_enabled:=true', 'lane_topic:=/lane_offset_v2'] if cue else ['lane_enabled:=false']
    lane_p += [q for q in os.environ.get('S11_PLANNER_PARAMS', '').split() if q]      # experiments, e.g. 'lane_ki:=0.0'
    extra = [('igvc_perception', 'lane_estimator_node')] if cue else []
    ld = None
    if log_dir:
        ld = os.path.join(log_dir, 'cue_%s' % ('on' if cue else 'off')); os.makedirs(ld, exist_ok=True)
    sim = Sim(stack=True, log_dir=ld, world_file=world, node_params={'local_planner_node': lane_p, 'pose_estimator_node': ['flow_scale_init:=1.03']}, extra_nodes=extra, skip=() if cue else ('lane_estimator_node',))
    rclpy.init(); out = []
    try:
        sim.start(); time.sleep(4); n = Rc(sim.gt, world=world); n.spin_for(2)
        for case in CASES:
            name, li, cones = case
            if only and not any(o in name for o in only): continue
            y0 = lane_y(li); goal_x = START_X + cones[-1][0] + AFTER_LAST
            r, reached, trace = run_case(n, case, y0, goal_x)
            if os.environ.get('S11_TRACE'):                       # diagnostic: dump the ground-truth trace (lateral = y - y0)
                import json
                with open(os.path.join(os.environ['S11_TRACE'], 'trace_%s_%s.json' % (name.split()[0], 'on' if cue else 'off')), 'w') as f:
                    json.dump([dict(q, lat=q['y'] - y0, s=q['x'] - START_X) for q in trace], f)
            if r is None:
                out.append(dict(case=name, cue=cue, passed=False, reached=False, error='no ground truth')); continue
            ok = judge(r, reached)
            r.update(case=name, cue=cue, passed=ok, reached=reached)
            out.append(r)
            print("[%s] cue=%s %s: reached=%s clr_per_cone=%s max_lat=%.2f lat+2m=%s lat+4m=%s lane_exc=%.3f (min geometry %.3f, without margin %.3f) t=%.0fs" % (
                'PASS' if ok else 'FAIL', 'on' if cue else 'off', name, reached, {k: round(v, 3) for k, v in r['clearance_per_cone'].items()},
                r['max_lat'], 'n/a' if r['lat_after_2m'] is None else '%.3f' % r['lat_after_2m'],
                'n/a' if r['lat_after_4m'] is None else '%.3f' % r['lat_after_4m'], r['lane_excursion'], r['excursion_min_geometry'],
                r['excursion_min_no_margin'], r['time']), flush=True)
            if os.environ.get('S11_DUMP'):
                import json; json.dump(trace, open(os.path.join(os.environ['ROBUST_RESULTS'], 'trace_%s_%s.json' % ('on' if cue else 'off', name[:1])), 'w'))
        n.destroy_node()
    finally:
        rclpy.shutdown(); sim.stop()
    return out


def main():
    from harness import write_result
    res_dir = os.environ['ROBUST_RESULTS']
    world = build_world(res_dir)
    modes = {'on': [True], 'off': [False], 'both': [True, False]}[os.environ.get('S11_CUE', 'both')]
    log_dir = os.environ.get('S11_LOGS', os.path.join(res_dir, 'logs'))
    res = []
    for cue in modes:
        res += run_mode(cue, sys.argv[1:], log_dir, world)
    write_result(os.path.join(res_dir, 's11_lane_return.json'), res)
    print('S11: %d/%d passed' % (sum(bool(r.get('passed')) for r in res), len(res)))


if __name__ == '__main__':
    main()
