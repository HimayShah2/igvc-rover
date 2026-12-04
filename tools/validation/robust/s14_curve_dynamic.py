#!/usr/bin/env python3
"""S14 curved taped lane + dynamic obstacles, randomised by seed (2026-12-03).

S3 covers moving obstacles only on a STRAIGHT taped path. This suite generates a new course per seed:
  centre line = straight lead-in -> circular arc (radius, turn angle, left/right random) -> straight exit,
  tape on both sides at +-LANE_HALF (polyline of short boxes), 1-2 movers of random kind:
    cross     crosses the lane once at a random point of the curve, then parks outside the tape
    oncoming  drives against the rover along the centre line, offset towards one tape, stops in the lane
    ahead     drives the same way, slower than the rover, near one tape
    parked    static, near one tape (a pass inside the other tape exists)
The rover gets waypoints along the centre line every WP_STEP m (as the mission feeds waypoints), the next one once it is
within WP_REACH m. Same pass rule as S3 (never relaxed): reached the end AND min clearance >= MIN_CLR AND roll < 25 deg AND
lane_out == 0 (no footprint corner past a tape centre line) AND a parked obstacle is not stared at > STATIC_MAX_WAIT_S.
Seeds make every case repeatable: `s14_curve_dynamic.py 3 17 42` runs seeds 3, 17, 42; no args = seeds 0-9;
`--range A B` = seeds A..B-1. `--print` only prints the generated cases.
Env: S14_LOGS=<dir> (per-case node logs), IGVC_SIM_GUI=1 (Gazebo window), ROBUST_RESULTS."""
import math, os, random, re, sys, time
import xml.etree.ElementTree as ET
sys.path.insert(0, os.path.dirname(__file__))
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from harness import Sim, write_result
from common import Rc, clearance, rpy_of, ROVER_HX, ROVER_HY
from s3_dynamic import ARENA, MIN_CLR, LANE_HALF, STATIC_MAX_WAIT_S, R, Mover

WP_STEP, WP_REACH = 1.5, 0.8
SEG = 0.25                      # m: tape box length along the centre line


def centre_line(lead, radius, turn, exit_len, ds=0.05):
    """Dense centre line [(x, y, heading)] starting at (0, 0) heading +x. turn > 0 = left."""
    pts = []
    for i in range(int(lead / ds) + 1):
        pts.append((i * ds, 0.0, 0.0))
    sgn = 1.0 if turn > 0 else -1.0
    cx, cy = lead, sgn * radius
    n = int(abs(turn) * radius / ds)
    for i in range(1, n + 1):
        a = abs(turn) * i / n
        pts.append((cx + radius * math.sin(a), cy - sgn * radius * math.cos(a), sgn * a))
    x0, y0, h = pts[-1]
    for i in range(1, int(exit_len / ds) + 1):
        pts.append((x0 + i * ds * math.cos(h), y0 + i * ds * math.sin(h), h))
    return pts


def offset(p, d):
    """Point d m to the LEFT of centre-line sample p."""
    return p[0] - d * math.sin(p[2]), p[1] + d * math.cos(p[2])


def gen_case(seed):
    rng = random.Random(seed)
    lead = rng.uniform(2.5, 5.0)
    radius = rng.uniform(3.0, 8.0)
    turn = rng.choice((-1, 1)) * math.radians(rng.uniform(45.0, 160.0))
    exit_len = rng.uniform(3.0, 5.0)
    cl = centre_line(lead, radius, turn, exit_len)
    L = len(cl) - 1
    i_arc0, i_arc1 = int(lead / 0.05), int(lead / 0.05 + abs(turn) * radius / 0.05)
    movers = []
    kinds = rng.sample(['cross', 'oncoming', 'ahead', 'parked'], rng.choice((1, 1, 2)))
    for k, kind in enumerate(kinds):
        nm = 'dynamic_obstacle' if k == 0 else 'dynamic_obstacle_2'
        side = rng.choice((-1, 1))
        if kind == 'cross':
            p = cl[rng.randint(i_arc0, i_arc1)]
            a, b = offset(p, side * 2.2), offset(p, -side * 2.6)
            movers.append((kind, (nm, [a, b], rng.uniform(0.3, 0.9), False)))
        elif kind == 'oncoming':
            i0 = rng.randint(max(i_arc0, int(0.6 * L)), L)
            i1 = rng.randint(i_arc0, max(i_arc0, i0 - 40))
            wps = [offset(cl[i], side * 0.55) for i in range(i0, i1 - 1, -20)]
            movers.append((kind, (nm, wps, rng.uniform(0.2, 0.4), False)))
        elif kind == 'ahead':
            i0 = rng.randint(int(lead / 0.05 * 0.5), i_arc0 + 10)
            wps = [offset(cl[i], side * 0.55) for i in range(i0, L + 1, 20)]
            movers.append((kind, (nm, wps, rng.uniform(0.15, 0.3), False)))
        else:
            p = cl[rng.randint(i_arc0, i_arc1)]
            movers.append((kind, (nm, [offset(p, side * 0.55)], 0.0)))
    desc = (f'seed {seed}: lead {lead:.1f} m, R {radius:.1f} m, turn {math.degrees(turn):+.0f} deg, exit {exit_len:.1f} m, '
            + ', '.join(f'{k}' + (f' {p[2]:.2f} m/s' if len(p[1]) > 1 else '') for k, p in movers))
    return dict(seed=seed, cl=cl, movers=movers, desc=desc, kinds=[k for k, _ in movers],
                timeout=60.0 + (L * 0.05) / 0.2)


def make_world(case):
    tree = ET.parse(ARENA); world = tree.getroot().find('world')
    for m in list(world.findall('model')):
        if m.get('name') != 'ground_plane':
            world.remove(m)
    for pl in list(world.findall('plugin')):
        if 'trajectory-follower' in pl.get('filename', ''):
            world.remove(pl)
    for _, (name, wps, *_r) in case['movers']:
        x0, y0 = wps[0]
        world.append(ET.fromstring(
            '<model name="%s"><pose>%.3f %.3f 0.4 0 0 0</pose><link name="link"><gravity>false</gravity><kinematic>true</kinematic>'
            '<inertial><mass>5.0</mass><inertia><ixx>0.1</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.1</iyy><iyz>0</iyz><izz>0.1</izz></inertia></inertial>'
            '<collision name="c"><geometry><cylinder><radius>%.2f</radius><length>0.8</length></cylinder></geometry></collision>'
            '<visual name="v"><geometry><cylinder><radius>%.2f</radius><length>0.8</length></cylinder></geometry>'
            '<material><diffuse>0.9 0.1 0.8 1</diffuse></material></visual></link></model>' % (name, x0, y0, R, R)))
    vis = []
    step = int(SEG / 0.05)
    cl = case['cl']
    for j, (side, col) in enumerate(((1, '0.98 0.85 0.05 1'), (-1, '0.98 0.98 0.98 1'))):
        for i in range(0, len(cl) - step, step):
            a, b = offset(cl[i], side * LANE_HALF), offset(cl[i + step], side * LANE_HALF)
            mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
            ln = math.hypot(b[0] - a[0], b[1] - a[1]) + 0.02
            vis.append('<visual name="t%d_%d"><pose>%.3f %.3f 0 0 0 %.4f</pose><geometry><box><size>%.3f 0.09 0.005</size></box></geometry>'
                       '<material><diffuse>%s</diffuse></material></visual>' % (j, i, mx, my, math.atan2(b[1] - a[1], b[0] - a[0]), ln, col))
    world.append(ET.fromstring('<model name="s14_lane_tape"><static>true</static><pose>0 0 0.004 0 0 0</pose><link name="link">'
                               + ''.join(vis) + '</link></model>'))
    path = os.path.join(os.path.dirname(os.path.abspath(ARENA)), '_variant_s14_%d_%d.sdf' % (case['seed'], os.getpid()))
    tree.write(path)
    return path


def lane_out_at(cl, x, y, yaw):
    """How far the worst footprint corner is past a tape centre line (m, <= 0 = inside)."""
    c, s = math.cos(yaw), math.sin(yaw)
    worst = -9.0
    for ax in (-1, 1):
        for ay in (-1, 1):
            px, py = x + ax * ROVER_HX * c - ay * ROVER_HY * s, y + ax * ROVER_HX * s + ay * ROVER_HY * c
            d = min(math.hypot(px - q[0], py - q[1]) for q in cl[::2])
            worst = max(worst, d - LANE_HALF)
    return worst


def run_case(case, idx):
    world = make_world(case)
    log_dir = os.environ.get('S14_LOGS')
    if log_dir:
        log_dir = os.path.join(log_dir, '%02d_seed%d' % (idx, case['seed'])); os.makedirs(log_dir, exist_ok=True)
    sim = Sim(stack=True, log_dir=log_dir, world_file=world, extra_nodes=[('igvc_perception', 'lane_estimator_node')],
              # obstacle suite: the estimator starts calibrated to the sim flow sensor (sim_flow_sensor_node flow_scale_err 0.03), so a
              # miss is avoidance, not the deliberate sensor error (user 2026-12-03). Test-only: the rover config is unchanged.
              node_params={'pose_estimator_node': ['flow_scale_init:=1.03']})
    patrols = [p for _, p in case['movers']]
    names = [p[0] for p in patrols]
    cl = case['cl']
    wps = [cl[i] for i in range(int(WP_STEP / 0.05), len(cl), int(WP_STEP / 0.05))] + [cl[-1]]
    goal = cl[-1]
    res = None
    try:
        rclpy.init()
        sim.start(); time.sleep(4)
        n = Rc(sim.gt, world=world); n.spin_for(2)
        n.teleport(0.0, 0.0, 0.0); n.wait_sim(2.0)
        mover = Mover(patrols); mover.start()
        wp = PoseStamped(); wp.header.frame_id = 'odom'
        k = 0; tr = []; t0 = n.sim_now(); w0 = time.time(); reached = False
        while n.sim_now() - t0 < case['timeout'] and time.time() - w0 < case['timeout'] * 6 + 10:
            p = n.rover()
            if p is not None and k < len(wps) - 1 and math.hypot(wps[k][0] - p[0], wps[k][1] - p[1]) < WP_REACH:
                k += 1
            wp.header.stamp = n.get_clock().now().to_msg()
            wp.pose.position.x, wp.pose.position.y = float(wps[k][0]), float(wps[k][1])
            n.wp_pub.publish(wp)
            rclpy.spin_once(n, timeout_sec=0.04)
            if p is None: continue
            circles = [(nm, (q[0], q[1], R)) for nm in names for q in [sim.gt.get(nm)] if q]
            clr, who = clearance((p[0], p[1], p[3]), [], circles)
            roll, _ = rpy_of(p[4])
            dmin = min([math.hypot(c[1][0] - p[0], c[1][1] - p[1]) for c in circles] or [99])
            tr.append(dict(t=n.sim_now() - t0, x=p[0], y=p[1], clr=clr, who=who, roll=roll, dmin=dmin,
                           lane_out=lane_out_at(cl, p[0], p[1], p[3])))
            if math.hypot(goal[0] - p[0], goal[1] - p[1]) < 0.45: reached = True; break
        mover.stop(); n.cmd_pub.publish(Twist())
        _e = n.est.pose.position if getattr(n, 'est', None) is not None else None
        _g = n.rover()
        est_err = math.hypot(_e.x - _g[0], _e.y - _g[1]) if (_e is not None and _g is not None) else -1.0
        waited = 0.0
        for i in range(1, len(tr)):
            dt = tr[i]['t'] - tr[i - 1]['t']
            if dt <= 0: continue
            # 0.5 s window (as the fault counter): the ground-truth pose updates slower than this loop samples it, so consecutive
            # samples often repeat a position and a per-sample speed read 0 while the rover drove (2026-12-03: 'waited 14 s' in a
            # 31 s run that needs 23 s of driving). The limit is unchanged; only the measurement is fixed.
            j = i
            while j > 0 and tr[i]['t'] - tr[j]['t'] < 0.5: j -= 1
            dtw = tr[i]['t'] - tr[j]['t']
            v = math.hypot(tr[i]['x'] - tr[j]['x'], tr[i]['y'] - tr[j]['y']) / dtw if dtw > 0.2 else 1.0
            if v < 0.05 and tr[i]['dmin'] < 3.0:
                waited += dt
        last = tr[-1] if tr else None
        wl = max(tr, key=lambda q: q['lane_out']) if tr else None
        res = dict(est_err=est_err, seed=case['seed'], case=case['desc'], kinds=case['kinds'], reached=reached,
                   final_err=math.hypot(goal[0] - last['x'], goal[1] - last['y']) if last else -1,
                   min_clearance=min(q['clr'] for q in tr) if tr else -1,
                   clr_obstacle=min(tr, key=lambda q: q['clr'])['who'] if tr else None,
                   max_abs_roll_deg=math.degrees(max(abs(q['roll']) for q in tr)) if tr else 0,
                   waited_s=waited, duration_sim_s=last['t'] if last else 0,
                   lane_out=max(0.0, wl['lane_out']) if wl else 0.0,
                   lane_out_at=(round(wl['x'], 2), round(wl['y'], 2), round(wl['t'], 1)) if wl else None)
        res['trace'] = [dict(t=round(q['t'], 1), x=round(q['x'], 2), y=round(q['y'], 2), dmin=round(q['dmin'], 2),
                             lane_out=round(q['lane_out'], 2)) for q in tr[::25]]
        res['passed'] = bool(reached and res['min_clearance'] >= MIN_CLR and res['max_abs_roll_deg'] < 25 and res['lane_out'] <= 0.0
                             and not ('parked' in case['kinds'] and waited > STATIC_MAX_WAIT_S))   # no allowance (audit 2026-12-04)
        n.destroy_node()
    finally:
        try: rclpy.shutdown()
        except Exception: pass
        sim.stop()
        try: os.remove(world)
        except OSError: pass
    return res


def main():
    args = sys.argv[1:]
    only_print = '--print' in args
    args = [a for a in args if a != '--print']
    if args[:1] == ['--range']:
        seeds = list(range(int(args[1]), int(args[2])))
    else:
        seeds = [int(a) for a in args] or list(range(10))
    cases = [gen_case(s) for s in seeds]
    if only_print:
        for c in cases: print(c['desc'])
        return
    out = []
    for idx, c in enumerate(cases):
        r = run_case(c, idx); out.append(r)
        print(f"[{'PASS' if r['passed'] else 'FAIL'}] {r['case']}: reached={r['reached']} err={r['final_err']:.2f} "
              f"clr={r['min_clearance']:.2f}({r['clr_obstacle']}) est_err={r['est_err']:.2f} lane_out={r['lane_out']:.2f}@{r['lane_out_at']} "
              f"waited={r['waited_s']:.1f}s roll={r['max_abs_roll_deg']:.1f} t={r['duration_sim_s']:.0f}s", flush=True)
    write_result(os.path.join(os.environ.get('ROBUST_RESULTS', os.path.join(os.path.dirname(__file__), 'results')), 's14_curve_dynamic.json'), out)
    print(f"S14: {sum(r['passed'] for r in out)}/{len(out)} passed")


if __name__ == '__main__':
    main()
