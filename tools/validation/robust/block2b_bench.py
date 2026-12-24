#!/usr/bin/env python3
"""Block 2b Gazebo bench (2026-12-23): dynamic obstacles anywhere, with the KINEMATIC mover driver (igvc_simulation mover_driver,
<igvc:patrol> models; IGVC_MOVER_DRIVER=1 makes the harness start it) and movers_enabled on (IGVC_MOVERS_ENABLED=true).

Cases (taped lane, tape centre lines at +-LANE_HALF along the centre line, waypoints every 1.5 m along it):
  two_movers   straight 14 m, two crossing patrols (x 5 at 0.35 m/s, x 9 at 0.3 m/s, opposite phase)
  slow_012     straight 14 m, one crossing patrol at 0.12 m/s (x 6)
  curve        lead 3 m, left arc R 4 m over 90 deg, exit 4 m; a crossing patrol across the middle of the arc at 0.3 m/s
  stop_go      straight 14 m; a crosser at x 6 that stops 3 s in the lane centre and at both ends, 0.4 m/s out and 0.2 m/s back
  fp_walls     S-bend (left 60 deg R 4 m, right 60 deg R 4 m) between walls 1.5 m from the centre line and short boards outside the
               tape, NO movers: any mover reported (dynamic_obstacle_node 'movers N>0' / planner 'mover: new') is a false positive
Judged on Gazebo ground truth: reached the last waypoint, min clearance to every cylinder / wall / board >= MIN_CLR (s3_dynamic),
faults = contact while the rover moves, lane_out (footprint past a tape centre line). Logs in B2B_LOGS/<case>/ (node logs).
Env: IGVC_TEST_DOMAIN, IGVC_GZ_PARTITION, IGVC_SIM_GUI=1 (+ comp_shots.py for screenshots), B2B_LOGS, ROBUST_RESULTS.
Usage: block2b_bench.py [case ...]
"""
import math, os, re, sys, time
import xml.etree.ElementTree as ET
sys.path.insert(0, os.path.dirname(__file__))
os.environ.setdefault('IGVC_MOVER_DRIVER', '1')
os.environ.setdefault('IGVC_MOVERS_ENABLED', 'true')
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from harness import Sim, write_result
from common import Rc, clearance, rpy_of, ROVER_HX, ROVER_HY
from s3_dynamic import ARENA, MIN_CLR, LANE_HALF, R
from s14_curve_dynamic import centre_line, offset

NS = 'https://github.com/igvc-rover/sdf'
WP_STEP, WP_REACH = 1.5, 0.8


def cl_straight(L=14.0):
    return centre_line(L, 4.0, 0.0001, 0.0)[:int(L / 0.05) + 1]


def cl_sbend():
    a = centre_line(3.0, 4.0, math.radians(60), 0.5)
    x0, y0, h0 = a[-1]
    b = centre_line(0.01, 4.0, -math.radians(60), 4.0)
    c, s = math.cos(h0), math.sin(h0)
    return a + [(x0 + c * p[0] - s * p[1], y0 + s * p[0] + c * p[1], h0 + p[2]) for p in b[1:]]


def _arc_mid(cl):
    return cl[len(cl) // 2]


def cases():
    st = cl_straight()
    cv = centre_line(3.0, 4.0, math.radians(90), 4.0)
    sb = cl_sbend()
    pm = _arc_mid(cv)
    return {
        'two_movers': dict(cl=st, timeout=260, movers=[('dynamic_obstacle', [(5.0, 2.0), (5.0, -2.0)], 0.35, True),
                                                      ('dynamic_obstacle_2', [(9.0, -2.2), (9.0, 2.2)], 0.30, True)]),
        'slow_012': dict(cl=st, timeout=320, movers=[('dynamic_obstacle', [(6.0, 1.6), (6.0, -1.6)], 0.12, True)]),
        'curve': dict(cl=cv, timeout=260, movers=[('dynamic_obstacle', [offset(pm, 2.0), offset(pm, -2.0)], 0.30, True)]),
        'stop_go': dict(cl=st, timeout=260, movers=[('dynamic_obstacle', [(6.0, 1.8, 3.0, 0.4), (6.0, 0.0, 3.0, 0.4), (6.0, -1.8, 3.0, 0.2)],
                                                      0.4, True)]),
        'fp_walls': dict(cl=sb, timeout=200, movers=[], walls=True),
    }


def make_world(case, tag):
    ET.register_namespace('igvc', NS)
    tree = ET.parse(ARENA); world = tree.getroot().find('world')
    for m in list(world.findall('model')):
        if m.get('name') != 'ground_plane':
            world.remove(m)
    for pl in list(world.findall('plugin')):
        if 'trajectory-follower' in pl.get('filename', ''):
            world.remove(pl)
    statics = []
    for name, wps, speed, loop in case['movers']:
        x0, y0 = wps[0][:2]
        m = ET.fromstring(
            '<model name="%s"><pose>%.3f %.3f 0.4 0 0 0</pose><link name="link"><gravity>false</gravity><kinematic>true</kinematic>'
            '<inertial><mass>5.0</mass><inertia><ixx>0.1</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.1</iyy><iyz>0</iyz><izz>0.1</izz></inertia></inertial>'
            '<collision name="c"><geometry><cylinder><radius>%.2f</radius><length>0.8</length></cylinder></geometry></collision>'
            '<visual name="v"><geometry><cylinder><radius>%.2f</radius><length>0.8</length></cylinder></geometry>'
            '<material><diffuse>0.9 0.1 0.8 1</diffuse></material></visual></link></model>' % (name, x0, y0, R, R))
        pat = ET.SubElement(m, '{%s}patrol' % NS)
        ET.SubElement(pat, 'speed').text = '%.3f' % speed          # children without a namespace, as igvc_arena.sdf
        ET.SubElement(pat, 'loop').text = 'true' if loop else 'false'
        ww = ET.SubElement(pat, 'waypoints')
        for w in wps:
            ET.SubElement(ww, 'waypoint').text = ' '.join('%.3f' % v for v in w)
        world.append(m)
    cl = case['cl']
    vis = []
    step = 5
    for j, (side, col) in enumerate(((1, '0.98 0.85 0.05 1'), (-1, '0.98 0.98 0.98 1'))):
        for i in range(0, len(cl) - step, step):
            a, b = offset(cl[i], side * LANE_HALF), offset(cl[i + step], side * LANE_HALF)
            mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
            ln = math.hypot(b[0] - a[0], b[1] - a[1]) + 0.02
            vis.append('<visual name="t%d_%d"><pose>%.3f %.3f 0 0 0 %.4f</pose><geometry><box><size>%.3f 0.09 0.005</size></box></geometry>'
                       '<material><diffuse>%s</diffuse></material></visual>' % (j, i, mx, my, math.atan2(b[1] - a[1], b[0] - a[0]), ln, col))
    world.append(ET.fromstring('<model name="b2b_lane_tape"><static>true</static><pose>0 0 0.004 0 0 0</pose><link name="link">'
                               + ''.join(vis) + '</link></model>'))
    if case.get('walls'):
        boxes = []
        for side in (1, -1):                         # walls 1.5 m from the centre line, 0.5 m boxes
            for i in range(0, len(cl) - 10, 10):
                a, b = offset(cl[i], side * 1.5), offset(cl[i + 10], side * 1.5)
                boxes.append(((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, math.atan2(b[1] - a[1], b[0] - a[0]), math.hypot(b[0] - a[0], b[1] - a[1]) + 0.01, 0.06))
        for k, frac in enumerate((0.25, 0.5, 0.75)):  # short boards outside the tape, across and along
            p = cl[int(frac * (len(cl) - 1))]
            q = offset(p, (1 if k % 2 else -1) * 1.15)
            boxes.append((q[0], q[1], p[2] + (math.pi / 2 if k == 1 else 0.0), 0.6, 0.05))
        for n_, (x, y, h, L, W) in enumerate(boxes):
            world.append(ET.fromstring(
                '<model name="b2b_wall_%d"><static>true</static><pose>%.3f %.3f 0.3 0 0 %.4f</pose><link name="link">'
                '<collision name="c"><geometry><box><size>%.3f %.3f 0.6</size></box></geometry></collision>'
                '<visual name="v"><geometry><box><size>%.3f %.3f 0.6</size></box></geometry><material><diffuse>0.55 0.55 0.6 1</diffuse></material>'
                '</visual></link></model>' % (n_, x, y, h, L, W, L, W)))
            statics.append((x, y, h, L, W))
    path = os.path.join(os.path.dirname(os.path.abspath(ARENA)), '_variant_b2b_%s_%d.sdf' % (re.sub(r'\W+', '_', tag), os.getpid()))
    tree.write(path, xml_declaration=True)
    return path, statics


def box_clear(px, py, yaw, boxes):
    """Footprint clearance to static boxes (corner / edge sampling; enough for a report)."""
    best = 9.0
    c, s = math.cos(yaw), math.sin(yaw)
    for x, y, h, L, W in boxes:
        ch, sh = math.cos(h), math.sin(h)
        for u in (-0.5, -0.25, 0.0, 0.25, 0.5):
            for v in (-0.5, 0.5):
                qx, qy = x + u * L * ch - v * W * sh, y + u * L * sh + v * W * ch
                lx, ly = c * (qx - px) + s * (qy - py), -s * (qx - px) + c * (qy - py)
                best = min(best, math.hypot(max(abs(lx) - ROVER_HX, 0.0), max(abs(ly) - ROVER_HY, 0.0)))
    return best


def lane_out_at(cl, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    worst = -9.0
    for ax in (-1, 1):
        for ay in (-1, 1):
            px, py = x + ax * ROVER_HX * c - ay * ROVER_HY * s, y + ax * ROVER_HX * s + ay * ROVER_HY * c
            worst = max(worst, min(math.hypot(px - q[0], py - q[1]) for q in cl[::4]) - LANE_HALF)
    return worst


def log_events(log_dir):
    ev = dict(movers_new=0, cw_watch=0, cw_dash=0, cw_stale=0, cw_blind=0, cw_static=0, tracker_mover_frames=0)
    if not log_dir:
        return ev
    try:
        lp = open(os.path.join(log_dir, 'local_planner_node.log')).read()
        ev.update(movers_new=lp.count('mover: new'), cw_watch=lp.count('crossing_wait: WATCH'), cw_dash=lp.count('crossing_wait: DASH '),
                  cw_stale=lp.count('patrol stale'), cw_blind=lp.count('dash held back'), cw_static=lp.count('STATIC') + lp.count('stood still'))
    except OSError:
        pass
    try:
        dn = open(os.path.join(log_dir, 'dynamic_obstacle_node.log')).read()
        ev['tracker_mover_frames'] = len([m for m in re.findall(r'movers (\d+)', dn) if int(m) > 0])
    except OSError:
        pass
    return ev


def run_case(name, case, idx):
    world, boxes = make_world(case, name)
    log_dir = os.environ.get('B2B_LOGS')
    if log_dir:
        log_dir = os.path.join(log_dir, '%02d_%s' % (idx, name)); os.makedirs(log_dir, exist_ok=True)
    cl = case['cl']
    goals = [(p[0], p[1]) for p in cl[int(WP_STEP / 0.05)::int(WP_STEP / 0.05)]] + [(cl[-1][0], cl[-1][1])]
    sim = Sim(stack=True, log_dir=log_dir, world_file=world, extra_nodes=[('igvc_perception', 'lane_estimator_node')],
              node_params={'pose_estimator_node': ['flow_scale_init:=1.03']})
    res = None
    try:
        rclpy.init()
        sim.start(); time.sleep(4)
        n = Rc(sim.gt, world=world); n.spin_for(2)
        n.teleport(0.0, 0.0, 0.0); n.wait_sim(2.0)
        names = [m[0] for m in case['movers']]
        gi = 0
        wp = PoseStamped(); wp.header.frame_id = 'odom'; wp.pose.position.x, wp.pose.position.y = goals[0]
        tr = []; t0 = n.sim_now(); w0 = time.time(); reached = False
        while n.sim_now() - t0 < case['timeout'] and time.time() - w0 < case['timeout'] * 8 + 10:
            wp.header.stamp = n.get_clock().now().to_msg(); n.wp_pub.publish(wp)
            rclpy.spin_once(n, timeout_sec=0.04)
            p = n.rover()
            if p is None:
                continue
            circles = [(nm, (q[0], q[1], R)) for nm in names for q in [sim.gt.get(nm)] if q]
            cl_, who = clearance((p[0], p[1], p[3]), [], circles)
            bc = box_clear(p[0], p[1], p[3], boxes) if boxes else 9.0
            roll, _ = rpy_of(p[4])
            tr.append(dict(t=n.sim_now() - t0, x=p[0], y=p[1], clr=min(cl_, bc), who=who if cl_ <= bc else 'wall', roll=roll,
                           lane_out=lane_out_at(cl, p[0], p[1], p[3]),
                           movers=[[round(c[1][0], 2), round(c[1][1], 2)] for c in circles]))
            while gi < len(goals) - 1 and math.hypot(goals[gi][0] - p[0], goals[gi][1] - p[1]) < WP_REACH:
                gi += 1; wp.pose.position.x, wp.pose.position.y = goals[gi]
            if gi == len(goals) - 1 and math.hypot(goals[-1][0] - p[0], goals[-1][1] - p[1]) < 0.45:
                reached = True; break
        n.cmd_pub.publish(Twist())
        faults = rammed = 0; j = 0; stops = 0.0
        for i in range(len(tr)):
            while j < i and tr[i]['t'] - tr[j]['t'] > 0.5: j += 1
            dtw = tr[i]['t'] - tr[j]['t']
            v = math.hypot(tr[i]['x'] - tr[j]['x'], tr[i]['y'] - tr[j]['y']) / dtw if dtw > 0.2 else 0.0
            if tr[i]['clr'] < MIN_CLR:
                faults += v > 0.05; rammed += v <= 0.05
            if i and tr[i]['t'] > 3.0 and dtw > 0.2 and v < 0.05:
                stops += tr[i]['t'] - tr[i - 1]['t']
        last = tr[-1] if tr else None
        ev = log_events(log_dir)
        res = dict(case=name, reached=reached, min_clearance=min(q['clr'] for q in tr) if tr else -1,
                   clr_obstacle=min(tr, key=lambda q: q['clr'])['who'] if tr else None, faults=faults, rammed=rammed,
                   lane_out=max([q['lane_out'] for q in tr] + [-9.0]), stopped_s=stops, duration_sim_s=last['t'] if last else 0,
                   max_abs_roll_deg=math.degrees(max(abs(q['roll']) for q in tr)) if tr else 0, events=ev,
                   trace=[dict(t=round(q['t'], 1), x=round(q['x'], 2), y=round(q['y'], 2), clr=round(q['clr'], 2), movers=q['movers']) for q in tr[::25]])
        ok = reached and res['min_clearance'] >= MIN_CLR and res['max_abs_roll_deg'] < 25
        if name == 'fp_walls':
            ok = ok and ev['movers_new'] == 0 and ev['tracker_mover_frames'] == 0
        res['passed'] = bool(ok)
        n.destroy_node()
    finally:
        try: rclpy.shutdown()
        except Exception: pass
        sim.stop()
        try: os.remove(world)
        except OSError: pass
    return res


def main():
    only = sys.argv[1:]
    out = []
    for idx, (name, case) in enumerate(cases().items()):
        if only and name not in only:
            continue
        print(f'=== {name} ===', flush=True)
        r = run_case(name, case, idx)
        out.append(r)
        print(f"[{'PASS' if r['passed'] else 'FAIL'}] {name}: reached={r['reached']} clr={r['min_clearance']:.2f}({r['clr_obstacle']}) "
              f"faults={r['faults']} rammed={r['rammed']} lane_out={r['lane_out']:.2f} stopped={r['stopped_s']:.1f}s t={r['duration_sim_s']:.0f}s "
              f"events={r['events']}", flush=True)
        write_result(os.path.join(os.environ.get('ROBUST_RESULTS', os.path.join(os.path.dirname(__file__), 'results')), 'block2b_bench.json'), out)
    print(f"block2b: {sum(r['passed'] for r in out)}/{len(out)} passed")


if __name__ == '__main__':
    main()
