#!/usr/bin/env python3
"""S10 ramp-angle sweep and underpass test, judged on Gazebo ground truth. TEST ONLY: no node code is changed.

The world is generated at run time into a temp dir under /tmp/claude-1000/s10/ (the files in src/igvc_simulation are not touched):
the physics/plugins of the stock arena, a large ground plane, and every case as its own lane (6 m apart in y, so no case sees another).
The normal autonomy stack drives the rover from before the structure to past it. Each case teleports the rover to its lane (as S1 does).

ASSUMED VALUES (the owner's arena sizes are approximate; replace them when the real numbers are known):
  * Underpass slope: ONE ramp of 8 ft drop over 10 ft run is atan(8/10) = 38.7 deg, taken as 39 deg (UNDERPASS_DEG). The real slope is not given.
  * Underpass depth: 8 ft (2.438 m) below the entry/exit platforms. Flat channel under the roof: 10 ft (3.048 m). Channel width 1.22 m (4 ft).
  * Roof clearance above the channel floor: 1.52 m (5 ft, same as the 15 x 4 x 5 ft tunnel), and 0.70 m to show the stowed rover (0.635 m) fits.
  * Sweep ramps: plateau height SWEEP_H = 0.60 m (not given), flat plateau 1.5 m long, ramp 1.22 m wide, same ramp up and down.
  * Ramp surface friction mu = 0.7 (the arena's bridge ramps; S10_MU overrides). Ground plane mu = 0.9 as in the arena.
  * Rover footprint 0.98 x 0.71 m, stowed height 0.635 m. Rover top = height 0.635 above the flat ground: the model-origin height on flat
    ground is measured at run time (z_flat), so the top corners are placed from the ground-truth orientation.

Pass:
  sweep angle  = goal reached (ground truth, 0.45 m) AND no flip (body up-vector tilted < 72 deg at every sample). The sweep never stops at a fail.
  underpass    = goal reached AND no flip AND no contact with the side walls (footprint clearance >= S10_CONTACT_CLR, default 0.02 m, same
                 definition as S9) AND no contact with the roof (gap between the rover top corners and the roof underside >= 0.02 m).
Recorded per case: max roll / pitch, time, minimum forward speed on the up ramp (0.5 s windows), whether the rover slid back (> 0.15 m backwards
while still on the up ramp), commanded /cmd_vel while it was on the ramp, final pose, pose estimate error, and a plain-words stall hint.
The stall hint is a rule on the logged numbers, not a measurement of the cause. Read the numbers in the JSON.

Env: IGVC_TEST_DOMAIN (default 61) / IGVC_GZ_PARTITION (default s10_tests), ROBUST_RESULTS (default /tmp/claude-1000/s10),
S10_LOGS (default <results>/logs), S10_MU, S10_TIMEOUT_S, S10_CONTACT_CLR, argv = substrings of case names ('ramp 39', 'underpass').
Run it as:  flock /tmp/claude-1000/gz.lock python3 tools/validation/robust/s10_ramp_sweep.py
"""
import math, os, sys, tempfile
import xml.etree.ElementTree as ET
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.environ.setdefault('IGVC_TEST_DOMAIN', '61')
os.environ.setdefault('IGVC_GZ_PARTITION', 's10_tests')
os.environ.setdefault('ROBUST_RESULTS', '/tmp/claude-1000/s10')

sys.path.insert(0, os.path.join(HERE, '..', '..', 'sim2d'))
from scan2d import geometry as _geometry  # noqa: E402  (robot_geometry.yaml of this source tree)
_G = _geometry()
ARENA = os.path.join(HERE, '..', '..', '..', 'src', 'igvc_simulation', 'worlds', 'igvc_arena.sdf')
FT = 0.3048
ANGLES = [12, 20, 25, 30, 35, 39, 45, 50]
SWEEP_H = 0.60                  # ASSUMED plateau height (m)
PLATEAU_LEN = 1.5
WIDTH = 1.22
THICK = 0.10
UNDERPASS_DEG = 39.0            # ASSUMED: atan(8 ft / 10 ft) = 38.7 deg
UNDER_DEPTH = 8 * FT
UNDER_FLAT = 10 * FT            # ASSUMED flat channel length under the roof
ROOFS = [1.52, 0.70]            # roof clearance above the channel floor (m)
LANE_DY = 6.0
GOAL_TOL = 0.45
CONTACT_CLR = float(os.environ.get('S10_CONTACT_CLR', '0.02'))
STOWED_H = 0.635
MU = float(os.environ.get('S10_MU', '0.7'))
FLIP_UPZ = 0.3                  # cos(tilt of the body up-vector): 0.3 = 72.5 deg


def lane_y(k):
    return LANE_DY * (k + 1)


def box_model(name, cx, cy, cz, sx, sy, sz, pitch=0.0, mu=None, colour='0.55 0.4 0.25 1'):
    mu = MU if mu is None else mu
    size = '%.4f %.4f %.4f' % (sx, sy, sz)
    return ET.fromstring(
        '<model name="%s"><static>true</static><pose>%.4f %.4f %.4f 0 %.6f 0</pose><link name="l">'
        '<collision name="c"><geometry><box><size>%s</size></box></geometry><surface><friction><ode><mu>%s</mu><mu2>%s</mu2></ode></friction></surface></collision>'
        '<visual name="v"><geometry><box><size>%s</size></box></geometry><material><diffuse>%s</diffuse></material></visual>'
        '</link></model>' % (name, cx, cy, cz, pitch, size, mu, mu, size, colour))


def ramp_model(name, x0, z0, x1, z1, yc, width=WIDTH):
    """A slab whose TOP surface runs from (x0, z0) to (x1, z1) (no lip at either end). Gazebo pitch is about +y, so pitch = -slope angle."""
    a = math.atan2(z1 - z0, x1 - x0)
    L = math.hypot(x1 - x0, z1 - z0)
    mx, mz = (x0 + x1) / 2, (z0 + z1) / 2
    cx, cz = mx + THICK / 2 * math.sin(a), mz - THICK / 2 * math.cos(a)
    return box_model(name, cx, yc, cz, L, width, THICK, pitch=-a)


def sweep_models(deg, k, h=SWEEP_H):
    """Ramp up (0 -> xr), plateau, ramp down; x measured from the foot of the up ramp. Returns (models, info)."""
    yc = lane_y(k)
    xr = h / math.tan(math.radians(deg))
    x2, x3 = xr + PLATEAU_LEN, 2 * xr + PLATEAU_LEN
    tag = 'ramp%d' % deg
    models = [ramp_model('s10_%s_up' % tag, 0.0, 0.0, xr, h, yc),
              box_model('s10_%s_plateau' % tag, xr + PLATEAU_LEN / 2, yc, h / 2, PLATEAU_LEN + 0.02, WIDTH, h),
              ramp_model('s10_%s_down' % tag, x2, h, x3, 0.0, yc)]
    info = dict(kind='sweep', deg=deg, yc=yc, xr=xr, x_top=x2, x_end=x3, height=h, start=(-2.0, yc, 0.0, 0.15),
                goal=(x3 + 1.5, yc), zone=[0.0, yc - 0.7, x3, yc + 0.7], walls=[], roof=None)
    return models, info


def underpass_models(clearance, k, deg=UNDERPASS_DEG, depth=UNDER_DEPTH, flat=UNDER_FLAT):
    """Entry platform, ramp down, flat channel under a horizontal roof, ramp up, exit platform. Side walls are 1.0 m thick blocks of the
    platform height, split into 1 m pieces named underpass_wall_* (those are the contact obstacles of common.clearance)."""
    yc = lane_y(k)
    run = depth / math.tan(math.radians(deg))
    xf0, xf1, xe = run, run + flat, 2 * run + flat
    tag = 'under%d' % round(clearance * 100)
    half = WIDTH / 2
    models = [box_model('s10_%s_entry' % tag, -1.5, yc, depth / 2, 3.0, 4.0, depth),
              ramp_model('s10_%s_down' % tag, 0.0, depth, run, 0.0, yc),
              ramp_model('s10_%s_up' % tag, xf1, 0.0, xe, depth, yc),
              box_model('s10_%s_exit' % tag, xe + 1.5, yc, depth / 2, 3.02, 4.0, depth),
              box_model('s10_%s_roof' % tag, (xf0 + xf1) / 2, yc, clearance + 0.075, flat, 2 * half + 2.0, 0.15, colour='0.6 0.6 0.65 1')]
    walls, n = [], int(math.ceil(xe / 1.0))
    for i in range(n):
        x0, x1 = xe * i / n, xe * (i + 1) / n
        for side, sgn in (('L', 1), ('R', -1)):
            cy = yc + sgn * (half + 0.5)
            models.append(box_model('underpass_wall_%s_%s_%d' % (tag, side, i), (x0 + x1) / 2, cy, depth / 2, x1 - x0, 1.0, depth, colour='0.4 0.4 0.45 1'))
            walls.append(dict(x=(x0 + x1) / 2, y=cy, hx=(x1 - x0) / 2, hy=0.5))
    info = dict(kind='underpass', deg=deg, yc=yc, xr=run, x_top=xe, x_end=xe, height=depth, clearance=clearance,
                start=(-2.0, yc, 0.0, depth + 0.15), goal=(xe + 2.0, yc), zone=[0.0, yc - half + 0.01, xe, yc + half - 0.01],
                roof=dict(x0=xf0, x1=xf1, y0=yc - half - 1.0, y1=yc + half + 1.0, z0=clearance), walls=walls, flat=(xf0, xf1))
    return models, info


def case_list():
    """[(name, spec)] in run order."""
    cases = [('ramp %d deg' % a, dict(kind='sweep', deg=a)) for a in ANGLES]
    cases += [('underpass roof %.2f m' % c, dict(kind='underpass', clearance=c)) for c in ROOFS]
    return cases


def build_world(only=None, out_dir=None):
    """Write the world SDF. Returns (path, [(name, info)])."""
    tree = ET.parse(ARENA); world = tree.getroot().find('world')
    for m in list(world.findall('model')):
        if m.get('name') != 'ground_plane':
            world.remove(m)
    for size in world.iter('size'):
        if (size.text or '').split() == ['60', '40']:
            size.text = '200 200'
    infos = []
    for k, (name, spec) in enumerate(case_list()):
        if only and not any(o in name for o in only):
            continue
        models, info = sweep_models(spec['deg'], k) if spec['kind'] == 'sweep' else underpass_models(spec['clearance'], k)
        for m in models:
            world.append(m)
        info['name'] = name
        infos.append((name, info))
    out_dir = out_dir or tempfile.mkdtemp(prefix='world_', dir=_ensure('/tmp/claude-1000/s10'))
    path = os.path.join(out_dir, 's10_world.sdf')
    tree.write(path)
    return path, infos


def _ensure(d):
    os.makedirs(d, exist_ok=True)
    return d


# ---------------------------------------------------------------------------------------------------------------- analysis (pure)
def up_z(roll, pitch):
    return math.cos(roll) * math.cos(pitch)


def corner_z_xy(s, z_top, lx, ly):
    """World (x, y, z) of a body point (lx, ly, z_top above the model origin) from a trace sample with yaw/pitch/roll (R = Rz Ry Rx)."""
    cr, sr, cp, sp, cy, sy = math.cos(s['roll']), math.sin(s['roll']), math.cos(s['pitch']), math.sin(s['pitch']), math.cos(s['yaw']), math.sin(s['yaw'])
    bx = cp * lx + sp * sr * ly + sp * cr * z_top
    by = cr * ly - sr * z_top
    bz = -sp * lx + cp * sr * ly + cp * cr * z_top
    return s['x'] + cy * bx - sy * by, s['y'] + sy * bx + cy * by, s['z'] + bz


def roof_gap(trace, roof, z_flat, hx=_G['footprint_length'] / 2.0, hy=_G['footprint_width'] / 2.0, stowed=STOWED_H):
    """Smallest vertical gap (m) between the four top corners of the stowed rover and the roof underside while a corner is under the roof. None = never under it."""
    z_top = stowed - z_flat
    best = None
    for s in trace:
        for lx in (-hx, hx):
            for ly in (-hy, hy):
                x, y, z = corner_z_xy(s, z_top, lx, ly)
                if roof['x0'] <= x <= roof['x1'] and roof['y0'] <= y <= roof['y1']:
                    g = roof['z0'] - z
                    if best is None or g < best:
                        best = g
    return best


def forward_speeds(trace, window=0.5):
    """[(index, v_forward)] with v = displacement over `window` s projected on the heading."""
    out, j = [], 0
    for i, s in enumerate(trace):
        while j < i and s['t'] - trace[j]['t'] > window:
            j += 1
        dt = s['t'] - trace[j]['t']
        if dt >= window * 0.8:
            q = trace[j]
            out.append((i, ((s['x'] - q['x']) * math.cos(s['yaw']) + (s['y'] - q['y']) * math.sin(s['yaw'])) / dt))
    return out


def analyse(trace, info, cmd_log, z_flat):
    """Metrics of one case from the ground-truth trace (dicts t,x,y,yaw,z,roll,pitch,clr,who)."""
    r = dict(samples=len(trace))
    if not trace:
        return dict(r, flipped=False, error='no ground truth')
    x_lo, x_hi = -0.1, info['xr'] + 0.3
    r['flipped'] = any(up_z(s['roll'], s['pitch']) < FLIP_UPZ for s in trace)
    r['max_abs_roll_deg'] = math.degrees(max(abs(s['roll']) for s in trace))
    r['max_abs_pitch_deg'] = math.degrees(max(abs(s['pitch']) for s in trace))
    r['time_s'] = trace[-1]['t']
    r['final'] = (trace[-1]['x'], trace[-1]['y'], trace[-1]['yaw'])
    gx, gy = info['goal']
    r['final_err'] = math.hypot(gx - trace[-1]['x'], gy - trace[-1]['y'])
    r['max_x'] = max(s['x'] for s in trace)
    # forward speed while the rover centre is on the up ramp
    ramp_v = [v for i, v in forward_speeds(trace) if x_lo <= trace[i]['x'] <= x_hi]
    r['min_fwd_speed_ramp'] = min(ramp_v) if ramp_v else None
    r['mean_fwd_speed_ramp'] = sum(ramp_v) / len(ramp_v) if ramp_v else None
    r['reached_ramp'] = any(s['x'] >= 0.0 for s in trace)
    # slid back: backwards travel from the running maximum x while still on the up ramp
    cm, back = -1e9, 0.0
    for s in trace:
        cm = max(cm, s['x'])
        if 0.0 < cm <= x_hi and cm - s['x'] > back:
            back = cm - s['x']
    r['max_slide_back_m'] = back
    r['slid_back'] = back > 0.15
    t_on = [s['t'] for s in trace if x_lo <= s['x'] <= x_hi]
    cmds = [v for t, v, w in cmd_log if t_on and t_on[0] <= t <= t_on[-1] + 0.5]
    r['cmd_v_ramp_mean'] = sum(cmds) / len(cmds) if cmds else None
    r['cmd_v_ramp_zero_frac'] = sum(1 for c in cmds if abs(c) < 0.02) / len(cmds) if cmds else None
    if info['kind'] == 'underpass':
        wall = [s['clr'] for s in trace]
        r['min_wall_clearance'] = min(wall)
        r['wall_contact'] = min(wall) < CONTACT_CLR
        g = roof_gap(trace, info['roof'], z_flat)
        r['min_roof_gap_m'] = g
        r['roof_contact'] = g is not None and g < 0.02
    return r


def stall_hint(r, info, reached):
    """One plain-words guess from the logged numbers. NOT a measured cause."""
    if reached:
        return 'reached'
    if r.get('flipped'):
        return 'flip: body up-vector beyond %.0f deg' % math.degrees(math.acos(FLIP_UPZ))
    xr = info['xr']
    cmd, zero = r.get('cmd_v_ramp_mean'), r.get('cmd_v_ramp_zero_frac')
    c = None if cmd is None else round(cmd, 2)
    if not r.get('reached_ramp'):
        return 'never reached the ramp foot (max x %.2f): planner or approach' % r['max_x']
    if r.get('slid_back'):
        return 'slid back %.2f m on the up ramp while commanded %s m/s: wheel slip / traction' % (r['max_slide_back_m'], c)
    pe = r.get('pose_est_err_end_m')
    if pe is not None and pe > 1.0 and r['max_x'] < info['x_top']:
        return ('stalled on the up ramp at x=%.2f of %.2f; the /pose estimate is %.1f m away from ground truth (wheels turned, the body did not move; '
                'cmd was zero %.0f%% of the time because the estimate said the goal was near): wheel slip, traction limit tan(slope)=%.2f vs mu=%.2f'
                % (r['max_x'], xr, pe, 100 * (zero or 0), math.tan(math.radians(info['deg'])), MU))
    if zero is not None and zero > 0.5:
        return 'planner command was zero %.0f%% of the time on the ramp: planner stops the rover' % (100 * zero)
    if r['max_x'] < xr - 0.3:
        return 'stalled on the up ramp at x=%.2f of %.2f with cmd %s m/s: wheel slip or traction limit' % (r['max_x'], xr, c)
    if r['max_x'] < info['x_top'] + 0.3:
        return 'stalled at the crest (max x %.2f, ramp top %.2f) with cmd %s m/s: belly hang / pitch-over at the knee, or traction' % (r['max_x'], xr, c)
    return 'past the structure but not at the goal (final error %.2f m): pose estimate error or timeout' % r['final_err']


# ---------------------------------------------------------------------------------------------------------------- run
def main():
    only = sys.argv[1:]
    import time
    import rclpy
    from geometry_msgs.msg import Twist
    from harness import Sim, write_result
    from common import Rc
    res_dir = os.environ['ROBUST_RESULTS']
    log_dir = os.environ.get('S10_LOGS') or os.path.join(res_dir, 'logs')
    os.makedirs(log_dir, exist_ok=True)
    path, infos = build_world(only)
    if not infos:
        print('no case matches', only); return
    print('world:', path, flush=True)
    zones = ','.join('%.3f' % v for _, i in infos for v in i['zone'])
    sim = Sim(stack=True, log_dir=log_dir, world_file=path, node_params={'local_planner_node': ['traversable_zones:=[%s]' % zones]})
    rclpy.init(); out = []
    try:
        sim.start(); time.sleep(4); n = Rc(sim.gt, world=path); n.spin_for(4)
        z_flat = n.rover()[2]
        print('z_flat (model origin on flat ground) = %.3f m' % z_flat, flush=True)
        cmd_log = []
        n.create_subscription(Twist, '/cmd_vel', lambda m: cmd_log.append((n.sim_now(), m.linear.x, m.angular.z)), 10)
        for name, info in infos:
            sx, sy, syaw, sz = info['start']; gx, gy = info['goal']
            print('CASE_START %s %.3f' % (name, time.time()), flush=True)
            n.teleport(sx, sy, syaw, z=sz); n.wait_sim(1.5)
            cmd_log.clear()
            t_start = n.sim_now()
            timeout = float(os.environ.get('S10_TIMEOUT_S', 200 if info['kind'] == 'underpass' else 120))
            m = n.drive_to(gx, gy, timeout_s=timeout, tol=GOAL_TOL, line_from=(sx, sy))
            n.wait_sim(1.0)
            tr = n.last_trace
            cl = [(t - t_start, v, w) for t, v, w in cmd_log]
            a = analyse(tr, info, cl, z_flat)
            e = n.est.pose.position if n.est else None
            a['pose_est_err_end_m'] = math.hypot(e.x - tr[-1]['x'], e.y - tr[-1]['y']) if (e and tr) else None
            reached = bool(m.get('reached'))
            ok = reached and not a.get('flipped')
            if info['kind'] == 'underpass':
                ok = ok and not a.get('wall_contact') and not a.get('roof_contact')
            a.update(case=name, kind=info['kind'], deg=info['deg'], reached=reached, passed=bool(ok), hint=stall_hint(a, info, reached),
                     max_z=m.get('max_z'), trace=[dict(t=round(s['t'], 2), x=round(s['x'], 3), y=round(s['y'], 3), z=round(s['z'], 3), yaw=round(s['yaw'], 3),
                                                      roll=round(s['roll'], 3), pitch=round(s['pitch'], 3)) for s in tr[::10]])
            if info['kind'] == 'underpass':
                a['roof_clearance_m'] = info['clearance']
            out.append(a)
            f = lambda v, p=2: 'None' if v is None else ('%.*f' % (p, v))
            print('[%s] %s: reached=%s err=%s roll=%s pitch=%s t=%ss minv=%s slid_back=%s(%s m) flipped=%s%s | %s' % (
                'PASS' if ok else 'FAIL', name, reached, f(a.get('final_err')), f(a.get('max_abs_roll_deg'), 1), f(a.get('max_abs_pitch_deg'), 1), f(a.get('time_s'), 0),
                f(a.get('min_fwd_speed_ramp')), a.get('slid_back'), f(a.get('max_slide_back_m')), a.get('flipped'),
                (' wall_clr=%s roof_gap=%s' % (f(a.get('min_wall_clearance')), f(a.get('min_roof_gap_m')))) if info['kind'] == 'underpass' else '', a['hint']), flush=True)
            write_result(os.path.join(res_dir, 's10_ramp_sweep.json'), out)      # keep partial results if a later case hangs
        n.destroy_node()
    finally:
        rclpy.shutdown(); sim.stop()
    write_result(os.path.join(res_dir, 's10_ramp_sweep.json'), out)
    best = [r['deg'] for r in out if r['kind'] == 'sweep' and r['passed']]
    print('S10 sweep: passed angles %s; highest passing angle: %s deg' % (best, max(best) if best else None))
    for r in out:
        if r['kind'] == 'underpass':
            print('S10 underpass roof %.2f m: %s' % (r['roof_clearance_m'], 'PASS' if r['passed'] else 'FAIL'))
    print('S10: %d/%d passed' % (sum(r['passed'] for r in out), len(out)))


if __name__ == '__main__':
    main()
