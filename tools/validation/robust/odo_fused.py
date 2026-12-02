#!/usr/bin/env python3
"""Encoder-less odometry check: /pose vs Gazebo ground truth over open-loop legs, for each speed source.

Runs in a STRIPPED world (ground plane only; the full arena has cone_1 at (3.2, -0.35), right on the +x line) so nothing is hit,
plus a generated 12 deg ramp (4 m slope + plateau) at y = -4.
Configs: encoders (baseline) | fused (motor model + camera ground speed + stand-still) | model (fused with the camera node off),
each on the flat-colour floor, plus *_tex = the same on a textured floor (noise albedo, ~2.5 cm grain; the ramp is textured too)
so the camera method has features to track.
The simulated motor plant is the relay of simulated_esp32_bridge (IGVC_SIM_PLANT_RELAY=1): the Gazebo drive gets /cmd_vel scaled
by battery_voltage / 12 V and by (1 - plant_slip), so battery sag and wheel slip are real plant effects, not just sensor changes.
Cases (phase 0 of docs/PLAN_NEXT_PHASE.md):
  flat   : straight 0.3 and 0.6 m/s, arc, S-curve, stop-go                        limit 3 % of the truth path
  special: 12 deg ramp with pitch correction on / off, slick (30 % wheel slip on 3 m), battery sag 12.0 -> 10.8 V,
           5 s camera dropout                                                          limit 5 %
Every case also: mean |v_est - v_true| <= 0.05 m/s while moving, and the estimated speed reaches 0 within 0.5 s of each stop
command (v_est = /odometry/filtered_own twist, v_true = ground-truth displacement along the heading, centred 0.2 s window).
Error = |pose - truth| at the end (truth = Gazebo dynamic_pose), also as % of the truth path length (horizontal).
Env: IGVC_TEST_DOMAIN / IGVC_GZ_PARTITION (harness), ODO_LOGS=<dir>, ODO_CASES=<comma list of case-name substrings>,
argv = config names to run (default all).
"""
import bisect, math, os, re, sys, time
import xml.etree.ElementTree as ET
sys.path.insert(0, os.path.dirname(__file__))
import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Vector3Stamped
from igvc_msgs.msg import SlipRatio
from harness import Sim, write_result
from common import Rc

ARENA = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'src', 'igvc_simulation', 'worlds', 'igvc_arena.sdf')
TEX_DIR = os.path.join(os.path.dirname(os.path.abspath(ARENA)), '..', 'textures')
TEX_PNG = os.path.join(TEX_DIR, '_tmp_odo_floor.png')
RAMP_PNG = os.path.join(TEX_DIR, '_tmp_odo_ramp_%d.png' % os.getpid())
FLAT_PCT, SPECIAL_PCT, SPEED_ERR, STOP_S = 3.0, 5.0, 0.05, 0.5
RAMP_DEG, RAMP_X0, RAMP_Y, RAMP_L, RAMP_W = 12.0, 1.5, -4.0, 4.0, 2.0
CONFIGS = {
    'encoders':  dict(params={'pose_estimator_node': ['speed_source:=encoders']}, vo=False, tex=False),
    'fused':     dict(params={'pose_estimator_node': ['speed_source:=fused']}, vo=True, tex=False),
    'model':     dict(params={'pose_estimator_node': ['speed_source:=fused']}, vo=False, tex=False),
    'fused_tex': dict(params={'pose_estimator_node': ['speed_source:=fused']}, vo=True, tex=True),
    'model_tex': dict(params={'pose_estimator_node': ['speed_source:=fused']}, vo=False, tex=True),
    # encoders + the simulated flow sensor on: the stall guard has evidence (checks it never stalls a moving rover)
    'encoders_flow': dict(params={'pose_estimator_node': ['speed_source:=encoders']}, vo=False, tex=False, flow=True),
    # flow = no encoders: simulated downward flow sensor (sim_flow_sensor_node, IGVC_SIM_FLOW=1) + IMU + motor model
    'flow':      dict(params={'pose_estimator_node': ['speed_source:=flow'] + (['flow_scale_init:=' + os.environ['FLOW_SCALE_INIT']] if os.environ.get('FLOW_SCALE_INIT') else [])},
                      vo=False, tex=False, flow=True),    # FLOW_SCALE_INIT=<value from flow_calib.py> starts the filter at the calibrated scale
}


def _noise_png(path, h, w, seed):
    """Spatially correlated noise, ~2.5 cm grain at 1 cm/pixel: plenty of features, no parallel stripes."""
    import cv2, numpy as np
    rng = np.random.default_rng(seed)
    img = rng.standard_normal((h, w)).astype('float32')
    img = cv2.GaussianBlur(img, (0, 0), 2.5)
    img = (img - img.min()) / (img.max() - img.min())
    img = (60 + 160 * img).astype('uint8')
    os.makedirs(os.path.dirname(path), exist_ok=True)
    cv2.imwrite(path, img)
    return os.path.abspath(path)


def make_texture():
    return _noise_png(TEX_PNG, 1200, 2400, 7)


def _material(png):
    if png is None:
        return '<material><diffuse>0.55 0.55 0.55 1</diffuse></material>'
    return '<material><diffuse>1 1 1 1</diffuse><pbr><metal><albedo_map>file://%s</albedo_map></metal></pbr></material>' % png


def _ramp_models(png):
    """12 deg slope (top surface meets the ground at x = RAMP_X0) followed by a 4 m plateau, both RAMP_W wide at y = RAMP_Y."""
    th = math.radians(RAMP_DEG); T = 0.2; L = RAMP_L
    cx = RAMP_X0 + L / 2 * math.cos(th) + T / 2 * math.sin(th)
    cz = L / 2 * math.sin(th) - T / 2 * math.cos(th)
    h = L * math.sin(th); xt = RAMP_X0 + L * math.cos(th)
    out = []
    for name, pose, size in (('odo_ramp', f'{cx:.4f} {RAMP_Y} {cz:.4f} 0 {-th:.5f} 0', f'{L} {RAMP_W} {T}'),
                             ('odo_plateau', f'{xt + 2.0:.4f} {RAMP_Y} {h / 2:.4f} 0 0 0', f'4 {RAMP_W} {h:.4f}')):
        geo = f'<geometry><box><size>{size}</size></box></geometry>'
        out.append(ET.fromstring(
            f'<model name="{name}"><static>true</static><pose>{pose}</pose><link name="l">'
            f'<collision name="c">{geo}</collision><visual name="v">{geo}{_material(png)}</visual></link></model>'))
    return out


def make_world(tex, tag):
    tree = ET.parse(ARENA); world = tree.getroot().find('world')
    for m in list(world.findall('model')):
        if m.get('name') != 'ground_plane':
            world.remove(m)
    for pl in list(world.findall('plugin')):
        if 'trajectory-follower' in pl.get('filename', ''):
            world.remove(pl)
    if tex:
        png = make_texture()
        world.append(ET.fromstring(
            '<model name="odo_floor"><static>true</static><pose>4 0 0.002 0 0 0</pose><link name="l"><visual name="v">'
            '<geometry><box><size>24 12 0.004</size></box></geometry>%s</visual></link></model>' % _material(png)))
    for m in _ramp_models(_noise_png(RAMP_PNG, 200, 400, 11) if tex else None):
        world.append(m)
    path = os.path.join(os.path.dirname(os.path.abspath(ARENA)), '_variant_odo_%s_%d.sdf' % (re.sub(r'\W+', '_', tag), os.getpid()))
    tree.write(path)
    return path


# name, start (x, y, yaw), [(v, w, sim_seconds)], options
CASES = [
    ('straight slow 0.3 m/s', (0.0, 0.0, 0.0), [(0.30, 0.0, 30.0)], {}),
    ('straight fast 0.6 m/s', (0.0, 0.0, 0.0), [(0.60, 0.0, 16.0)], {}),
    ('arc 0.4 m/s w=0.4',     (0.0, 0.0, 0.0), [(0.40, 0.4, 14.0)], {}),
    ('S-curve',               (0.0, 0.0, 0.0), [(0.40, 0.5, 8.0), (0.40, -0.5, 8.0)], {}),
    ('stop-go',               (0.0, 0.0, 0.0), [(0.5, 0.0, 6.0), (0.0, 0.0, 3.0), (0.5, 0.0, 6.0)], {}),
    ('ramp 12 deg, pitch correction on',  (0.0, RAMP_Y, 0.0), [(0.40, 0.0, 18.0)], dict(special=True, pitch=True)),
    ('ramp 12 deg, pitch correction off', (0.0, RAMP_Y, 0.0), [(0.40, 0.0, 18.0)], dict(special=True, pitch=False)),
    ('slick 30 % slip x 2.5-5.5 m',       (0.0, 4.0, 0.0), [(0.40, 0.0, 20.0)], dict(special=True, slip=(2.5, 5.5, 0.30))),
    ('battery sag 12.0 -> 10.8 V',        (0.0, 0.0, 0.0), [(0.40, 0.0, 25.0)], dict(special=True, sag=(12.0, 10.8, 15.0))),
    ('camera dropout 5 s',                (0.0, 0.0, 0.0), [(0.50, 0.0, 16.0)], dict(special=True, dropout=(5.0, 10.0))),
]


class Params:
    """Run-time parameter changes on the nodes under test (synchronous, bounded wait)."""
    def __init__(self, node):
        self.node, self.clients = node, {}

    def set(self, target, name, value):
        c = self.clients.get(target)
        if c is None:
            c = self.clients[target] = AsyncParameterClient(self.node, target)
            c.wait_for_services(timeout_sec=5.0)
        fut = c.set_parameters([Parameter(name, value=value)])
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 3.0:
            rclpy.spin_once(self.node, timeout_sec=0.02)
        ok = fut.done() and fut.result() is not None and all(r.successful for r in fut.result().results)
        if not ok:
            print(f'  WARNING: could not set {target}.{name} = {value}', flush=True)
        return ok


def _speed_metrics(truth, odo, moving_windows, stop_times):
    """truth: [(t, x, y, yaw)], odo: [(t, v_est)]. Returns (mean |v_est - v_true| while moving, worst stop latency)."""
    tt = [p[0] for p in truth]; ot = [o[0] for o in odo]
    errs = []
    for a, b in moving_windows:
        t = a + 0.5
        while t < b - 0.1:
            i0, i1 = bisect.bisect_left(tt, t - 0.1), bisect.bisect_left(tt, t + 0.1)
            if i1 < len(tt) and i0 < i1 and ot:
                p0, p1 = truth[i0], truth[i1]
                if p1[0] - p0[0] > 0.05:
                    th = 0.5 * (p0[3] + p1[3])
                    vt = ((p1[1] - p0[1]) * math.cos(th) + (p1[2] - p0[2]) * math.sin(th)) / (p1[0] - p0[0])
                    j = min(len(ot) - 1, bisect.bisect_left(ot, t))
                    if abs(ot[j] - t) < 0.1:
                        errs.append(abs(odo[j][1] - vt))
            t += 0.1
    lat = []
    for ts in stop_times:
        j = bisect.bisect_left(ot, ts)
        hit = next((o[0] for o in odo[j:] if abs(o[1]) < 0.01), None)
        lat.append((hit - ts) if hit is not None else float('inf'))
    return (sum(errs) / len(errs) if errs else float('nan')), (max(lat) if lat else 0.0)


def _v_true(truth, tt, t):
    i0, i1 = bisect.bisect_left(tt, t - 0.1), bisect.bisect_left(tt, t + 0.1)
    if i1 >= len(tt) or i0 >= i1:
        return None
    p0, p1 = truth[i0], truth[i1]
    if p1[0] - p0[0] < 0.05:
        return None
    th = 0.5 * (p0[3] + p1[3])
    return ((p1[1] - p0[1]) * math.cos(th) + (p1[2] - p0[2]) * math.sin(th)) / (p1[0] - p0[0])


def _diagnostics(truth, odo, vos, slips, nominal, moving, opt):
    """Camera ratio vs truth (steady part of each moving leg), effective speed scale v_est / v_nominal, slip detector output."""
    tt = [p[0] for p in truth]
    steady = [(a + 1.5, b - 0.3) for a, b in moving]
    in_steady = lambda t: any(a <= t <= b for a, b in steady)
    cam = []; n_steady = 0
    for ts, vx, q in vos:
        if not in_steady(ts):
            continue
        n_steady += 1
        vt = _v_true(truth, tt, ts)
        if q >= 0.3 and vt is not None and abs(vt) > 0.05:
            cam.append(vx / vt)
    cam.sort()
    nt = [x[0] for x in nominal]
    sc = []
    for t, v in odo:
        if in_steady(t) and nominal:
            j = min(len(nt) - 1, bisect.bisect_left(nt, t))
            if abs(nominal[j][1]) > 0.05:
                sc.append(v / nominal[j][1])
    d = dict(cam_ratio_median=cam[len(cam) // 2] if cam else None, cam_accepted=len(cam), cam_steady_samples=n_steady,
             est_scale_mean=(sum(sc) / len(sc)) if sc else None)
    txt = (f"camera/truth median {d['cam_ratio_median']:.3f} ({len(cam)}/{n_steady} steady samples q>=0.3)" if cam else 'camera: no usable samples')
    txt += f"; v_est/v_nominal {d['est_scale_mean']:.3f}" if sc else ''
    if slips:
        if 'slip' in opt:
            x0, x1, _ = opt['slip']
            ins = [s for s in slips if s[3] and x0 + 0.5 <= s[3][0] <= x1]
            outs = [s for s in slips if s[3] and (s[3][0] < x0 - 0.5 or s[3][0] > x1 + 1.5) and in_steady(s[0])]
        else:
            ins, outs = [], [s for s in slips if in_steady(s[0])]
        frac = lambda L: (sum(1 for s in L if s[2]) / len(L)) if L else float('nan')
        d.update(slip_ratio_zone=(sum(s[1] for s in ins) / len(ins)) if ins else None, traction_loss_zone=frac(ins) if ins else None,
                 slip_ratio_outside=(sum(s[1] for s in outs) / len(outs)) if outs else None, traction_loss_outside=frac(outs) if outs else None)
        if ins:
            txt += f"; /slip_ratio in slip zone {d['slip_ratio_zone']:.2f} (traction_loss {100 * frac(ins):.0f} %)"
        if outs:
            txt += f", elsewhere {d['slip_ratio_outside']:.2f} (traction_loss {100 * frac(outs):.0f} %)"
    d['text'] = txt
    return d


def run_config(cfg, name, log_dir, only_cases):
    world = make_world(cfg['tex'], name)
    sim = Sim(stack=True, skip=('local_planner_node',), log_dir=log_dir, node_params=cfg['params'], world_file=world,
              extra_env=dict({'IGVC_SIM_PLANT_RELAY': '1'}, **({'IGVC_SIM_FLOW': '1'} if cfg.get('flow') else {})),
              extra_nodes=[('igvc_perception', 'visual_odometry_node'), ('igvc_localization', 'slip_detector_node')] if cfg['vo'] else [])
    out = []
    try:
        rclpy.init()
        sim.start(); time.sleep(4)
        n = Rc(sim.gt); n.spin_for(2)
        odo = []
        n.create_subscription(Odometry, '/odometry/filtered_own', lambda m: odo.append((n.sim_now(), m.twist.twist.linear.x)), 10)
        vos, slips = [], []
        n.create_subscription(Vector3Stamped, '/vo_speed', lambda m: vos.append(
            (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.vector.x, m.vector.z)), 10)
        n.create_subscription(SlipRatio, '/slip_ratio', lambda m: slips.append((n.sim_now(), m.ratio, m.traction_loss, n.rover())), 10)
        par = Params(n)
        for cname, start, legs, opt in CASES:
            if only_cases and not any(s.strip() and s.strip() in cname for s in only_cases):
                continue
            special = bool(opt.get('special'))
            limit = SPECIAL_PCT if special else FLAT_PCT
            if 'pitch' in opt:
                par.set('pose_estimator_node', 'pitch_correction', bool(opt['pitch']))
            n.teleport(*start); n.wait_sim(2.0)
            p0 = n.rover(); e0 = n.est
            if p0 is None or e0 is None:
                out.append(dict(config=name, case=cname, error='no data'))
                print(f'[{name}] {cname}: NO DATA (truth={p0 is not None}, pose={e0 is not None})', flush=True); continue
            path = 0.0; last = (p0[0], p0[1]); truth = []; odo.clear(); vos.clear(); slips.clear(); nominal = []
            moving, stops = [], []
            slip_on = False; t_case = n.sim_now(); vo_off = False; last_batt = None
            for v, w, secs in legs:
                t0 = n.sim_now(); w0 = time.time(); cmd = Twist(); cmd.linear.x = v; cmd.angular.z = w
                while n.sim_now() - t0 < secs and time.time() - w0 < secs * 6 + 10:
                    n.cmd_pub.publish(cmd); rclpy.spin_once(n, timeout_sec=0.04)
                    p = n.rover(); now = n.sim_now()
                    if p:
                        path += math.hypot(p[0] - last[0], p[1] - last[1]); last = (p[0], p[1])
                        truth.append((now, p[0], p[1], p[3]))
                        if 'slip' in opt:
                            inside = opt['slip'][0] <= p[0] <= opt['slip'][1]
                            if inside != slip_on:
                                slip_on = inside; par.set('simulated_esp32_bridge', 'plant_slip', opt['slip'][2] if inside else 0.0)
                    nominal.append((now, v * (last_batt if last_batt else 12.0) / 12.0))
                    if 'sag' in opt:
                        v0, v1, ramp_s = opt['sag']
                        volts = round(v0 + (v1 - v0) * min(1.0, (now - t_case) / ramp_s), 2)
                        if last_batt is None or abs(volts - last_batt) >= 0.05:
                            last_batt = volts; par.set('simulated_esp32_bridge', 'battery_voltage', float(volts))
                    if 'dropout' in opt and cfg['vo']:
                        want_off = opt['dropout'][0] <= now - t_case < opt['dropout'][1]
                        if want_off != vo_off:
                            vo_off = want_off; par.set('visual_odometry_node', 'enabled', not want_off)
                if abs(v) > 1e-3:
                    moving.append((t0, n.sim_now()))
                else:
                    stops.append(t0)
            t_stop = n.sim_now(); stops.append(t_stop)
            n.cmd_pub.publish(Twist())
            t_w, w_w = n.sim_now(), time.time()
            while n.sim_now() - t_w < 2.0 and time.time() - w_w < 30:
                rclpy.spin_once(n, timeout_sec=0.02)
                p = n.rover()
                if p: truth.append((n.sim_now(), p[0], p[1], p[3]))
            # restore the run-time knobs
            if slip_on: par.set('simulated_esp32_bridge', 'plant_slip', 0.0)
            if 'sag' in opt: par.set('simulated_esp32_bridge', 'battery_voltage', 12.0)
            if vo_off: par.set('visual_odometry_node', 'enabled', True)
            if 'pitch' in opt and not opt['pitch']: par.set('pose_estimator_node', 'pitch_correction', True)
            p1, e1 = n.rover(), n.est
            gx, gy = p1[0] - p0[0], p1[1] - p0[1]
            ex, ey = e1.pose.position.x - e0.pose.position.x, e1.pose.position.y - e0.pose.position.y
            err = math.hypot(ex - gx, ey - gy)
            pct = 100.0 * err / max(path, 1e-6)
            verr, stop_lat = _speed_metrics(truth, list(odo), moving, stops)
            diag = _diagnostics(truth, list(odo), list(vos), list(slips), nominal, moving, opt)
            ok_d, ok_v, ok_s = pct <= limit, verr <= SPEED_ERR, stop_lat <= STOP_S
            passed = bool(ok_d and ok_v and ok_s)
            out.append(dict(config=name, case=cname, special=special, truth_path_m=path, end_error_m=err, error_pct=pct, limit_pct=limit,
                            mean_speed_error=verr, stop_latency_s=stop_lat, passed=passed,
                            passed_distance=bool(ok_d), passed_speed=bool(ok_v), passed_stop=bool(ok_s)))
            print(f"[{name}] {'PASS' if passed else 'FAIL'} {cname}: path={path:.2f} m end_error={err:.3f} m ({pct:.1f}%, limit {limit}%)"
                  f"  mean|dv|={verr:.3f} m/s{'' if ok_v else ' (>' + str(SPEED_ERR) + ')'}  stop->0 {stop_lat:.2f} s"
                  f"{'' if ok_s else ' (>' + str(STOP_S) + ')'}", flush=True)
            print(f"      diag: {diag['text']}", flush=True)
            out[-1].update({k: v for k, v in diag.items() if k != 'text'})
        n.destroy_node()
    finally:
        try: rclpy.shutdown()
        except Exception: pass
        sim.stop()
        for f in (world, RAMP_PNG):
            try: os.remove(f)
            except OSError: pass
    return out


def main():
    only = sys.argv[1:] or list(CONFIGS)
    only_cases = [c for c in os.environ.get('ODO_CASES', '').split(',') if c.strip()]
    res = []
    for name in only:
        res += run_config(CONFIGS[name], name, os.environ.get('ODO_LOGS'), only_cases)
    write_result(os.path.join(os.environ.get('ROBUST_RESULTS', os.path.join(os.path.dirname(__file__), 'results')), 'odo_fused.json'), res)
    for name in only:
        rr = [r for r in res if r.get('config') == name and 'passed' in r]
        fl = [r for r in rr if not r['special']]; sp = [r for r in rr if r['special']]
        print(f"ODO {name}: flat {sum(r['passed'] for r in fl)}/{len(fl)} (<= {FLAT_PCT}%), special {sum(r['passed'] for r in sp)}/{len(sp)} "
              f"(<= {SPECIAL_PCT}%)  mean error flat {sum(r['error_pct'] for r in fl) / max(len(fl), 1):.2f}%", flush=True)


if __name__ == '__main__':
    main()
