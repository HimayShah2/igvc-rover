#!/usr/bin/env python3
"""Block 1 closed-loop sign / signal run in Gazebo (2026-12-23). World and route: tools/sim/gen_block1_world.py.

Usage: block1_signs_sim.py OUT_DIR [day|dim|warm] [TIMEOUT_S]
Full stack (camera_node, lidar_obstacle_node, local_planner_node, task_state_machine_node, ...) with the GUI (IGVC_SIM_GUI=1 by default).
The signal is RED from the start; once the rover has stood at the signal for HOLD_CHECK_S it is switched to GREEN.
Judged from Gazebo ground truth, the state machine log and a recorder on /qr_detection:
  stop_halt     the rover stood still (< 0.03 m/s for >= 3 s) between 0.8 and 2.2 m before the STOP pole
  red_hold      the rover stood still before the signal pole (0.6 .. 3.0 m) until GREEN was set
  green_resume  the rover moved on within 6 s of GREEN and reached x >= 26
  no_confusion  no TRAFFIC_LIGHT_* tag read while the rover was in the STOP sign stretch, no STOP_SIGN tag in the signal stretch
Screenshots of the Gazebo GUI (camera behind the rover) every SHOT_S s and at each event, into OUT_DIR/shots."""
import json, math, os, subprocess, sys, threading, time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, 'tools', 'simulation'))
sys.path.insert(0, os.path.join(ROOT, 'tools', 'sim'))
import gen_block1_world as G  # noqa: E402

OUT = os.path.abspath(sys.argv[1])
LIGHT = sys.argv[2] if len(sys.argv) > 2 else 'day'
TIMEOUT = float(sys.argv[3]) if len(sys.argv) > 3 and sys.argv[3].replace('.', '', 1).isdigit() else 300.0   # (also imported by block3_decision_sim.py)
SHOT_S, HOLD_CHECK_S = 30.0, 10.0
os.makedirs(os.path.join(OUT, 'shots'), exist_ok=True)
os.environ.setdefault('IGVC_SIM_GUI', '1')
os.environ.setdefault('IGVC_TEST_DOMAIN', '78')
os.environ.setdefault('IGVC_GZ_PARTITION', 'block1_signs')
os.environ['IGVC_SIGNAL_XY'] = f'{G.SIG_X:.3f},{G.SIDE_Y:.3f}'
import harness  # noqa: E402
harness.DOMAIN, harness.PARTITION = os.environ['IGVC_TEST_DOMAIN'], os.environ['IGVC_GZ_PARTITION']
from harness import Sim  # noqa: E402
from traffic_signal_controller import TrafficSignalStateMachine  # noqa: E402

WORLD = os.path.join(ROOT, 'install', 'igvc_simulation', 'share', 'igvc_simulation', 'worlds', f'block1_signs_{LIGHT}.sdf')
ROUTE = os.path.join(ROOT, 'src', 'igvc_simulation', 'config', 'block1_route.yaml')
GZENV = dict(os.environ, GZ_PARTITION=harness.PARTITION)


def gz_svc(name, req, reqtype='gz.msgs.StringMsg', reptype='gz.msgs.Boolean'):
    try:
        return subprocess.run(['gz', 'service', '-s', name, '--reqtype', reqtype, '--reptype', reptype, '--timeout', '4000', '--req', req],
                              env=GZENV, capture_output=True, text=True, timeout=10).stdout.strip()
    except Exception as e:
        return str(e)


def shot(p, label):
    x, y, z, yaw = p[0], p[1], p[2], p[3]
    back, up, pitch = 3.5, 2.2, 0.35
    cx, cy, cz = x - back * math.cos(yaw), y - back * math.sin(yaw) + 1.2, z + up
    cp, sp, cyw, syw = math.cos(pitch / 2), math.sin(pitch / 2), math.cos(yaw / 2), math.sin(yaw / 2)
    req = (f'pose: {{position: {{x: {cx:.3f}, y: {cy:.3f}, z: {cz:.3f}}}, '
           f'orientation: {{x: {-sp * syw:.5f}, y: {sp * cyw:.5f}, z: {cp * syw:.5f}, w: {cp * cyw:.5f}}}}}')
    gz_svc('/gui/move_to/pose', req, 'gz.msgs.GUICamera')
    time.sleep(1.0)
    d = os.path.join(OUT, 'shots')
    before = set(os.listdir(d))
    gz_svc('/gui/screenshot', f'data: "{d}"')
    time.sleep(1.5)
    for f in set(os.listdir(d)) - before:
        os.rename(os.path.join(d, f), os.path.join(d, f'{label}_{f}'))


class Recorder:
    """/qr_detection tags with the ground-truth rover x at the time of the read."""
    def __init__(self, gt):
        import rclpy
        from igvc_msgs.msg import QRDetection, ObstacleList
        rclpy.init()
        self.obs = []
        self.diag = []
        self.node = rclpy.create_node('block1_recorder')
        self.gt, self.reads = gt, []
        self.node.create_subscription(QRDetection, '/qr_detection', self.cb, 20)
        self.node.create_subscription(ObstacleList, '/obstacle_list', self.ocb, 10)
        self.t = threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True)
        self.t.start()

    def ocb(self, m):
        self.obs = [(o.x, o.y, o.radius) for o in m.obstacles]

    def cb(self, m):
        p = self.gt.get('igvc_rover')
        near = p is not None and ((m.tag_id == 'STOP_SIGN' and G.STOP_X - 3.0 < p[0] < G.STOP_X)
                                  or (m.tag_id.startswith('TRAFFIC_LIGHT') and G.SIG_X - 3.5 < p[0] < G.SIG_X))
        if near and m.x > 0 and len(self.diag) < 1500:
            from igvc_planning.traffic_rules import pole_candidates
            self.diag.append(dict(tag=m.tag_id, rover_x=round(p[0], 2), rover_y=round(p[1], 2), yaw=round(p[3], 3), read_b=round(math.atan2(m.y, m.x), 3),
                                  gt_b=round(bearing_to((0, 0, p[0], p[1], p[3], 0), G.STOP_X if m.tag_id == 'STOP_SIGN' else G.SIG_X, G.SIDE_Y), 3),
                                  poles=[(round(r, 2), round(b, 3)) for r, b in pole_candidates(self.obs, 0.28, 0.24, 0.25, 8.0)]))
        if p is not None:
            self.reads.append((time.time(), m.tag_id, p[0], p[1], p[3], math.atan2(m.y, m.x) if m.x > 0 else 0.0))


def bearing_to(r, ox, oy, cam_x=0.24):
    """Bearing (rad, + left) of the world point (ox, oy) seen from the camera of the rover pose in read r."""
    _, _, x, y, yaw, _ = r
    cx, cy = x + cam_x * math.cos(yaw), y + cam_x * math.sin(yaw)
    b = math.atan2(oy - cy, ox - cx) - yaw
    return math.atan2(math.sin(b), math.cos(b))


def main():
    sim = Sim(stack=True, log_dir=OUT, world_file=WORLD, extra_nodes=[('igvc_planning', 'task_state_machine_node')],
              node_params={'task_state_machine_node': [f'route_file:={ROUTE}']})
    res = dict(light=LIGHT, world=WORLD, events=[])
    sig = TrafficSignalStateMachine(env=GZENV)
    try:
        sim.start(timeout=120)
        rec = Recorder(sim.gt)
        res['signal_red_set'] = sig.set_state('red')
        t0 = last_shot = time.time()
        hist, green_t, stop_halt, red_hold, moved_after_green = [], None, None, None, None
        episodes, cur = [], None          # standstill episodes [start t, end t, x]
        shot(sim.gt.get('igvc_rover'), 't0000_start')
        while time.time() - t0 < TIMEOUT:
            time.sleep(0.5)
            p = sim.gt.get('igvc_rover')
            if p is None:
                continue
            now = time.time()
            hist.append((now, p[0], p[1]))
            hist = [h for h in hist if now - h[0] <= 4.0]
            still = len(hist) > 3 and hist[-1][0] - hist[0][0] >= 2.5 and math.hypot(hist[-1][1] - hist[0][1], hist[-1][2] - hist[0][2]) < 0.09
            to_stop, to_sig = G.STOP_X - p[0], G.SIG_X - p[0]
            if still and cur is None and now - t0 > 8.0:
                cur = [now - t0 - 2.5, now - t0, p[0]]
            elif still and cur is not None:
                cur[1] = now - t0
            elif not still and cur is not None:
                episodes.append(cur); cur = None
            if still and stop_halt is None and 0.8 <= to_stop <= 2.2:
                stop_halt = dict(t=round(now - t0, 1), x=round(p[0], 2), before_pole_m=round(to_stop, 2))
                res['events'].append(('stop_halt', stop_halt)); shot(p, f't{now - t0:04.0f}_stop_halt')
            if still and green_t is None and 0.6 <= to_sig <= 3.0:
                if red_hold is None:
                    red_hold = dict(t=round(now - t0, 1), x=round(p[0], 2), before_pole_m=round(to_sig, 2))
                    res['events'].append(('red_hold', red_hold)); shot(p, f't{now - t0:04.0f}_red_hold')
                elif now - t0 - red_hold['t'] >= HOLD_CHECK_S:
                    red_hold['held_s'] = round(now - t0 - red_hold['t'], 1)
                    res['signal_green_set'] = sig.set_state('green'); green_t = now
                    res['events'].append(('green_set', round(now - t0, 1)))
            if green_t is not None and moved_after_green is None and not still and p[0] - red_hold['x'] > 0.2:
                moved_after_green = round(now - green_t, 1)
                res['events'].append(('moved_after_green_s', moved_after_green)); shot(p, f't{now - t0:04.0f}_green_resume')
            if red_hold is not None and green_t is None and p[0] - red_hold['x'] > 0.3:
                red_hold['broken_at_x'] = round(p[0], 2)    # drove on while RED
            if now - last_shot >= SHOT_S:
                last_shot = now; shot(p, f't{now - t0:04.0f}')
            if p[0] >= 26.0:
                res['events'].append(('finish', round(now - t0, 1))); shot(p, f't{now - t0:04.0f}_finish')
                break
        p = sim.gt.get('igvc_rover')
        res['final_x'] = round(p[0], 2) if p else None
        reads = rec.reads
        res['diag'] = rec.diag
        res['reads'] = {t: sum(1 for r in reads if r[1] == t) for t in sorted(set(r[1] for r in reads))}

        def on(r, ox, oy, tol=0.08):
            return abs(r[5] - bearing_to(r, ox, oy)) <= tol
        # a confusion = a read whose bearing points at the OTHER object (and not at its own): STOP tag on the signal, lamp tag on the STOP sign
        stop_on_signal = [r for r in reads if 'STOP' in r[1] and on(r, G.SIG_X, G.SIDE_Y) and not on(r, G.STOP_X, G.SIDE_Y, 0.15)]
        lamp_on_stop = [r for r in reads if r[1].startswith('TRAFFIC_LIGHT') and r[2] < G.STOP_X and on(r, G.STOP_X, G.SIDE_Y)
                        and not on(r, G.SIG_X, G.SIDE_Y, 0.15)]
        res['confusion'] = dict(stop_tag_on_signal=len(stop_on_signal), lamp_tag_on_stop_sign=len(lamp_on_stop),
                                lamp_colours=sorted(set(r[1] for r in reads if r[1].startswith('TRAFFIC_LIGHT'))))
        if cur is not None:
            episodes.append(cur)
        log = os.path.join(OUT, 'task_state_machine_node.log')
        if os.path.exists(log):
            res['fsm_log'] = [ln.strip()[-170:] for ln in open(log, errors='replace') if 'Traffic' in ln or 'route hint' in ln][:30]
        res['standstills'] = [dict(t=round(a, 1), s=round(b - a, 1), x=round(x, 2)) for a, b, x in episodes]
        stop_eps = [e for e in res['standstills'] if 0.8 <= G.STOP_X - e['x'] <= 2.2]
        sig_eps = [e for e in res['standstills'] if 0.6 <= G.SIG_X - e['x'] <= 3.0]
        res['unexpected_standstills'] = [e for e in res['standstills'] if e not in stop_eps and e not in sig_eps]
        res['stop_halt'], res['red_hold'] = stop_halt, red_hold
        # stop_halt: stood still near the STOP pole, and not for long (a 5 s hold; standstill samples are sparse while screenshots run)
        res['pass'] = dict(stop_halt=stop_halt is not None and sum(e['s'] for e in stop_eps) <= 8.0
                           and any('STOP_SIGN' in ln and 'Halting' in ln for ln in res.get('fsm_log', [])),
                           no_unexpected_stop=not res['unexpected_standstills'],
                           red_hold=red_hold is not None and 'broken_at_x' not in red_hold and red_hold.get('held_s', 0) >= HOLD_CHECK_S,
                           green_resume=moved_after_green is not None and moved_after_green <= 6.0 and (res['final_x'] or 0) >= 26.0,
                           no_confusion=not (res['confusion']['stop_tag_on_signal'] or res['confusion']['lamp_tag_on_stop_sign']))
    finally:
        try:
            sim.stop()
        except Exception as e:
            res['stop_error'] = str(e)
        with open(os.path.join(OUT, 'result.json'), 'w') as f:
            json.dump(res, f, indent=1, default=str)
        print(json.dumps({k: res.get(k) for k in ('light', 'pass', 'events', 'confusion', 'reads', 'final_x')}, default=str), flush=True)
        os._exit(0)


if __name__ == '__main__':
    main()
