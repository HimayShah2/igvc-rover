#!/usr/bin/env python3
"""Block 3 closed-loop decision-zone run in Gazebo (2026-12-23). World / route: tools/sim/gen_block3_world.py.

Usage: block3_decision_sim.py OUT_DIR SCENARIO [day|dim] [TIMEOUT_S]      SCENARIO: qr | apriltag | sign | conflict
Full stack with the GUI (IGVC_SIM_GUI=1 by default). Judged from Gazebo ground truth and the state machine log:
  decided   the log has 'Decision zone: <SIDE> from <SOURCE>' with the expected side and source (qr LEFT/QR, apriltag RIGHT/APRILTAG,
            sign LEFT/SIGN, conflict LEFT/QR)
  branch    the ground-truth path between x 7.5 and 12.5 went to that branch (y > 1.5 LEFT, y < -1.5 RIGHT, else STRAIGHT)
  stopped   (information) the rover stood still at the zone waypoint; a QR confirmed on the approach decides on arrival without a stop
Screenshots of the GUI every SHOT_S s and at the decision / finish into OUT_DIR/shots."""
import json, math, os, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, HERE)
OUT, SCEN = os.path.abspath(sys.argv[1]), sys.argv[2]
LIGHT = sys.argv[3] if len(sys.argv) > 3 else 'day'
TIMEOUT = float(sys.argv[4]) if len(sys.argv) > 4 else 200.0
EXPECT = {'qr': ('LEFT', 'QR'), 'apriltag': ('RIGHT', 'APRILTAG'), 'sign': ('LEFT', 'SIGN'), 'conflict': ('LEFT', 'QR')}[SCEN]
SHOT_S = 30.0
os.makedirs(os.path.join(OUT, 'shots'), exist_ok=True)
os.environ.setdefault('IGVC_SIM_GUI', '1')
os.environ.setdefault('IGVC_TEST_DOMAIN', '81')
os.environ.setdefault('IGVC_GZ_PARTITION', 'block3_dz')
import harness  # noqa: E402
harness.DOMAIN, harness.PARTITION = os.environ['IGVC_TEST_DOMAIN'], os.environ['IGVC_GZ_PARTITION']
from harness import Sim  # noqa: E402
import block1_signs_sim as B1  # noqa: E402

WORLD = os.path.join(ROOT, 'install', 'igvc_simulation', 'share', 'igvc_simulation', 'worlds', f'block3_{SCEN}_{LIGHT}.sdf')
ROUTE = os.path.join(ROOT, 'src', 'igvc_simulation', 'config', 'block3_route.yaml')
B1.OUT = OUT
B1.GZENV = dict(os.environ, GZ_PARTITION=harness.PARTITION)


def main():
    sim = Sim(stack=True, log_dir=OUT, world_file=WORLD, extra_nodes=[('igvc_planning', 'task_state_machine_node')],
              node_params={'task_state_machine_node': [f'route_file:={ROUTE}']})
    res = dict(scenario=SCEN, light=LIGHT, expect=EXPECT, events=[])
    try:
        sim.start(timeout=120)
        t0 = last = time.time()
        B1.shot(sim.gt.get('igvc_rover'), 't0000_start')
        hist, stopped, decided_shot, ymin, ymax = [], None, False, 0.0, 0.0
        log = os.path.join(OUT, 'task_state_machine_node.log')
        while time.time() - t0 < TIMEOUT:
            time.sleep(0.5)
            p = sim.gt.get('igvc_rover')
            if p is None:
                continue
            now = time.time()
            hist = [h for h in hist + [(now, p[0], p[1])] if now - h[0] <= 4.0]
            if 7.5 <= p[0] <= 12.5:
                ymin, ymax = min(ymin, p[1]), max(ymax, p[1])
            still = len(hist) > 3 and hist[-1][0] - hist[0][0] >= 2.5 and math.hypot(hist[-1][1] - hist[0][1], hist[-1][2] - hist[0][2]) < 0.09
            if still and stopped is None and 5.5 <= p[0] <= 6.6:
                stopped = dict(t=round(now - t0, 1), x=round(p[0], 2), y=round(p[1], 2))
                res['events'].append(('stopped_at_zone', stopped)); B1.shot(p, f't{now - t0:04.0f}_zone_stop')
            if not decided_shot and os.path.exists(log) and 'Decision zone:' in open(log, errors='replace').read():
                decided_shot = True
                res['events'].append(('decided', round(now - t0, 1))); B1.shot(p, f't{now - t0:04.0f}_decided')
            if now - last >= SHOT_S:
                last = now; B1.shot(p, f't{now - t0:04.0f}')
            if p[0] >= 13.0:
                res['events'].append(('branch_end', round(now - t0, 1))); B1.shot(p, f't{now - t0:04.0f}_branch')
                break
        p = sim.gt.get('igvc_rover')
        res['final'] = [round(p[0], 2), round(p[1], 2)] if p else None
        lines = [ln.strip() for ln in open(log, errors='replace')] if os.path.exists(log) else []
        res['fsm_log'] = [ln[-170:] for ln in lines if 'Decision zone' in ln or 'DECISION_ZONE' in ln][:40]
        dec = [ln for ln in lines if 'Decision zone: ' in ln and ' from ' in ln]
        # branch actually driven: the lateral extent of the ground-truth path between x 7.5 and 12.5
        side = 'LEFT' if ymax > 1.5 else ('RIGHT' if ymin < -1.5 else ('STRAIGHT' if res['final'] and res['final'][0] >= 11.0 else None))
        res['y_range'] = [round(ymin, 2), round(ymax, 2)]
        res['branch'] = side
        res['stopped_at_zone'] = stopped is not None
        res['pass'] = dict(decided=bool(dec) and f'Decision zone: {EXPECT[0]} from {EXPECT[1]}' in dec[0],
                           branch=side == EXPECT[0])
    finally:
        try:
            sim.stop()
        except Exception as e:
            res['stop_error'] = str(e)
        with open(os.path.join(OUT, 'result.json'), 'w') as f:
            json.dump(res, f, indent=1, default=str)
        print(json.dumps({k: res.get(k) for k in ('scenario', 'light', 'pass', 'branch', 'final', 'events')}, default=str), flush=True)
        os._exit(0)


if __name__ == '__main__':
    main()
