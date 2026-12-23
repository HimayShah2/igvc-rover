#!/usr/bin/env python3
"""Block 4 closed-loop P-sign parking run in Gazebo (2026-12-23). World / route: tools/sim/gen_block4_world.py.

Usage: block4_parking_sim.py OUT_DIR [day|dim] [TIMEOUT_S]
Judged from Gazebo ground truth (rover footprint from robot_geometry.yaml, ASSUMED centred on the model origin) and the state machine log:
  slot_planned   'P sign: pole at ...' in the log (P read on its LiDAR pole)
  parked         'Parked:' in the log (not 'Parking timeout')
  inside         all 4 footprint corners inside the marked slot (SLOT_BOX), final pose
  no_contact     the minimum footprint clearance to every object (boxes, wall, P pole) over the whole run stays > 0
Also reported: final position / yaw error to the slot, minimum clearance and to which object.
Screenshots every SHOT_S s and at the end into OUT_DIR/shots."""
import json, math, os, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, 'tools', 'sim'))
OUT = os.path.abspath(sys.argv[1])
LIGHT = sys.argv[2] if len(sys.argv) > 2 else 'day'
TIMEOUT = float(sys.argv[3]) if len(sys.argv) > 3 else 240.0
os.makedirs(os.path.join(OUT, 'shots'), exist_ok=True)
os.environ.setdefault('IGVC_SIM_GUI', '1')
os.environ.setdefault('IGVC_TEST_DOMAIN', '82')
os.environ.setdefault('IGVC_DOWN_CAMERA', '0')        # owner 2026-12-23: the bottom camera is not used; parking = top camera + LiDAR (+ ultrasonics)
os.environ.setdefault('IGVC_GZ_PARTITION', 'block4_park')
import harness  # noqa: E402
harness.DOMAIN, harness.PARTITION = os.environ['IGVC_TEST_DOMAIN'], os.environ['IGVC_GZ_PARTITION']
from harness import Sim  # noqa: E402
import block1_signs_sim as B1  # noqa: E402
import gen_block4_world as G  # noqa: E402

WORLD = os.path.join(ROOT, 'install', 'igvc_simulation', 'share', 'igvc_simulation', 'worlds', f'block4_parking_{LIGHT}.sdf')
ROUTE = os.path.join(ROOT, 'src', 'igvc_simulation', 'config', 'block4_route.yaml')
B1.OUT = OUT
B1.GZENV = dict(os.environ, GZ_PARTITION=harness.PARTITION)
import yaml  # noqa: E402
_GEO = yaml.safe_load(open(os.path.join(ROOT, 'src', 'igvc_description', 'config', 'robot_geometry.yaml')))
_GEO = _GEO.get('robot_geometry', _GEO) if isinstance(_GEO, dict) else {}
FL, FW = float(_GEO.get('footprint_length', 0.98)), float(_GEO.get('footprint_width', 0.71))   # owner-measured (robot_geometry.yaml)


def footprint(x, y, yaw, step=0.05):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for (ax, ay, bx, by) in ((FL / 2, FW / 2, FL / 2, -FW / 2), (FL / 2, -FW / 2, -FL / 2, -FW / 2),
                             (-FL / 2, -FW / 2, -FL / 2, FW / 2), (-FL / 2, FW / 2, FL / 2, FW / 2)):
        n = max(1, int(math.hypot(bx - ax, by - ay) / step))
        for i in range(n):
            u = i / n
            px, py = ax + (bx - ax) * u, ay + (by - ay) * u
            pts.append((x + c * px - s * py, y + s * px + c * py))
    return pts


def clearance(pts):
    best = (1e9, None)
    for name, (ox, oy, sx, sy, _) in G.OBJECTS.items():
        for px, py in pts:
            dx, dy = max(abs(px - ox) - sx / 2, 0.0), max(abs(py - oy) - sy / 2, 0.0)
            inside = abs(px - ox) <= sx / 2 and abs(py - oy) <= sy / 2
            d = -0.01 if inside else math.hypot(dx, dy)
            if d < best[0]:
                best = (d, name)
    for px, py in pts:
        d = math.hypot(px - G.POLE[0], py - G.POLE[1]) - 0.03
        if d < best[0]:
            best = (d, 'p_pole')
    return best


def main():
    sim = Sim(stack=True, log_dir=OUT, world_file=WORLD, extra_nodes=[('igvc_planning', 'task_state_machine_node')],
              node_params={'task_state_machine_node': [f'route_file:={ROUTE}']})
    res = dict(light=LIGHT, slot=G.SLOT, events=[])
    log = os.path.join(OUT, 'task_state_machine_node.log')
    try:
        sim.start(timeout=120)
        t0 = last = time.time()
        B1.shot(sim.gt.get('igvc_rover'), 't0000_start')
        minc, end = (1e9, None), None
        while time.time() - t0 < TIMEOUT:
            time.sleep(0.3)
            p = sim.gt.get('igvc_rover')
            if p is None:
                continue
            c = clearance(footprint(p[0], p[1], p[3]))
            if c[0] < minc[0]:
                minc = (c[0], c[1], round(p[0], 2), round(p[1], 2))
            now = time.time()
            if now - last >= 30.0:
                last = now; B1.shot(p, f't{now - t0:04.0f}')
            txt = open(log, errors='replace').read() if os.path.exists(log) else ''
            if 'Parked:' in txt or 'Parking timeout' in txt or 'Fully Completed' in txt:
                end = round(now - t0, 1)
                time.sleep(2.0)
                break
        p = sim.gt.get('igvc_rover')
        B1.shot(p, f't{time.time() - t0:04.0f}_end')
        lines = [ln.strip() for ln in open(log, errors='replace')] if os.path.exists(log) else []
        res['fsm_log'] = [ln[-200:] for ln in lines if 'P sign' in ln or 'Park' in ln or 'Traffic sign' in ln][:20]
        fx, fy, fyaw = p[0], p[1], p[3]
        corners = [(fx + math.cos(fyaw) * a - math.sin(fyaw) * b, fy + math.sin(fyaw) * a + math.cos(fyaw) * b)
                   for a in (FL / 2, -FL / 2) for b in (FW / 2, -FW / 2)]
        inside = all(abs(cx - G.SLOT[0]) <= G.SLOT_BOX[0] / 2 and abs(cy - G.SLOT[1]) <= G.SLOT_BOX[1] / 2 for cx, cy in corners)
        res.update(final=[round(fx, 3), round(fy, 3), round(math.degrees(fyaw), 1)], end_t=end,
                   pos_err_m=round(math.hypot(fx - G.SLOT[0], fy - G.SLOT[1]), 3), along_err_m=round(fx - G.SLOT[0], 3),
                   lat_err_m=round(fy - G.SLOT[1], 3), yaw_err_deg=round(math.degrees(fyaw), 1),
                   min_clearance=[round(minc[0], 3), minc[1], minc[2], minc[3]])
        res['pass'] = dict(slot_planned=any('P sign: pole' in ln for ln in lines), parked=any('Parked:' in ln for ln in lines),
                           inside=inside, no_contact=minc[0] > 0.0)
    finally:
        try:
            sim.stop()
        except Exception as e:
            res['stop_error'] = str(e)
        with open(os.path.join(OUT, 'result.json'), 'w') as f:
            json.dump(res, f, indent=1, default=str)
        print(json.dumps({k: res.get(k) for k in ('light', 'pass', 'final', 'pos_err_m', 'yaw_err_deg', 'min_clearance', 'end_t')}, default=str), flush=True)
        os._exit(0)


if __name__ == '__main__':
    main()
