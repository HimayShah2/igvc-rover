#!/usr/bin/env python3
"""Mover sweep (Block 2b, 2026-12-23): ray-cast scans over N seeds per class, at the LiDAR view of robot_geometry.yaml (230 deg).

Runs the pure mover_tracker (dynamic_obstacle_node) on clusters from tools/sim2d/scan2d.py, then a small emulation of the planner side:
confirmed detections -> world tracks (0.8 m association) -> mover_definition.judge (the full mover definition with the planner's
history window). No ROS, no Gazebo.

Classes (randomised per seed):
  TP  cross_still  crossing mover 0.25-0.5 m/s, rover still
      cross_drive  crossing mover, rover drives 0.3-0.5 m/s
      slow         crossing mover 0.10-0.15 m/s, rover still or creeping at 0.2 m/s
      along        head-on or same-way mover near the lane centre
      two          two movers crossing in opposite directions: BOTH must be found
      curve        rover keeps driving on an arc (0.12-0.30 rad/s, 0.4 m/s), mover crossing the arc ahead
      side         mover at 70-110 deg bearing (the part of the 230 deg view that the 160 deg view did not have)
      occluded     mover crossing behind a pole: found, lost, found again (hold: re-found within 0.3 s of reappearing)
      stopgo       moves, stops 3 s, moves again (maybe reversed): found in both moving phases, NOT reported 1 s after it stopped
  FP  walls_turn   corridor walls + short wall pieces, rover on a gentle arc (0.05-0.15 rad/s), noise, dropouts, pose lag
      walls_drive  corridor, boxes and poles, rover straight, noise, dropouts, pose lag
      noise_static the unit-test scene (2 cylinders, 3 walls), still / straight / arc, 3 cm noise, 15 % dropouts
      spin         turn on the spot 0.3-0.6 rad/s among walls
      corner_turn  slow turn (0.05-0.12 rad/s) beside a wall corner with pose lag
A TP seed counts when the target is found (tracker: a confirmed frame on the mover; planner: judge ok). An FP seed counts when any static
thing is confirmed (tracker) / passes the definition (planner).
Usage: mover_sweep.py [--seeds 25] [--only cls ...] [--json out.json]
"""
import argparse
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'sim2d'))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'src', 'igvc_perception'))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'src', 'igvc_planning'))
import scan2d  # noqa: E402
from igvc_perception.mover_tracker import MoverTracker, TrackerParams  # noqa: E402
from igvc_planning import mover_definition as MD  # noqa: E402

DT = 0.1
LX = scan2d.LIDAR_X


def seg(x0, y0, x1, y1):
    return ('seg', (x0, y0, x1, y1))


def cyl(x, y, r):
    return ('cyl', (x, y, r))


def lin(p0, p1, t, v):
    """Position after t s along p0 -> p1 at speed v, then parked at p1."""
    L = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    f = min(v * t / L, 1.0) if L > 0 else 0.0
    return p0[0] + f * (p1[0] - p0[0]), p0[1] + f * (p1[1] - p0[1])


def arc_pose(v, w, t, x0=0.0, y0=0.0, h0=0.0):
    if abs(w) < 1e-9:
        return x0 + v * t * math.cos(h0), y0 + v * t * math.sin(h0), h0
    h = h0 + w * t
    return x0 + v / w * (math.sin(h) - math.sin(h0)), y0 - v / w * (math.cos(h) - math.cos(h0)), h


# ------------------------------------------------------------------ planner side emulation
class PlannerEmu:
    """Confirmed detections (LiDAR frame) -> world tracks -> mover_definition.judge_track. -> set of accepted track ids."""

    def __init__(self):
        self.tracks = []
        self.lim = MD.MoverLimits(view_half_angle_rad=scan2d.FOV - 0.2)
        self.yaw_hist = []
        self.next_id = 0

    def update(self, t, dets, pose):
        rx, ry, yaw = pose
        self.yaw_hist.append((t, yaw))
        self.yaw_hist = [q for q in self.yaw_hist if t - q[0] <= getattr(MD, 'HIST_KEEP_S', 2.5) + 0.5]
        c, s = math.cos(yaw), math.sin(yaw)
        acc = []
        for ox, oy, orad in dets:
            bx = ox + LX
            wx, wy = rx + c * bx - s * oy, ry + s * bx + c * oy
            best, bd = None, 0.8
            for tr in self.tracks:
                d = math.hypot(wx - tr['x'], wy - tr['y'])
                if d < bd and tr['t'] != t:
                    best, bd = tr, d
            if best is None:
                best = dict(id=self.next_id, wh=[], ok=False)
                self.next_id += 1
                self.tracks.append(best)
            best.update(x=wx, y=wy, t=t, r0=orad)
            best['wh'].append((t, wx, wy))
            best['wh'] = [q for q in best['wh'] if t - q[0] <= getattr(MD, 'HIST_KEEP_S', 2.5)]
            turn = 0.0
            w0 = MD.motion_window(best['wh'], self.lim.min_span_s, self.lim.min_disp_m)[0][0] if hasattr(MD, 'motion_window') else best['wh'][0][0]
            yh = [q for q in self.yaw_hist if q[0] >= w0]
            for (t0, a0), (t1, a1) in zip(yh, yh[1:]):
                if t1 > t0:
                    turn = max(turn, abs(math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))) / (t1 - t0))
            if len(best['wh']) >= 4:
                v = MD.judge(best['wh'], 2.0 * orad, math.atan2(oy, ox), math.hypot(ox, oy), turn, True, yaw, self.lim)
                if v.ok:
                    best['ok'] = True
                    acc.append(best)
        self.tracks = [q for q in self.tracks if t - q['t'] < 3.0]
        return acc


# ------------------------------------------------------------------ one run
def run(T, pose_fn, world_fn, movers_fn, rng, noise=0.02, dropout=0.0, pose_lag=0.0, params=None):
    """movers_fn(t) -> [(x, y, r)] of the movers at t (also put into the world). -> per-frame list of
    (t, [mover index or -1 per confirmed detection], [mover index or -1 per planner-accepted track])."""
    tr = MoverTracker(params or TrackerParams(view_half_angle_rad=scan2d.FOV - 0.2, lidar_x=LX))
    pe = PlannerEmu()
    out = []
    for k in range(int(round(T / DT))):
        t = k * DT
        p = pose_fn(t)
        mv = movers_fn(t)
        world = world_fn(t) + [cyl(*m) for m in mv]
        dets = scan2d.scan(world, p, rng, noise)
        if dropout:
            dets = [d for d in dets if rng.random() > dropout]
        pz = pose_fn(max(t - pose_lag, 0.0))
        idx = tr.update(t, dets, pz)
        c, s = math.cos(p[2]), math.sin(p[2])

        def owner(wx, wy, rad):
            for j, (mx, my, mr) in enumerate(mv):
                if math.hypot(wx - mx, wy - my) < mr + 0.35:
                    return j
            return -1
        conf = []
        for i in idx:
            ox, oy, orad = dets[i]
            wx, wy = p[0] + c * (ox + LX) - s * oy, p[1] + s * (ox + LX) + c * oy
            conf.append(owner(wx, wy, orad))
        acc = [owner(q['x'], q['y'], q['r0']) for q in pe.update(t, [dets[i] for i in idx], pz)]
        out.append((t, conf, acc))
    return out


def found(frames, j, col, t0=0.0, t1=1e9):
    return any(j in f[col] for f in frames if t0 <= f[0] <= t1)


def false_any(frames, col):
    return any(any(o == -1 for o in f[col]) for f in frames)


# ------------------------------------------------------------------ classes: -> (tracker ok, planner ok)
def c_cross_still(rng):
    x = rng.uniform(2.5, 5.0); v = rng.uniform(0.25, 0.5); r = rng.uniform(0.15, 0.3); sg = rng.choice([-1, 1])
    fr = run(10.0, lambda t: (0.0, 0.0, 0.0), lambda t: [], lambda t: [(*lin((x, 2.0 * sg), (x, -2.0 * sg), t, v), r)], rng)
    return found(fr, 0, 1), found(fr, 0, 2), false_any(fr, 1), false_any(fr, 2)


def c_cross_drive(rng):
    x = rng.uniform(4.5, 6.5); v = rng.uniform(0.25, 0.5); vr = rng.uniform(0.3, 0.5); r = rng.uniform(0.15, 0.3); sg = rng.choice([-1, 1])
    fr = run(8.0, lambda t: (min(vr * t, x - 1.6), 0.0, 0.0), lambda t: [], lambda t: [(*lin((x, 2.0 * sg), (x, -2.0 * sg), t, v), r)], rng,
             pose_lag=0.05)
    return found(fr, 0, 1), found(fr, 0, 2), false_any(fr, 1), false_any(fr, 2)


def c_slow(rng):
    x = rng.uniform(2.5, 4.0); v = rng.uniform(0.10, 0.15); r = rng.uniform(0.15, 0.3); sg = rng.choice([-1, 1])
    drive = rng.random() < 0.5
    fr = run(14.0, (lambda t: (min(0.2 * t, x - 1.8), 0.0, 0.0)) if drive else (lambda t: (0.0, 0.0, 0.0)), lambda t: [],
             lambda t: [(*lin((x, 1.2 * sg), (x, -2.0 * sg), t, v), r)], rng)
    return found(fr, 0, 1), found(fr, 0, 2), false_any(fr, 1), false_any(fr, 2)


def c_along(rng):
    off = rng.uniform(0.35, 0.6) * rng.choice([-1, 1]); r = rng.uniform(0.15, 0.3)
    if rng.random() < 0.5:
        fr = run(8.0, lambda t: (0.3 * t, 0.0, 0.0), lambda t: [], lambda t: [(*lin((7.0, off), (2.5, off), t, 0.3), r)], rng)
    else:
        fr = run(8.0, lambda t: (0.45 * t, 0.0, 0.0), lambda t: [], lambda t: [(*lin((2.2, off), (9.0, off), t, 0.2), r)], rng)
    return found(fr, 0, 1), found(fr, 0, 2), false_any(fr, 1), false_any(fr, 2)


def c_two(rng):
    x1 = rng.uniform(2.5, 3.5); x2 = x1 + rng.uniform(1.0, 2.0); v1 = rng.uniform(0.25, 0.45); v2 = rng.uniform(0.25, 0.45)
    fr = run(10.0, lambda t: (0.0, 0.0, 0.0), lambda t: [],
             lambda t: [(*lin((x1, 2.0), (x1, -2.0), t, v1), 0.2), (*lin((x2, -2.0), (x2, 2.0), t, v2), 0.2)], rng)
    return found(fr, 0, 1) and found(fr, 1, 1), found(fr, 0, 2) and found(fr, 1, 2), false_any(fr, 1), false_any(fr, 2)


def c_curve(rng):
    w = rng.uniform(0.12, 0.30) * rng.choice([-1, 1]); v = 0.4
    px, py, ph = arc_pose(v, w, min(3.5 / v, 0.7 * math.pi / abs(w)))     # crossing point about 3.5 m along the arc
    # the mover crosses the arc 6 s ahead of the rover start, perpendicular to the arc heading there
    nx, ny = -math.sin(ph), math.cos(ph)
    vm = rng.uniform(0.25, 0.45)
    a, b = (px + 2.0 * nx, py + 2.0 * ny), (px - 2.0 * nx, py - 2.0 * ny)
    fr = run(7.0, lambda t: arc_pose(v, w, t), lambda t: [], lambda t: [(*lin(a, b, t, vm), 0.2)], rng, pose_lag=0.05)
    return found(fr, 0, 1), found(fr, 0, 2), false_any(fr, 1), false_any(fr, 2)


def c_side(rng):
    y = rng.uniform(1.2, 2.2) * rng.choice([-1, 1]); v = rng.uniform(0.25, 0.4)
    x0 = -0.6
    fr = run(8.0, lambda t: (0.0, 0.0, 0.0), lambda t: [], lambda t: [(*lin((x0, y), (x0 + 3.0, y), t, v), 0.2)], rng)
    return found(fr, 0, 1, 0, 4.0), found(fr, 0, 2), false_any(fr, 1), false_any(fr, 2)


def c_occluded(rng):
    x = rng.uniform(3.5, 4.5); v = rng.uniform(0.3, 0.45); sg = rng.choice([-1, 1])
    py_ = rng.uniform(-0.2, 0.2)
    pole = [cyl(x * 0.55, py_ * 0.55, 0.12)]
    mv = lambda t: [(*lin((x, 2.2 * sg), (x, -2.2 * sg), t, v), 0.2)]
    fr = run(12.0, lambda t: (0.0, 0.0, 0.0), lambda t: pole, mv, rng)
    # the time the mover is hidden behind the pole: its bearing within the pole's angular half width (+ mover radius)
    hid = [f[0] for f in fr if abs(math.atan2(mv(f[0])[0][1] - py_ * 0.55, mv(f[0])[0][0] - LX) - math.atan2(py_ * 0.55, x * 0.55 - LX))
           < math.atan2(0.12 + 0.2, x * 0.55 - LX)]
    if not hid:
        return found(fr, 0, 1), found(fr, 0, 2), false_any(fr, 1), false_any(fr, 2)
    t_re = max(hid) + DT
    before = found(fr, 0, 1, 0.0, min(hid))
    again = found(fr, 0, 1, t_re, t_re + 0.3)
    return before and again, found(fr, 0, 2), false_any(fr, 1), false_any(fr, 2)


def c_stopgo(rng):
    x = rng.uniform(2.5, 4.0); v = rng.uniform(0.25, 0.4); rev = rng.random() < 0.5; sg = rng.choice([-1, 1])
    p0 = (x, 1.8 * sg); p1 = lin(p0, (x, -1.8 * sg), 3.0, v)
    p2 = (x, (1.8 * sg) if rev else (-2.5 * sg))

    def mv(t):
        if t < 3.0:
            return [(*lin(p0, (x, -1.8 * sg), t, v), 0.2)]
        if t < 6.0:
            return [(*p1, 0.2)]
        return [(*lin(p1, p2, t - 6.0, v), 0.2)]
    fr = run(10.0, lambda t: (0.0, 0.0, 0.0), lambda t: [], mv, rng)
    ok = found(fr, 0, 1, 0.0, 3.0) and found(fr, 0, 1, 6.0, 10.0) and not found(fr, 0, 1, 4.0, 6.0)
    return ok, found(fr, 0, 2), false_any(fr, 1), false_any(fr, 2)


def _corridor(rng):
    w = rng.uniform(1.0, 1.6)
    ws = [seg(-2, w, 14, w), seg(-2, -w, 14, -w), seg(12, -w, 12, w)]
    for _ in range(rng.integers(1, 4)):
        x0 = rng.uniform(2, 10); L = rng.uniform(0.4, 0.9); y = rng.uniform(-w + 0.3, w - 0.3)
        ws.append(seg(x0, y, x0 + L, y) if rng.random() < 0.5 else seg(x0, y, x0, y + L * rng.choice([-1, 1])))
    return ws


def c_walls_turn(rng):
    ws = _corridor(rng); w = rng.uniform(0.05, 0.15) * rng.choice([-1, 1])
    fr = run(10.0, lambda t: arc_pose(0.3, w, t), lambda t: ws, lambda t: [], rng, noise=0.025, dropout=0.12, pose_lag=rng.uniform(0.05, 0.1))
    return None, None, false_any(fr, 1), false_any(fr, 2)


def c_walls_drive(rng):
    ws = _corridor(rng) + [cyl(rng.uniform(3, 9), rng.uniform(-0.6, 0.6), rng.uniform(0.03, 0.3)) for _ in range(3)]
    fr = run(12.0, lambda t: (0.45 * t, 0.0, 0.0), lambda t: ws, lambda t: [], rng, noise=0.025,
             dropout=0.12, pose_lag=rng.uniform(0.03, 0.1))
    return None, None, false_any(fr, 1), false_any(fr, 2)



def c_noise_static(rng):
    objs = [cyl(2.5, 0.5, 0.15), cyl(3.5, -0.8, 0.25), seg(5.0, -2.0, 5.0, 2.0), seg(0, 1.3, 9, 1.3), seg(1, -1.5, 1.6, -1.5)]
    k = rng.integers(0, 3)
    pf = [lambda t: (0.0, 0.0, 0.0), lambda t: (0.3 * t, 0.0, 0.0), lambda t: (0.3 * t, 0.0, 0.12 * t)][k]
    fr = run(10.0, pf, lambda t: objs, lambda t: [], rng, noise=0.03, dropout=0.15, pose_lag=0.1)
    return None, None, false_any(fr, 1), false_any(fr, 2)


def c_spin(rng):
    ws = _corridor(rng); w = rng.uniform(0.3, 0.6) * rng.choice([-1, 1])
    fr = run(10.0, lambda t: (2.0, 0.0, w * t), lambda t: ws, lambda t: [], rng, noise=0.02, dropout=0.1, pose_lag=0.1)
    return None, None, false_any(fr, 1), false_any(fr, 2)


def c_corner_turn(rng):
    ws = [seg(2.0, -3.0, 2.0, 3.0), seg(2.0, 3.0, -2.0, 3.0), seg(0.8, -1.2, 1.4, -1.2), seg(1.5, -0.9, 1.5, -0.3), seg(3.0, 0.8, 3.6, 0.8)]
    w = rng.uniform(0.05, 0.12) * rng.choice([-1, 1]); a0 = rng.uniform(-0.8, 0.8)
    fr = run(12.0, lambda t: (0.0, 0.0, a0 + w * t), lambda t: ws, lambda t: [], rng, noise=0.02, dropout=0.1, pose_lag=0.15)
    return None, None, false_any(fr, 1), false_any(fr, 2)


CLASSES = dict(cross_still=c_cross_still, cross_drive=c_cross_drive, slow=c_slow, along=c_along, two=c_two, curve=c_curve, side=c_side,
               occluded=c_occluded, stopgo=c_stopgo, walls_turn=c_walls_turn, walls_drive=c_walls_drive, noise_static=c_noise_static,
               spin=c_spin, corner_turn=c_corner_turn)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', type=int, default=25)
    ap.add_argument('--only', nargs='*', default=None)
    ap.add_argument('--json', default='')
    a = ap.parse_args()
    rows = {}
    print(f'LiDAR view {math.degrees(2 * scan2d.FOV):.0f} deg, lidar_x {LX:.2f} m, {a.seeds} seeds per class')
    print(f'{"class":13s} {"TP trk":>7s} {"TP plan":>8s} {"FP trk":>7s} {"FP plan":>8s}  failing seeds (tracker TP / FP)')
    for name, fn in CLASSES.items():
        if a.only and name not in a.only:
            continue
        tp_t = tp_p = fp_t = fp_p = 0
        bad_tp, bad_fp = [], []
        for sd in range(a.seeds):
            rng = np.random.default_rng(1000 * (list(CLASSES).index(name) + 1) + sd)
            t_ok, p_ok, f_t, f_p = fn(rng)
            if t_ok is not None:
                tp_t += bool(t_ok); tp_p += bool(p_ok)
                if not t_ok:
                    bad_tp.append(sd)
            fp_t += bool(f_t); fp_p += bool(f_p)
            if f_t:
                bad_fp.append(sd)
        is_tp = name in ('cross_still', 'cross_drive', 'slow', 'along', 'two', 'curve', 'side', 'occluded', 'stopgo')
        rows[name] = dict(tp_tracker=tp_t if is_tp else None, tp_planner=tp_p if is_tp else None, fp_tracker=fp_t, fp_planner=fp_p, n=a.seeds,
                          bad_tp=bad_tp, bad_fp=bad_fp)
        tps = (f'{tp_t:3d}/{a.seeds:<3d}', f'{tp_p:4d}/{a.seeds:<3d}') if is_tp else ('     - ', '      - ')
        print(f'{name:13s} {tps[0]:>7s} {tps[1]:>8s} {fp_t:3d}/{a.seeds:<3d} {fp_p:4d}/{a.seeds:<3d}  {bad_tp[:8]} / {bad_fp[:8]}', flush=True)
    if a.json:
        with open(a.json, 'w') as f:
            json.dump(rows, f, indent=1)


if __name__ == '__main__':
    main()
