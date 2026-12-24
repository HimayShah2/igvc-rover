#!/usr/bin/env python3
"""PoC benchmark maps (6): world SDF + route YAML + LiDAR landmark file + top-down PNG + legality check, generated from igvc_arena.sdf.

  python3 tools/sim/poc_maps.py [--check] [--png DIR] [--write] [1..6]

Every map keeps the arena SPINE at its arena coordinates (spawn (0,0) yaw 0; bridge, ramp and tunnel on y = -2.5 between x 13.4 and 29.5, entered
heading +x; world name igvc_arena), because the harness hard-codes the planner zones, the signal lens poses and the bridge / tunnel entry heading
for it. Everything else (start-to-bridge, after x 29.5) is a new lane drawn here: centre line from straights, arcs and S-bends with a half-width per
point (tape centre = centre line +- half-width, tape 0.09 m). No payload, no pick bay, no decision zone / QR board, no arrow signs (see ARROWS below).

Rules the generator enforces and prints (--check):
  * obstacles (cone_N, barrel_N, crate_N; counted by common.OBSTACLE_RE) sit in 1.76 m lanes only, with a free gap to the tape inner edge >= GAP_MIN on
    one side (rover 0.71 m + 2 x 0.07 m margin = 0.85 m is the floor; easy / medium maps use >= 1.0 m); chicane objects are >= 3.0 m apart;
  * tight lanes (1.2 .. 1.4 m) on obstacle-free STRAIGHTS and arcs of R >= 3 m only, never at a turn on the spot (bridge / tunnel entry, bay approach);
  * bends: footprint sweep sqrt((R+0.355)^2+0.49^2)-(R-0.355) against the inner width of the lane;
  * waypoint chord sagitta R(1-cos(a/2)) <= inner half-width - 0.437 (auto waypoints are cut finer than that);
  * lanes keep >= 0.6 m of free ground between non-adjacent legs; all tape stays inside the ground; movers on straights only (patrol ends outside the tape), >= 6 m after and >= 4 m before any bend.
ARROWS: an arrow sign injects a waypoint 2.0 m to the side and 0.5 m ahead of the rover (task_state_machine_node qr_cb); that point is outside any
single-lane tape, so no map has an arrow sign (the arena's arrows are also off the S9 route). Not exercised.
"""
import math, os, re, sys, argparse
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'sim2d'))
from scan2d import geometry as _geometry  # noqa: E402  (robot_geometry.yaml of this source tree)
_G = _geometry()
import s9_variant_lib as V  # noqa: E402
import gen_course_tape as gct  # noqa: E402

ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
WORLDS = os.path.join(ROOT, 'src', 'igvc_simulation', 'worlds')
ROUTES = os.path.join(ROOT, 'src', 'igvc_bringup', 'config', 'poc_routes')
STEP = 0.2
SPAWN_S = 1.2                                    # the rover spawns at s = 1.2 m (the tape starts 1.2 m behind it)
OB_START_M = 4.0                                 # no obstacle within 4 m of the spawn pose
OB_STRAIGHT_BEFORE_M = 2.5                       # >= 2.5 m of straight full-width lane before every obstacle (stopping distance + camera / LiDAR view)
SIGN_BEND_M, SIGN_TAPE_M, SIGN_OWN_TAPE_M, SIGN_OWN_S, SIGN_CENTRE_M = 3.0, 0.5, 0.3, 8.0, 3.0
SIGN_LIT_MIN = 0.2                                 # a sign face turned away from the sun (lit < 0) is dark in the sim and camera_node does not read it (poc_bench 2026-12-05: yaw pi / pi/2 signs never read, yaw 0 signs read)
MOVER_RUN_IN_M, MOVER_RUN_OUT_M = 6.0, 4.0           # straight lane before / after a mover band (user 2026-12-05)
SIGN_FEATURE_M = 2.0                               # along-lane clearance from obstacles, bays, the signal (movers 3.0, other signs 6.0)
SIGN_RUNIN_M = 4.0                                 # straight lane behind a sign (the camera needs a straight view of it; 3 m left it in view for ~1 s on the bench)   # signs: >= 3 m of straight on both sides, >= 0.5 m from the tape of every other leg (no island between legs), >= 0.3 m from their own tape
OB_WP_CLEAR = 2.2                                # no waypoint within 2.2 m (along the lane) of an obstacle
TAPE_HALF = 0.045
FOOT_L, FOOT_W, MARGIN = _G['footprint_length'], _G['footprint_width'], 0.07
GAP_FLOOR = FOOT_W + 2 * MARGIN                 # 0.85
GROUND = (-12.0, 57.0, -21.5, 17.5)              # tape must stay inside
OB_ORANGE, OB_GREEN, OB_BROWN, OB_GREY, OB_TEAL, OB_PURPLE = (1.0, 0.55, 0.0), (0.15, 0.45, 0.20), (0.40, 0.25, 0.10), (0.45, 0.45, 0.48), (0.10, 0.55, 0.50), (0.50, 0.10, 0.60)
KINDS = {'cone': dict(kind='cyl', r=0.15, h=0.6, c=OB_ORANGE), 'barrel': dict(kind='cyl', r=0.25, h=0.9, c=OB_GREEN),
         'box': dict(kind='box', size=(0.5, 0.5, 0.5), c=OB_BROWN), 'box_big': dict(kind='box', size=(0.6, 0.6, 0.6), c=OB_GREY)}
TERRAIN_X0, TERRAIN_X1, TERRAIN_Y = 13.4, 29.5, -2.5
TERRAIN_WPS = [(13.4, -2.5, 'CP3a: Bridge Entry head-on to bridge and ramp'), (16.0, -2.5, 'CP3b: Bridge Deck Centre'),
               (18.0, -2.5, 'CP3c: Ramp Approach head-on, before the ramp foot at x=18.55'), (19.5, -2.5, 'CP3: Terrain Ramp Entry'),
               (21.0, -2.5, 'CP3d: Ramp Plateau Centre'), (23.7, -2.6, 'CP3e: Tunnel Entry ramp exit, on the tunnel centreline y=-2.6, mouth x=24.2, facing +x'),
               (26.5, -2.6, 'CP3f: Tunnel Centre walls y=-1.99 / -3.21'), (29.5, -2.6, 'CP3g: Tunnel Exit walls end x=28.8')]


class Path:
    def __init__(s):
        s.x, s.y, s.h, s.hw, s.s = [-1.2], [0.0], [0.0], [0.88], [0.0]    # tape starts 1.2 m behind the spawn pose (0, 0)
        s.pieces, s.auto, s.marks = [], [], {}          # pieces: (kind, s0, s1, hw0, hw1, R)

    def _push(s, x, y, h, hw):
        s.s.append(s.s[-1] + math.hypot(x - s.x[-1], y - s.y[-1])); s.x.append(x); s.y.append(y); s.h.append(h); s.hw.append(hw)

    def mark(s, name):
        s.marks[name] = s.s[-1]
        return s.s[-1]

    def S(s, L, hw0, hw1=None, auto=True):
        hw1 = hw0 if hw1 is None else hw1
        x0, y0, h0, s0 = s.x[-1], s.y[-1], s.h[-1], s.s[-1]
        n = max(1, math.ceil(L / STEP - 1e-9))
        for k in range(1, n + 1):
            f = k / n
            s._push(x0 + L * f * math.cos(h0), y0 + L * f * math.sin(h0), h0, hw0 + (hw1 - hw0) * f)
        s.pieces.append(('S', s0, s.s[-1], hw0, hw1, None))
        if auto:
            m = max(1, math.ceil(L / 5.0 - 1e-9))
            for k in range(1, m + 1):
                s.auto.append(s0 + L * k / m)
        return s

    def A(s, R, deg, hw, auto=True):
        sg = 1.0 if deg > 0 else -1.0
        x0, y0, h0, s0 = s.x[-1], s.y[-1], s.h[-1], s.s[-1]
        cx, cy = x0 - sg * R * math.sin(h0), y0 + sg * R * math.cos(h0)
        a0, th = math.atan2(y0 - cy, x0 - cx), math.radians(abs(deg))
        n = max(2, math.ceil(th * R / STEP - 1e-9))
        for k in range(1, n + 1):
            a = a0 + sg * th * k / n
            s._push(cx + R * math.cos(a), cy + R * math.sin(a), h0 + sg * th * k / n, hw)
        s.pieces.append(('A', s0, s.s[-1], hw, hw, R))
        if auto:
            lim = max(0.05, hw - TAPE_HALF - 0.437)
            step = min(math.radians(40.0), 2 * math.acos(max(-1.0, 1 - lim / R)), 4.0 / R)
            m = max(1, math.ceil(th / step - 1e-9))
            for k in range(1, m + 1):
                s.auto.append(s0 + (s.s[-1] - s0) * k / m)
        return s

    def SB(s, x1, y1, hw):
        """S-bend (two equal arcs, heading unchanged) to (x1, y1)."""
        x0, y0, h0 = s.x[-1], s.y[-1], s.h[-1]
        c, sn = math.cos(h0), math.sin(h0)
        dx, dy = (x1 - x0) * c + (y1 - y0) * sn, -(x1 - x0) * sn + (y1 - y0) * c
        th = 2.0 * math.atan2(abs(dy), dx)
        R = dx / (2.0 * math.sin(th))
        sg = 1.0 if dy > 0 else -1.0
        s.A(R, sg * math.degrees(th), hw).A(R, -sg * math.degrees(th), hw)
        assert math.hypot(s.x[-1] - x1, s.y[-1] - y1) < 0.02, (s.x[-1], s.y[-1], x1, y1)
        s.pieces[-1] = s.pieces[-1][:5] + (R,)
        return s

    def S_to(s, coord):
        """Straight (axis aligned heading) until x (east/west) or y (north/south) equals coord."""
        h = s.h[-1]
        L = abs(coord - (s.x[-1] if abs(math.sin(h)) < 0.5 else s.y[-1]))
        return L

    def pose(s, sv):
        i = int(np.searchsorted(s.s, sv))
        i = min(max(i, 1), len(s.s) - 1)
        f = (sv - s.s[i - 1]) / max(s.s[i] - s.s[i - 1], 1e-9)
        return (s.x[i - 1] + f * (s.x[i] - s.x[i - 1]), s.y[i - 1] + f * (s.y[i] - s.y[i - 1]), s.h[i], s.hw[i - 1] + f * (s.hw[i] - s.hw[i - 1]))


class Bench:
    def __init__(s, n, level, title, P, tunnel_w=None, bridge_w=None):
        s.n, s.level, s.title, s.P = n, level, title, P
        s.statics, s.movers, s.signs, s.bays, s.explicit, s.excl = [], [], [], [], [], []
        s.signal, s.lamp_target, s.tunnel_w, s.bridge_w = None, 'red', tunnel_w, bridge_w
        s.terrain = None
        s.gap_min = 1.0 if level != 'hard' else 0.95

    # ------------------------------------------------------------------ features (arclength s on the path)
    def obst(s, kind, sv, side, gap=1.0, name=None):
        """Object whose free gap to the tape inner edge on `side` ('L'/'R' of the travel direction) is `gap`."""
        x, y, h, hw = s.P.pose(sv)
        k = KINDS[kind]
        r = k.get('r', k.get('size', (0, 0))[0] / 2)
        inner = hw - TAPE_HALF
        c = (inner - gap - r) * (1 if side == 'L' else -1)
        ox, oy = x - c * math.sin(h), y + c * math.cos(h)
        o = dict(kind=kind, name=name or f'{ "cone" if kind == "cone" else "barrel" if kind == "barrel" else "crate"}_{len(s.statics) + 1}', x=ox, y=oy, s=sv, side=side, gap=gap, r=r, hw=hw,
                 other=2 * inner - gap - 2 * r, heading=h)
        s.statics.append(o)
        s.excl.append((sv - OB_WP_CLEAR, sv + OB_WP_CLEAR))
        return o

    def sign_metrics(s, sv, lat):
        """Placement numbers of a sign at path position sv, lat m right of the centre line (rules: SIGN_* constants)."""
        P = s.P
        Px, Py, Ph, Phw, Ps = (np.array(v) for v in (P.x, P.y, P.h, P.hw, P.s))
        if not (0.0 <= sv <= Ps[-1]):
            return dict(ok=False)
        x, y, h, hw = P.pose(sv)
        sx, sy = x - lat * math.sin(h), y + lat * math.cos(h)
        d_own = abs(sv - Ps)
        far = d_own > SIGN_OWN_S
        m = {}
        for nm, side in (('left', 1.0), ('right', -1.0)):
            tx, ty = Px - side * Phw * np.sin(Ph), Py + side * Phw * np.cos(Ph)
            dd = np.hypot(tx - sx, ty - sy)
            m[nm + ' own'] = float(dd[~far].min())
            m[nm + ' other'] = float(dd[far].min()) if far.any() else 99.0
        m['centre other'] = float(np.hypot(Px - sx, Py - sy)[far].min()) if far.any() else 99.0
        seg = [q for q in P.pieces if q[1] - 1e-6 <= sv <= q[2] + 1e-6]
        m['straight'] = bool(seg) and seg[0][0] == 'S'
        m['run_in'], m['run_out'] = 0.0, 0.0
        if seg:
            i = P.pieces.index(seg[0])
            a0, a1 = seg[0][1], seg[0][2]
            while i > 0 and P.pieces[i - 1][0] == 'S':
                i -= 1; a0 = P.pieces[i][1]
            j = P.pieces.index(seg[0])
            while j + 1 < len(P.pieces) and P.pieces[j + 1][0] == 'S':
                j += 1; a1 = P.pieces[j][2]
            m['run_in'] = sv - a0 if i > 0 else 99.0                       # the start of the course is not a bend
            m['run_out'] = a1 - sv if j + 1 < len(P.pieces) else 99.0
        if s.terrain and TERRAIN_X0 - 1.0 < sx < TERRAIN_X1 + 1.0 and abs(sy - TERRAIN_Y) < 3.0:
            m['straight'] = False                                          # bridge / ramp / tunnel spine
        m['lit'] = 0.4 * math.cos(h) - 0.25 * math.sin(h)          # sun (0.4, -0.25, -0.85) on the readable face (normal -x of the sign, yaw = lane heading h)
        m['ok'] = (m['straight'] and m['run_in'] >= SIGN_RUNIN_M and m['run_out'] >= SIGN_BEND_M and min(m['left other'], m['right other']) >= SIGN_TAPE_M
                   and m['centre other'] >= SIGN_CENTRE_M and m['right own' if lat < 0 else 'left own'] >= SIGN_OWN_TAPE_M and sv - SPAWN_S >= OB_START_M and m['lit'] >= SIGN_LIT_MIN)
        m['pos'] = (sx, sy)
        return m

    def sign(s, what, sv, lat=None):
        """Sign beside the lane: 1.25 m right of the centre line (the arena's sides: the speed sign right, the STOP sign head-on / left); on the LEFT
        when the right side is an island between legs. Snaps up to 60 m along the lane to the nearest spot that satisfies sign_metrics (straight, >= 3 m
        from both bends, outside the course); sign_metrics / --check report any sign that still fails."""
        sides = (lat,) if lat is not None else (-1.25, 1.25)
        want, pick = sv, None
        def free(c):                                             # clear of the other features along the lane
            return (all(abs(c - o['s']) >= SIGN_FEATURE_M for o in s.statics) and all(abs(c - b['s']) >= SIGN_FEATURE_M for b in s.bays) and all(abs(c - m['s']) >= 3.0 for m in s.movers)
                    and all(abs(c - g['s']) >= 6.0 for g in s.signs) and (s.signal is None or abs(c - s.signal['s']) >= SIGN_FEATURE_M))
        for k in range(0, 241):
            for c in ((want,) if k == 0 else (want + 0.25 * k, want - 0.25 * k)):
                for la in sides:
                    if free(c) and s.sign_metrics(c, la)['ok']:
                        pick = (c, la)
                        break
                if pick:
                    break
            if pick:
                break
        sv, lat = pick or (want, sides[0])
        x, y, h, hw = s.P.pose(sv)
        s.signs.append(dict(what=what, x=x - lat * math.sin(h), y=y + lat * math.cos(h), yaw=h, s=sv, hw=hw, wanted=want, lat=lat))

    def set_signal(s, sv, target, lat=-1.1):
        x, y, h, hw = s.P.pose(sv)
        assert abs(h) < 0.02, 'signal faces -X: east heading only'
        s.signal = dict(x=x - lat * math.sin(h), y=y + lat * math.cos(h), s=sv, hw=hw)
        s.lamp_target = target

    def bay(s, sv):
        x, y, h, hw = s.P.pose(sv)
        deg = round(math.degrees(h)) % 360
        deg = deg - 360 if deg > 180 else deg
        assert deg % 90 == 0, deg
        k = len(s.bays) + 1
        c, sn = math.cos(h), math.sin(h)
        pyl = {}
        for tag, (da, dl) in dict(fl=(0.8, 0.7), fr=(0.8, -0.7), rl=(-0.8, 0.7), rr=(-0.8, -0.7)).items():
            pyl[f'parking_pylon_{k}_{tag}'] = (x + c * da - sn * dl, y + sn * da + c * dl)
        a = s.P.pose(sv - 2.2)
        b = s.P.pose(sv + 2.5)
        s.bays.append(dict(k=k, x=x, y=y, yaw_deg=deg, s=sv, hw=hw, pylons=pyl))
        s.explicit += [(sv - 2.2, a[0], a[1], f'Parking Approach {k} yaw={deg}'), (sv, x, y, f'Parking Bay {k} yaw={deg}'), (sv + 2.5, b[0], b[1], f'Parking Exit {k}')]
        s.excl.append((sv - 2.7, sv + 3.0))

    def mover(s, sv, extra=0.6):
        x, y, h, hw = s.P.pose(sv)
        d = hw + extra
        nx, ny = -math.sin(h), math.cos(h)
        s.movers.append(dict(x0=x + d * nx, y0=y + d * ny, x1=x - d * nx, y1=y - d * ny, s=sv, hw=hw, h=h))

    # ------------------------------------------------------------------ route
    def finalize(s):
        P = s.P
        s0 = s.terrain
        wps = []                                         # (s, x, y, desc)
        for x, y, d in TERRAIN_WPS:
            wps.append((s0 + (x - TERRAIN_X0), x, y, d))
        fin_s = P.s[-1]
        keep_out = [(s0 - 0.5, s0 + (TERRAIN_X1 - TERRAIN_X0) + 0.5)] + s.excl
        for sv, x, y, d in s.explicit:
            wps.append((sv, x, y, d))
        n = 0
        for sv in P.auto:
            if sv > fin_s - 1.0 or any(a <= sv <= b for a, b in keep_out) or any(abs(sv - w[0]) < 1.0 for w in wps):
                continue
            x, y, _, _ = P.pose(sv)
            n += 1
            wps.append((sv, x, y, f'Leg {n}'))
        wps.sort(key=lambda w: w[0])
        x, y, _, _ = P.pose(fin_s)
        wps.append((fin_s, x, y, 'Finish: Home stop'))
        s.wps = wps
        s.final = (x, y)
        return wps

    def route_yaml(s):
        L = ['# PoC benchmark map %d (%s): generated by tools/sim/poc_maps.py. Route for task_state_machine_node route_file.' % (s.n, s.title), 'waypoints:']
        for _, x, y, d in s.wps:
            L.append(f'  - [{x:.3f}, {y:.3f}, "{d}"]')
        return '\n'.join(L) + '\n'

    # ------------------------------------------------------------------ geometry for tape / checks
    def arrays(s):
        P = s.P
        return np.array(P.x), np.array(P.y), np.array(P.h), np.array(P.hw), np.array(P.s)

    def tape_polys(s):
        x, y, h, hw, _ = s.arrays()
        left = list(zip(x - hw * np.sin(h), y + hw * np.cos(h)))
        right = list(zip(x + hw * np.sin(h), y - hw * np.cos(h)))
        return left, right

    def length(s):
        return s.P.s[-1]

    # ------------------------------------------------------------------ checks
    def check(s):
        P = s.P
        x, y, h, hw, sv = s.arrays()
        out, bad = [], []
        def line(t):
            out.append(t)
        def err(t):
            bad.append(t); out.append('  ERROR: ' + t)
        line(f'[map {s.n}] {s.level}: {s.title}; centre line {s.length():.1f} m')
        # bounds
        L, R = s.tape_polys()
        for pts in (L, R):
            a = np.array(pts)
            if a[:, 0].min() < GROUND[0] or a[:, 0].max() > GROUND[1] or a[:, 1].min() < GROUND[2] or a[:, 1].max() > GROUND[3]:
                err(f'tape leaves the ground box {GROUND}: x {a[:, 0].min():.1f}..{a[:, 0].max():.1f} y {a[:, 1].min():.1f}..{a[:, 1].max():.1f}')
        # self clearance between non-adjacent legs
        idx = np.arange(0, len(x), 3)
        dmin = 99.0
        for ii in idx:
            far = idx[np.abs(sv[idx] - sv[ii]) > 4.5 + math.pi * 1.0]
            if len(far) == 0:
                continue
            d = np.hypot(x[far] - x[ii], y[far] - y[ii]) - (hw[far] + hw[ii] + 2 * TAPE_HALF)
            dmin = min(dmin, float(d.min()))
        line(f'  lane-to-lane free ground (tape edge to tape edge, non-adjacent legs): min {dmin:.2f} m (need >= 0.6)')
        if dmin < 0.6:
            err('legs closer than 0.6 m')
        # terrain keep-out for everything except the spine
        t0 = s.terrain
        t1 = t0 + (TERRAIN_X1 - TERRAIN_X0)
        for i in range(len(x)):
            if t0 - 3.5 <= sv[i] <= t1 + 3.5:
                continue
            dx = max(14.0 - x[i], 0, x[i] - 29.0)
            dy = max(-3.4 - y[i], 0, y[i] + 1.7)
            if math.hypot(dx, dy) < hw[i] + 0.5:
                err(f'lane at ({x[i]:.1f},{y[i]:.1f}) too close to the bridge / ramp / tunnel block'); break
        # tight lanes and bends
        for kind, a0, a1, w0, w1, Rr in P.pieces:
            if max(w0, w1) < 0.84 and not (t0 - 0.1 <= a0 <= t1):
                if kind == 'A':
                    if Rr < 3.0:
                        err(f'tight lane (hw {w0}) in a R {Rr:.2f} bend')
                    line(f'  tight arc: hw {w0:.2f} (lane {2 * w0:.2f} m) R {Rr:.2f} m >= 3 ok')
            if kind == 'A':
                sweep = math.hypot(Rr + FOOT_W / 2, FOOT_L / 2) - (Rr - FOOT_W / 2)
                inner_w = 2 * (min(w0, w1) - TAPE_HALF) - 0.14
                ok = sweep <= inner_w
                line(f'  bend R {Rr:5.2f} m lane {2 * w0:.2f} m: body sweep {sweep:.2f} m vs inner width - 0.14 = {inner_w:.2f} m ' + ('ok' if ok else 'FAIL'))
                if not ok:
                    err(f'bend sweep R {Rr:.2f}')
        tights = [(a0, a1, w0, w1) for kind, a0, a1, w0, w1, Rr in P.pieces if kind == 'S' and min(w0, w1) < 0.84 and not (t0 - 0.1 <= a0 <= t1) and w0 == w1]
        for a0, a1, w0, w1 in tights:
            line(f'  tight straight: s {a0:.1f}..{a1:.1f} m, lane {2 * w0:.2f} m, side slack per side {w0 - TAPE_HALF - FOOT_W / 2:.3f} m (no obstacle inside)')
            if 2 * w0 < 1.19:
                err('tight lane below 1.2 m')
            if any(a0 - 0.5 <= o['s'] <= a1 + 0.5 for o in s.statics) or any(a0 - 0.5 <= m['s'] <= a1 + 0.5 for m in s.movers):
                err('obstacle / mover inside a tight stretch')
        # turn-on-the-spot waypoints need >= 1.44 m lane
        for sv_, x_, y_, d in s.wps:
            if re.search(r'Bridge Entry|Tunnel Entry|Parking Approach|Parking Bay', d):
                w = P.pose(sv_)[3]
                if 2 * w < 1.44:
                    err(f'turn on the spot in a {2 * w:.2f} m lane at {d}')
        # obstacles
        prev = None
        for o in sorted(s.statics, key=lambda q: q['s']):
            ok = o['hw'] >= 0.85 and o['gap'] >= s.gap_min and o['gap'] >= GAP_FLOOR
            line(f'  {o["name"]:9s} {o["kind"]:6s} at ({o["x"]:.2f},{o["y"]:.2f}) lane {2 * o["hw"]:.2f} m: free gap {o["gap"]:.2f} m on the {o["side"]} side (floor {GAP_FLOOR:.3f}, margin {o["gap"] - GAP_FLOOR:+.3f}), other side {o["other"]:.2f} m ' + ('ok' if ok else 'FAIL'))
            if not ok:
                err(f'{o["name"]} gap / lane')
            d0 = o['s'] - SPAWN_S
            seg = [q for q in P.pieces if q[1] - 1e-6 <= o['s'] - OB_STRAIGHT_BEFORE_M and q[2] + 1e-6 >= o['s']]
            straight_ok = bool(seg) and seg[0][0] == 'S' and min(seg[0][3:5]) >= 0.85
            line(f'    start distance {d0:.1f} m (>= {OB_START_M}), straight full-width lane for the {OB_STRAIGHT_BEFORE_M} m before it: {straight_ok}')
            if d0 < OB_START_M:
                err(f'{o["name"]} only {d0:.1f} m from the start')
            if not straight_ok:
                err(f'{o["name"]}: no {OB_STRAIGHT_BEFORE_M} m straight lane before it')
            near = [w for w in s.wps if abs(w[0] - o['s']) < OB_WP_CLEAR - 1e-6 and not w[3].startswith('CP3')]
            line(f'    nearest waypoint along the lane: {min(abs(w[0] - o["s"]) for w in s.wps):.1f} m (>= {OB_WP_CLEAR})')
            if near:
                err(f'{o["name"]}: waypoint {near[0][3]} within {OB_WP_CLEAR} m along the lane')
            if prev is not None and o['s'] - prev['s'] < 3.0 and abs(o['s'] - prev['s']) > 0.01:
                err(f'{o["name"]} only {o["s"] - prev["s"]:.1f} m after {prev["name"]} (chicane spacing >= 3.0)')
            prev = o
            for sv_, x_, y_, d in s.wps:                      # waypoint keep-out 0.7 m hull-to-point
                dd = math.hypot(x_ - o['x'], y_ - o['y']) - o['r']
                if dd < 0.7 and not d.startswith('CP3'):
                    err(f'waypoint "{d}" only {dd:.2f} m from {o["name"]}')
        # movers
        for m in s.movers:
            ok = abs(math.sin(m['h'])) < 1e-6 or abs(math.cos(m['h'])) < 1e-6
            line(f'  mover at s {m["s"]:.1f}: straight lane {2 * m["hw"]:.2f} m, patrol ({m["x0"]:.2f},{m["y0"]:.2f})-({m["x1"]:.2f},{m["y1"]:.2f}) ends outside the tape; speed 0.4 m/s (harness) ' + ('ok' if ok else 'FAIL'))
            seg = [p for p in P.pieces if p[1] - 0.1 <= m['s'] <= p[2] + 0.1]
            if not (seg and seg[0][0] == 'S' and min(seg[0][3], seg[0][4]) >= 0.85):
                err('mover not on a full-width straight')
            # user 2026-12-05: bends do not combine with movers. Straight run-in >= MOVER_RUN_IN_M (see it, stop, watch),
            # run-out >= MOVER_RUN_OUT_M to the next arc or the course end (dash clear), never on the bridge / ramp / tunnel spine.
            prev_arc = max((p[2] for p in P.pieces if p[0] == 'A' and p[2] <= m['s'] + 1e-6), default=0.0)
            next_arc = min((p[1] for p in P.pieces if p[0] == 'A' and p[1] >= m['s'] - 1e-6), default=P.s[-1])
            in_spine = s.terrain is not None and s.terrain - 1.0 <= m['s'] <= s.terrain + (TERRAIN_X1 - TERRAIN_X0) + 1.0
            line(f'    run-in {m["s"] - prev_arc:.1f} m (>= {MOVER_RUN_IN_M}), run-out {next_arc - m["s"]:.1f} m (>= {MOVER_RUN_OUT_M}), spine {in_spine}')
            if m['s'] - prev_arc < MOVER_RUN_IN_M or next_arc - m['s'] < MOVER_RUN_OUT_M or in_spine:
                err('mover too close to a bend (or on the spine)')
        # bays
        for b in s.bays:
            a, z = b['s'] - 3.0, b['s'] + 3.0
            inside = [p for p in P.pieces if p[1] <= a + 1e-6 and p[2] >= z - 1e-6]
            ok = bool(inside) and inside[0][0] == 'S' and min(inside[0][3:5]) >= 0.87
            line(f'  bay {b["k"]} heading {b["yaw_deg"]:4d} deg at ({b["x"]:.2f},{b["y"]:.2f}): 1.6 x 1.4 m, on a straight full-width lane for s {a:.1f}..{z:.1f} ' + ('ok' if ok else 'FAIL'))
            if not ok:
                err('bay not on a straight 1.76 m lane')
        if len(s.bays) < 2:
            err('fewer than 2 bays')
        # signs / signal on straights
        for sg in s.signs:
            m = s.sign_metrics(sg['s'], sg['lat'])
            line(f'  sign {sg["what"]} at ({sg["x"]:.2f},{sg["y"]:.2f}) heading {math.degrees(sg["yaw"]):.0f} deg, {"right" if sg["lat"] < 0 else "LEFT"} of the centre line, s {sg["s"]:.1f} (wanted {sg.get("wanted", sg["s"]):.1f}): straight run-in {m["run_in"]:.1f} (>= {SIGN_RUNIN_M}) / run-out {m["run_out"]:.1f} m (>= {SIGN_BEND_M}), '
                 f'own tape {m["right own" if sg["lat"] < 0 else "left own"]:.2f} m (>= {SIGN_OWN_TAPE_M}), sun on face {m["lit"]:.2f} (>= {SIGN_LIT_MIN}), other legs: tape {min(m["left other"], m["right other"]):.2f} m (>= {SIGN_TAPE_M}), centre line {m["centre other"]:.2f} m (>= {SIGN_CENTRE_M}) ' + ('ok' if m['ok'] else 'FAIL'))
            for what_, items, gap in (('obstacle', s.statics, SIGN_FEATURE_M), ('bay', s.bays, SIGN_FEATURE_M), ('mover', s.movers, 3.0)):
                for o in items:
                    if abs(sg['s'] - o['s']) < gap:
                        err(f'sign {sg["what"]} at s {sg["s"]:.1f} only {abs(sg["s"] - o["s"]):.1f} m along the lane from a {what_} (>= {gap})')
            if s.signal and abs(sg['s'] - s.signal['s']) < SIGN_FEATURE_M:
                err(f'sign {sg["what"]} at s {sg["s"]:.1f} only {abs(sg["s"] - s.signal["s"]):.1f} m from the signal')
            if not m['ok']:
                err(f'sign {sg["what"]} at s {sg["s"]:.1f}: needs a straight section >= {SIGN_BEND_M} m from both bends, outside the course (no island between legs: other legs >= {SIGN_CENTRE_M} m, tape >= {SIGN_TAPE_M} m), >= {SIGN_OWN_TAPE_M} m from its own tape')
        if s.signal:
            line(f'  signal at ({s.signal["x"]:.2f},{s.signal["y"]:.2f}) facing -X, lane heading +x; lamp offset aims at {s.lamp_target}')
        line(f'  waypoints {len(s.wps)}; features: statics {len(s.statics)}, movers {len(s.movers)}, bays {len(s.bays)}, signs {len(s.signs)}')
        return out, bad

    # ------------------------------------------------------------------ world
    def lamp_offset(s):
        """Seconds into the lamp cycle (red 10 s, green 20 s, amber 3 s) at which the cycle starts once the rover is lamp_near() from the signal."""
        return dict(red=0.0, green=0.0, amber=30.0)[s.lamp_target]   # a 'green' map: RED then GREEN (s2b), so it starts red too

    def lamp_near(s):
        """Rover-to-signal distance (m) that starts the lamp cycle (s9_mission S9_LAMP_NEAR). The state machine acts on a lamp inside 3.0 m; RED
        (10 s) starts 4.5 m out so the rover reads it for a few seconds before it holds; AMBER (3 s) starts 2.8 m out so it is read inside 3.0 m."""
        return dict(red=4.5, green=4.5, amber=2.8)[s.lamp_target]

    def world_text(s):
        a = open(V.ARENA).read()
        base_mover = a[slice(*V._blk(a, 'dynamic_obstacle'))]
        stop_blk, speed_blk = a[slice(*V._blk(a, 'stop_sign'))], a[slice(*V._blk(a, 'speed_limit_sign'))]
        for m in re.findall(r'<model name="((?:course_tape_|carpet_|twotape_|cone_|barrel_|crate_|payload_|parking_pylon|sign_turn)[^"]*|decision_signpost|branch_divider|underpass|slick_tile_zone|rough_patch|stop_sign|speed_limit_sign|dynamic_obstacle)">', a):
            a = V._remove(a, m)
        extra = ''
        # tape
        L, R = s.tape_polys()
        lines = ['    <model name="poc_tape">', '      <static>true</static>', f'      <pose>0 0 {gct.TAPE_Z} 0 0 0</pose>', '      <link name="l">']
        for side, poly, col in (('left_yellow', L, gct.YELLOW), ('right_white', R, gct.WHITE)):
            for i, (cx, cy, yaw, ln) in enumerate(gct._boxes_leg(None, poly)):
                lines.append(f'        <visual name="{side}_{i:03d}"><pose>{cx:.4f} {cy:.4f} 0 0 0 {yaw:.5f}</pose><geometry><box><size>{ln:.4f} {gct.TAPE_W} {gct.TAPE_T}</size></box></geometry>'
                             f'<material><diffuse>{col}</diffuse></material></visual>')
        lines += ['      </link>', '    </model>']
        extra += '\n'.join(lines) + '\n'
        for o in s.statics:
            k = KINDS[o['kind']]
            if k['kind'] == 'cyl':
                extra += V._static_model(o['name'], 'cyl', o['x'], o['y'], k['c'], r=k['r'], h=k['h'])
            else:
                extra += V._static_model(o['name'], 'box', o['x'], o['y'], k['c'], size=k['size'])
        for b in s.bays:
            for nm, (px, py) in b['pylons'].items():
                extra += (f'    <model name="{nm}"><static>true</static><pose>{px:.3f} {py:.3f} 0.25 0 0 0</pose><link name="l"><collision name="c"><geometry><cylinder><radius>0.04</radius><length>0.5</length></cylinder></geometry></collision>'
                          f'<visual name="v"><geometry><cylinder><radius>0.04</radius><length>0.5</length></cylinder></geometry><material><diffuse>1 1 0 1</diffuse></material></visual></link></model>\n')
        def place(blk, name, old, x, y, yaw):
            blk = blk.replace(f'<model name="{old}">', f'<model name="{name}">')
            i = blk.index('<pose>') + 6
            j = blk.index('</pose>', i)
            v = blk[i:j].split()
            return blk[:i] + f'{x:.3f} {y:.3f} {v[2]} 0 0 {yaw:.5f}' + blk[j:]
        for k, sg in enumerate(s.signs, 1):
            if sg['what'] == 'stop':
                extra += '    ' + place(stop_blk, f'stop_sign_{k}', 'stop_sign', sg['x'], sg['y'], sg['yaw']).strip() + '\n'
            else:
                blk = speed_blk.replace('sign_speed_20.png', f'sign_speed_{sg["what"]}.png')
                extra += '    ' + place(blk, f'speed_limit_sign_{k}', 'speed_limit_sign', sg['x'], sg['y'], sg['yaw']).strip() + '\n'
        for k, m in enumerate(s.movers, 1):
            nm = 'dynamic_obstacle' if k == 1 else f'dynamic_obstacle_{k}'
            extra += '    ' + V._mover(base_mover, nm, m['x0'], m['y0'], m['x1'], m['y1'], 12.0, 0.2, 0.7, OB_PURPLE if k == 1 else OB_TEAL).strip() + '\n'
        a = V._edit(a, 'ground_plane', lambda b: b.replace('<size>62 26</size>', '<size>74 42</size>'))
        k_ = a.rindex('</world>')
        a = a[:k_] + extra + a[k_:]
        # signal and finish marker
        sx, sy = s.signal['x'], s.signal['y']
        for nm, (px, pz) in dict(traffic_signal=(sx, None), traffic_signal_light_red=(sx - 0.125, None), traffic_signal_light_amber=(sx, None), traffic_signal_light_green=(sx, None)).items():
            a = V._edit(a, nm, lambda b, px=px: V._move_blk(b, px, sy))
        a = V._edit(a, 'finish_zone_marker', lambda b: V._move_blk(b, s.final[0], s.final[1]))
        if s.bridge_w:
            w = s.bridge_w
            def br(b):
                b = b.replace('3.0 1.2 0.15', f'3.0 {w:.3f} 0.15').replace('0.86 1.2 0.06', f'0.86 {w:.3f} 0.06')
                return b.replace('<pose>0 0.65 0.11', f'<pose>0 {w / 2 + 0.05:.3f} 0.11').replace('<pose>0 -0.65 0.11', f'<pose>0 {-w / 2 - 0.05:.3f} 0.11')
            a = V._edit(a, 'narrow_bridge', br)
        if s.tunnel_w:
            w = s.tunnel_w
            a = V._edit(a, 'tunnel_wall_left', lambda b: b.replace('26.5 -1.915', f'26.5 {-2.6 + w / 2 + 0.075:.4f}'))
            a = V._edit(a, 'tunnel_wall_right', lambda b: b.replace('26.5 -3.285', f'26.5 {-2.6 - w / 2 - 0.075:.4f}'))
            a = V._edit(a, 'tunnel_roof', lambda b: b.replace('4.6 1.52 0.1', f'4.6 {w + 0.3:.3f} 0.1'))
        return a

    def png(s, path):
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from matplotlib.patches import Circle, Rectangle, Polygon
        fig, ax = plt.subplots(figsize=(14, 7), dpi=70)
        ax.add_patch(Rectangle((-8.5, -15), 62, 26, fc=(0.35, 0.55, 0.35), ec='k'))
        L, R = s.tape_polys()
        ax.plot(*zip(*L), color='#e6c800', lw=1.6); ax.plot(*zip(*R), color='w', lw=1.6)
        x, y, *_ = s.arrays(); ax.plot(x, y, color='k', lw=0.4, ls=':')
        ax.add_patch(Rectangle((14.15, -3.1), 3.7, 1.2, fc='#8a5a30', alpha=0.8)); ax.add_patch(Rectangle((18.55, -3.25), 4.9, 1.5, fc='#aaaaaa', alpha=0.8))
        ax.add_patch(Rectangle((24.2, -3.36), 4.6, 1.52, fc='#444444', alpha=0.8))
        for o in s.statics:
            k = KINDS[o['kind']]
            if k['kind'] == 'cyl':
                ax.add_patch(Circle((o['x'], o['y']), k['r'], fc=k['c'], ec='k'))
            else:
                ax.add_patch(Rectangle((o['x'] - k['size'][0] / 2, o['y'] - k['size'][1] / 2), k['size'][0], k['size'][1], fc=k['c'], ec='k'))
        for b in s.bays:
            for px, py in b['pylons'].values():
                ax.add_patch(Circle((px, py), 0.08, fc='yellow', ec='k'))
            ax.annotate(f'bay{b["k"]} {b["yaw_deg"]}', (b['x'], b['y']), fontsize=8, color='w', xytext=(3, 8), textcoords='offset points')
        for sg in s.signs:
            ax.plot(sg['x'], sg['y'], 's', color='red' if sg['what'] == 'stop' else 'blue', ms=7); ax.annotate(sg['what'], (sg['x'], sg['y']), fontsize=7, xytext=(3, 3), textcoords='offset points')
        ax.plot(s.signal['x'], s.signal['y'], '^', color='orange', ms=9); ax.annotate('signal ' + s.lamp_target, (s.signal['x'], s.signal['y']), fontsize=7, xytext=(3, 3), textcoords='offset points')
        for m in s.movers:
            ax.plot([m['x0'], m['x1']], [m['y0'], m['y1']], 'm--', lw=2)
        ax.plot([w[1] for w in s.wps], [w[2] for w in s.wps], '.', color='cyan', ms=4)
        ax.plot(0, 0, 'g>', ms=10); ax.plot(*s.final, 'r*', ms=12)
        ax.set_aspect('equal'); ax.set_xlim(-9, 54); ax.set_ylim(-15.5, 11.5)
        ax.set_title(f'PoC map {s.n} ({s.level}): {s.title}  length {s.length():.0f} m', fontsize=10)
        fig.tight_layout(); fig.savefig(path); plt.close(fig)


# ============================================================================================================== the six maps
def _spine(P, hw=0.88):
    """Bridge, ramp, tunnel straight on y = -2.5 (the Path must be at (13.4, -2.5) heading east)."""
    assert abs(P.x[-1] - TERRAIN_X0) < 1e-3 and abs(P.y[-1] - TERRAIN_Y) < 1e-3 and abs(P.h[-1]) < 1e-6, (P.x[-1], P.y[-1], P.h[-1])
    s0 = P.mark('terrain')
    P.S(TERRAIN_X1 - TERRAIN_X0, hw, auto=False)
    return s0


def pre_sbend(P, x_s, hw_tight, obst_len):
    P.S(obst_len, 0.88)
    P.S(2.0, 0.88, hw_tight)
    P.SB(10.2, -2.5, hw_tight)
    P.S(2.0, hw_tight, 0.88)
    P.S(TERRAIN_X0 - P.x[-1], 0.88)


def pre_south_loop(P, r, hw_t):
    """start east, right 90 to the south, long south straight, left 90 to the east, left 90 to the north, right 90 to the east at the spine."""
    P.S(3.0, 0.88)
    P.A(r, -90, 0.88)                                    # heading south at x = 3 + r
    xs = P.x[-1]
    P.S(4.5, 0.88)
    P.mark('south0')
    P.S(4.0, 0.88, hw_t); P.S(2.0, hw_t, 0.88)
    P.A(r, 90, 0.88)                                     # east
    xe = (TERRAIN_X0 - r) - r - P.x[-1]                  # leave room for: left 90 (north), 1.0 north, right 90 to the spine
    P.S(max(xe, 0.1), 0.88)
    P.A(r, 90, 0.88)                                     # north
    need = (TERRAIN_Y - r) - P.y[-1]                     # the right-turn start y
    P.S(need, 0.88)
    P.A(r, -90, 0.88)                                    # east at (x + r, y + r)


def map1():
    P = Path()
    P.S(3.0, 0.88)
    P.S(2.0, 0.88, 0.70)
    P.SB(10.5, -2.5, 0.70)
    P.S(1.6, 0.70, 0.88)
    P.S(TERRAIN_X0 - P.x[-1], 0.88)
    B = Bench(1, 'easy', 'S-bend into the spine, tight lane after the tunnel, signal (red), 2 bays (south, west), STOP + speed 30, cone + barrel', P)
    B.terrain = _spine(P)
    P.S(6.5, 0.88); P.mark('cone')
    P.S(2.0, 0.88, 0.70); P.mark('sig')
    P.S(5.0, 0.70)
    P.S(2.0, 0.70, 0.88)
    P.S(1.0, 0.88)
    P.A(2.0, -90, 0.88); P.mark('south')
    P.S(8.5, 0.88)
    P.A(2.0, -90, 0.88); P.mark('west')
    P.S(13.0, 0.88)
    P.A(2.0, -90, 0.88)
    P.S(5.0, 0.88)
    m = P.marks
    B.obst('cone', m['cone'] - 2.5, 'R', 1.0)
    B.sign('30', 39.0)   # was s 4.5: lit straights only (SIGN_LIT_MIN): inside the first S-bend (no 3 m straight)
    B.set_signal(m['sig'] + 3.5, 'red')
    B.bay(m['south'] + 4.5)
    B.sign('stop', 32.5)   # was west+2.0 (west-heading leg: face away from the sun): at the bend exit the sign was in view for 1 s (poc_bench 2026-12-05); needs a straight run-in
    B.obst('barrel', m['west'] + 4.0, 'L', 1.0)
    B.bay(m['west'] + 9.0)
    return B


def map2():
    P = Path()
    pre_south_loop(P, 1.5, 0.70)
    B = Bench(2, 'easy', 'south U-loop with four 90 deg R1.5 bends, tight lane, north / south bays, signal (amber), 1 slow mover, speed 20', P)
    B.terrain = _spine(P)
    P.S(4.0, 0.88)
    P.A(3.0, 90, 0.88)                                  # north
    P.mark('bayN')
    P.S(7.5, 0.88)
    P.A(1.5, -90, 0.88)                                 # east
    P.S(1.0, 0.88); P.mark('sig')
    P.S(12.0, 0.88)                                    # 12 m: mover band 8 m after the bend, 5 m before the next (user 2026-12-05)
    P.A(1.5, -90, 0.88)                                 # south
    P.mark('bayS')
    P.S(7.5, 0.88)
    P.S(3.0, 0.88, 0.70)
    P.S(4.0, 0.70)
    m = P.marks
    B.obst('cone', m['south0'] - 1.0, 'L', 1.0)
    B.sign('20', 96.0)
    B.bay(m['bayN'] + 3.6)
    B.set_signal(m['sig'] + 1.5, 'amber')
    B.mover(m['sig'] + 7.0)
    B.bay(m['bayS'] + 3.6)
    return B


def map3():
    P = Path()
    P.S(8.0, 0.88); P.mark('chic')
    P.SB(TERRAIN_X0, TERRAIN_Y, 0.88)
    B = Bench(3, 'medium', 'S-bend, obstacle straight (box / barrel / cone chicane 3 m apart, STOP, signal green), right U-bend, west bay, tight lane, left 90, south bay, mover', P)
    B.terrain = _spine(P)
    P.S(1.5, 0.88); P.mark('obs')
    P.S(12.5, 0.88)
    P.A(1.8, -180, 0.88)
    P.mark('west')
    P.S(11.0, 0.88)
    P.S(2.0, 0.88, 0.70)
    P.S(4.0, 0.70)
    P.S(2.0, 0.70, 0.88)
    P.A(2.0, 90, 0.88)
    P.mark('bayS')
    P.S(7.5, 0.88)
    m = P.marks
    B.sign('30', 32.6)
    B.set_signal(m['obs'] + 1.8, 'green')
    B.obst('box', m['obs'] + 4.0, 'L', 1.0)
    B.obst('barrel', m['obs'] + 7.0, 'R', 1.0)
    B.obst('cone', m['obs'] + 10.0, 'L', 1.0)
    B.sign('stop', 79.5)
    B.bay(m['west'] + 3.5)
    B.mover(m['west'] + 9.0)
    B.bay(m['bayS'] + 3.6)
    return B


def map4():
    P = Path()
    pre_south_loop(P, 1.5, 0.70)
    B = Bench(4, 'medium', 'south loop with a barrel, east bay, S-bend up, box + speed 50, left 90, north bay + STOP, signal (red), mover', P)
    B.terrain = _spine(P)
    P.S(1.5, 0.88); P.mark('sig'); P.mark('bayE')
    P.S(7.0, 0.88)
    P.S(2.0, 0.88)
    P.SB(P.x[-1] + 6.0, TERRAIN_Y + 2.5, 0.88)
    P.mark('obs')
    P.S(6.0, 0.88)
    P.A(2.0, 90, 0.88)
    P.mark('bayN')
    P.S(10.0, 0.88)
    P.A(1.5, 90, 0.88)
    P.mark('mvW')
    P.S(9.0, 0.88)                                     # 9 m west straight: mover 6.5 m after the bend (user 2026-12-05: no mover near a bend)
    P.S(2.0, 0.88, 0.70)
    P.S(4.0, 0.70)
    m = P.marks
    B.obst('barrel', m['south0'] - 1.0, 'R', 1.0)
    B.set_signal(m['sig'] + 0.8, 'red')
    B.bay(m['bayE'] + 3.5)
    B.sign('50', 11.5)
    B.obst('box', m['obs'] + 3.0, 'R', 1.0)
    B.sign('stop', 59.8)   # was bayN+1.2: right after the bend, no straight run-in (poc_bench 2026-12-05)
    B.bay(m['bayN'] + 4.0)
    B.mover(m['mvW'] + 6.5)
    return B


def map5():
    P = Path()
    P.S(3.0, 0.88)
    P.A(1.5, 90, 0.88)
    P.S(0.5, 0.88)
    P.A(1.5, -90, 0.88)
    P.S(1.0, 0.88)
    P.SB(TERRAIN_X0, TERRAIN_Y, 0.88)
    B = Bench(5, 'hard', 'jog + steep S-bend, 3-object chicane, R1.35 right U-bend, west bay / south bay, tight 1.24 m lane, 1 mover, signal (red), STOP, tunnel 1.14 m', P, tunnel_w=1.14)
    B.terrain = _spine(P)
    P.S(2.0, 0.88); P.mark('sig'); P.mark('chic')
    P.S(14.0, 0.88)
    P.A(1.35, -180, 0.88)
    P.mark('mvA')
    P.S(16.0, 0.88)                                    # 16 m: mover 15 m after the U-bend (user 2026-12-05)
    P.S(2.0, 0.88, 0.62)
    P.S(4.0, 0.62)
    P.S(2.0, 0.62, 0.88)
    P.A(1.5, 90, 0.88)                                  # south
    P.mark('bayS')
    P.S(7.5, 0.88)
    m = P.marks
    B.set_signal(m['sig'] + 0.8, 'red')
    B.obst('box', m['chic'] + 2.5, 'L', 0.95)
    B.obst('barrel', m['chic'] + 5.5, 'R', 0.95)
    B.obst('cone', m['chic'] + 8.5, 'L', 0.95)
    B.sign('stop', 88.5)
    B.mover(m['mvA'] + 15.0)
    B.sign('30', 48.4)
    B.bay(m['mvA'] + 8.5)
    B.bay(m['bayS'] + 3.6)
    return B


def map6():
    P = Path()
    pre_south_loop(P, 1.2, 0.62)
    B = Bench(6, 'hard', 'south loop with R1.2 bends, 3-object slalom, R1.35 left U-bend, 3 bays (east, west, north), tight 1.24 m lane, 2 movers, signal (amber), bridge 1.1 m, tunnel 1.12 m',
              P, tunnel_w=1.12, bridge_w=1.1)
    B.terrain = _spine(P)
    P.S(1.5, 0.88); P.mark('sig'); P.mark('bayE')
    P.S(17.5, 0.88)
    P.A(1.35, 180, 0.88)                                # left U: head west on y = 0.2
    P.mark('mvA')
    P.S(16.0, 0.88)                                    # 16 m: mover 15 m after the U-bend (user 2026-12-05)
    P.S(2.0, 0.88, 0.62)
    P.S(4.0, 0.62)
    P.S(2.0, 0.62, 0.88)
    P.A(1.5, -90, 0.88)                                 # north
    P.mark('bayN')
    P.S(14.5, 0.88)                                    # 14.5 m: 2nd mover 10 m after the bend, 4.5 m before the end
    m = P.marks
    B.obst('barrel', m['south0'] - 1.0, 'R', 0.95)
    B.set_signal(m['sig'] + 0.5, 'amber')
    B.bay(m['bayE'] + 3.3)
    B.obst('cone', m['bayE'] + 8.5, 'L', 0.95)
    B.obst('box', m['bayE'] + 11.5, 'R', 0.95)
    B.obst('cone', m['bayE'] + 14.5, 'L', 0.95)
    B.sign('stop', 59.3)
    B.mover(m['mvA'] + 15.0)
    B.sign('50', 11.0)
    B.bay(m['mvA'] + 8.5)
    B.mover(m['bayN'] + 10.0)
    B.bay(m['bayN'] + 3.6)
    return B


MAPS = {1: map1, 2: map2, 3: map3, 4: map4, 5: map5, 6: map6}


def build(n):
    B = MAPS[n]()
    B.finalize()
    return B


def paths(n):
    return dict(world=os.path.join(WORLDS, f'poc_bench_{n}.sdf'), route=os.path.join(ROUTES, f'poc_bench_{n}.yaml'), landmarks=os.path.join(ROUTES, f'poc_bench_{n}_landmarks.yaml'))


def write(B):
    import subprocess
    p = paths(B.n)
    os.makedirs(ROUTES, exist_ok=True)
    open(p['world'], 'w').write(B.world_text())
    open(p['route'], 'w').write(B.route_yaml())
    subprocess.run([sys.executable, os.path.join(ROOT, 'tools', 'geometry', 'gen_landmark_map.py'), p['world'], p['landmarks']], check=True, stdout=subprocess.DEVNULL)
    return p


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--check', action='store_true'); ap.add_argument('--write', action='store_true'); ap.add_argument('--png')
    ap.add_argument('ids', nargs='*', type=int)
    a = ap.parse_args()
    ids = a.ids or list(MAPS)
    rc = 0
    for n in ids:
        B = build(n)
        out, bad = B.check()
        if a.check or not (a.write or a.png):
            print('\n'.join(out))
        rc |= 1 if bad else 0
        if a.write:
            import xml.etree.ElementTree as ET
            p = write(B)
            ET.parse(p['world'])
            print(f'map {n}: wrote {os.path.relpath(p["world"], ROOT)} (parses), {os.path.relpath(p["route"], ROOT)}, landmarks; lamp offset {B.lamp_offset()} s')
        if a.png:
            os.makedirs(a.png, exist_ok=True)
            B.png(os.path.join(a.png, f'poc_bench_{n}.png'))
    print('CHECK ' + ('FAILED' if rc else 'PASSED'))
    return rc


if __name__ == '__main__':
    sys.exit(main())
