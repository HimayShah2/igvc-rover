#!/usr/bin/env python3
"""Fast 2D course simulator (no Gazebo): ONE taped course with checkpoints, one section per test situation.

Runs the REAL nodes in one process, called directly (no spinning, no DDS traffic between them):
  lidar_obstacle_node -> dynamic_obstacle_node -> local_planner_node  (+ planner's own /scan, /pose, /imu, lane cue, tape points)
with a fake clock, a unicycle rover (acceleration limited like the Gazebo drive), a 2D ray-cast LiDAR (160 deg, 178 rays, like the
URDF sensor), round obstacles and movers, two tape lines 1.76 m apart, a lane cue and tape points from the camera view.

What it is NOT: no camera image (the lane cue and tape points are computed from the geometry, with occlusion by obstacles), no wheel
slip, no localization error unless --drift is given (the planner gets the true pose). Use Gazebo for the final check.

Each section ends at a checkpoint on the centre line. The planner gets the next checkpoint as /target_waypoint. A section passes when
the checkpoint is reached (0.35 m, true pose) before its timeout, with no contact and no lane excursion beyond its limit. A failed or
timed-out section puts the rover at the start of the next one, so one failure does not hide the rest.

Usage:
  python3 tools/sim2d/course_sim.py                 # seed 0, prints one line per section, writes a PNG
  python3 tools/sim2d/course_sim.py --seeds 20      # 20 randomized courses, pass rate per section
  python3 tools/sim2d/course_sim.py --group sharp   # static obstacles in sharp turns (R1.5 U, R2.5, R3), left and right, 5 placements each
  python3 tools/sim2d/course_sim.py --group static  # all static-obstacle path groups; or one of: static_straight static_gentle
                                                    # static_medium static_sbend static_chicane static_serpentine (each ~3-6 min, seed 0)
  (group sections may carry a 'via' list: checkpoints on the centre line, taken in order, so the rover cannot cut a corner to a far goal)
  python3 tools/sim2d/course_sim.py --only patrol   # sections whose name contains 'patrol'
  options: --out DIR (PNG + JSON), --drift 0.02 (along-track pose scale error), --params name:=value ... (planner overrides)
"""
import argparse
import json
import math
import os
import random
import sys
import time

import numpy as np

HALF_LANE = 0.88          # tape centre lines from the lane centre (planner lane_half_width)
FOOT_L, FOOT_W = 0.954, 0.733
LIDAR_X = 0.425
LIDAR_FOV = 1.39626       # +- rad (URDF)
LIDAR_N = 178
LIDAR_MAX = 12.0
CAM_X = (0.5, 2.6)        # m ahead of base_link where the camera sees tape (default suite)
CAM_X_REAL = (1.15, 2.41)  # group runs: the real camera ground window (only the outer tape of a R1.5 bend is inside it)
CUE_SIGMA = (0.03, 0.03)  # group runs: noise on the lane cue (offset m, heading rad); the cue is still computed from the true centre line
CAM_HFOV = 1.229
GOAL_TOL = 0.35
DT = 0.02                 # physics step (s)
ACC_LIN, ACC_ANG = 2.5, 3.0   # Gazebo diff-drive limits (rover.urdf.xacro)


# ------------------------------------------------------------------ course
class Course:
    """Centre line from segments: ('S', length) or ('A', radius, signed angle rad: + = left turn)."""

    def __init__(self, segs, step=0.05):
        x, y, h = 0.0, 0.0, 0.0
        pts = [(x, y, h)]
        for sg in segs:
            if sg[0] == 'S':
                n = max(1, int(round(sg[1] / step)))
                for _ in range(n):
                    x += step * math.cos(h); y += step * math.sin(h); pts.append((x, y, h))
            else:
                r, ang = sg[1], sg[2]
                n = max(1, int(round(abs(ang) * r / step)))
                dh = ang / n
                for _ in range(n):
                    h += dh / 2; x += step * math.cos(h); y += step * math.sin(h); h += dh / 2; pts.append((x, y, h))
        self.p = np.array(pts)
        self.step = step
        self.length = (len(pts) - 1) * step

    def at(self, s, d=0.0):
        i = int(max(0, min(len(self.p) - 1, round(s / self.step))))
        x, y, h = self.p[i]
        return x - d * math.sin(h), y + d * math.cos(h), h

    def project(self, x, y, hint=None):
        """(s, d, heading) of the nearest centre-line point; d + = left."""
        if hint is None:
            lo, hi = 0, len(self.p)
        else:
            i0 = int(round(hint / self.step)); lo, hi = max(0, i0 - 80), min(len(self.p), i0 + 80)
        seg = self.p[lo:hi]
        k = int(np.argmin((seg[:, 0] - x) ** 2 + (seg[:, 1] - y) ** 2))
        px, py, h = seg[k]
        d = -(x - px) * math.sin(h) + (y - py) * math.cos(h)
        return (lo + k) * self.step, d, h


# ------------------------------------------------------------------ sections
def sections(rng, group='default'):
    """(name, segments, obstacles, movers, timeout_s, lane_limit). Obstacles: (s, d, r) relative to the section start.
    Movers: dict(wps=[(s, d), ...], v, loop, r). Randomized a little per seed."""
    j = lambda a: rng.uniform(-a, a)
    vs = lambda v: v * rng.uniform(0.85, 1.15)
    if group != 'default':
        return group_sections(rng, group)
    return [
        ('warmup straight', [('S', 6.0)], [], [], 30, 0.0),
        # Cone on the centre line removed (user 2026-12-04): no legal gap (rover + margin wider than either side), out of scope.
        # Tight gaps instead: the free side is HALF_LANE + d - r = 0.93 m (+-0.02) for a 0.873 m need (0.733 m + 2 x 0.07 m margin).
        # The rover must pass without touching the tape (lane_limit 0).
        ('tight gap: cone 0.2 m left', [('S', 10.0)], [(4.0, 0.20 + j(0.02), 0.15)], [], 60, 0.0),
        ('tight gap: cone 0.2 m right', [('S', 10.0)], [(4.0, -0.20 + j(0.02), 0.15)], [], 60, 0.0),
        # S9 e36 (2026-12-04 Gazebo: wedged at the 2nd cone): 3-cone weave, +-0.35 m, 1.6 m apart, free side 1.08 m each
        ('slalom e36', [('S', 10.0)], [(2.4, 0.35, 0.15), (4.0, -0.35, 0.15), (5.6, 0.35, 0.15)], [], 70, 0.0),
        ('cone 0.3 m left', [('S', 10.0)], [(4.0, 0.30 + j(0.05), 0.15)], [], 60, 0.0),
        ('two cones alternate', [('S', 12.0)], [(4.0, 0.30, 0.15), (7.5, -0.30, 0.15)], [], 70, 0.0),
        ('parked right in lane', [('S', 10.0)], [(5.0, -0.55 + j(0.05), 0.25)], [], 60, 0.0),
        ('crossing mover', [('S', 12.0)], [], [dict(wps=[(6.0, 2.0), (6.0, -2.5)], v=vs(0.4), loop=False, r=0.25)], 70, 0.0),
        ('head-on mover', [('S', 14.0)], [], [dict(wps=[(11.0, -0.55), (5.0, -0.55)], v=vs(0.4), loop=False, r=0.25)], 80, 0.0),
        ('same-direction mover', [('S', 14.0)], [], [dict(wps=[(3.0, 0.55), (12.0, 0.55)], v=vs(0.3), loop=False, r=0.25)], 120, 0.0),
        ('patrol 0.4 m/s', [('S', 12.0)], [], [dict(wps=[(6.0, 2.0), (6.0, -1.4)], v=vs(0.4), loop=True, r=0.25)], 120, 0.0),
        ('curve left + cone', [('S', 2.0), ('A', 6.0, math.pi / 2), ('S', 3.0)], [(6.0, 0.30, 0.15)], [], 80, 0.0),
        # movers on straight sections only (user 2026-12-04); the curve stays, without its crossing mover
        ('curve right', [('S', 2.0), ('A', 5.0, -math.pi / 2), ('S', 3.0)], [], [], 80, 0.0),
        # S9 L2 right U-turn (2026-12-04 Gazebo e37: stalled at the apex, then cut over the inner tape): centre-line radius 1.5 m
        ('U-turn right R1.5', [('S', 2.0), ('A', 1.5, -math.pi), ('S', 3.0)], [], [], 80, 0.0),
        # patrol 0.8 m/s removed (user 2026-12-04): faster than the rover's 0.6 m/s, out of scope
    ]

GROUPS = ('sharp', 'static_straight', 'static_gentle', 'static_medium', 'static_sbend', 'static_chicane', 'static_serpentine')


def clear_via(via, obs, gap=1.3):
    """Checkpoints are only a route marker: one that sits within `gap` m (along the path) of an obstacle is moved to just past it, because
    a rover that must stop 0.35 m (goal tolerance) short of a checkpoint cannot reach one that lies inside the obstacle's footprint
    keep-out (footprint 0.954 m long + 0.07 m margin). The obstacle itself never moves."""
    out = []
    for v in via:
        for so, _, _ in obs:
            if abs(so - v) < gap:
                v = so + gap
        out.append(v)
    return out


def turn_cases(rng, tag, R, ang, seq=False):
    """One static obstacle on a single turn of radius R (rad angle ang), left and right, lead-in 3 m, tail 3 m.
    A checkpoint ('via') sits on the centre line at the turn exit, so the rover cannot cut across the corner to a far goal.
    Lateral offset d + = left of the centre line; the inside of a left turn is +d, of a right turn -d.
    Legal gap (free width beside the obstacle; tape centre lines at +-0.88 m): cone r 0.15 at |d| 0.20 -> 0.88 + 0.20 - 0.15 = 0.93 m;
    box r 0.25 at |d| 0.28 on the outside -> 0.88 + 0.28 - 0.25 = 0.91 m. The rover needs 0.733 + 2 x 0.07 = 0.873 m."""
    j = lambda a: rng.uniform(-a, a)
    LEAD, TAIL = 3.0, 3.0
    L = R * ang
    out = []
    for sgn, name in ((1.0, 'left'), (-1.0, 'right')):
        segs = [('S', LEAD), ('A', R, sgn * ang), ('S', TAIL)]
        ins, outs = sgn, -sgn
        apex = LEAD + L / 2
        cases = [
            ('no obstacle (control)', []),
            ('inside apex', [(apex + j(0.2), ins * (0.20 + j(0.02)), 0.15)]),
            ('outside apex', [(apex + j(0.2), outs * (0.20 + j(0.02)), 0.15)]),
            ('after exit', [(LEAD + L + 0.6 + j(0.1), ins * (0.20 + j(0.02)), 0.15)]),
            ('before entry', [(LEAD - 0.6 + j(0.1), ins * (0.20 + j(0.02)), 0.15)]),
            ('box outside r0.25', [(apex + j(0.2), outs * (0.28 + j(0.02)), 0.25)]),
        ]
        if seq:
            # opposite sides 3.0 m apart: the rover (0.954 m long, forward-only skid-steer path) needs a 0.8 m lateral shift between the two
            # keep-out zones (each cone's s +- (0.15 + 0.07 + 0.477) m), i.e. spacing - 1.4 m of travel; 1.6 m spacing leaves 0.2 m = impossible
            cases.append(('two cones in sequence', [(LEAD + L / 3 + j(0.1), ins * (0.20 + j(0.02)), 0.15),
                                                    (LEAD + L / 3 + 3.0 + j(0.1), outs * (0.20 + j(0.02)), 0.15)]))
        for cn, obs in cases:
            out.append((f'{tag} {name} {cn}', segs, obs, [], 120, 0.0, clear_via([LEAD + L], obs)))
    return out


def static_sections(rng, kind):
    j = lambda a: rng.uniform(-a, a)
    c = lambda s, d: (s + j(0.1), d + j(0.02), 0.15)
    if kind == 'sharp':
        out = []
        for R, ang, tag in ((1.5, math.pi, 'sharp U R1.5'), (2.5, math.pi / 2, 'sharp R2.5'), (3.0, math.pi / 2, 'sharp R3')):
            out += turn_cases(rng, tag, R, ang)
        return out
    if kind == 'static_pref':
        # owner 2026-12-19, avoid_side_preference: a thin pole centred on a straight lane (true d -0.10: the pole is sensed near the lane centre, the lane cue carries about +0.1 m of offset). Both sides are equal (0.84 m each; legal with safety_margin 0.05: 0.733 + 0.10 = 0.833 m; the default keep-out
        # is 0.873 m), so the preferred side decides.
        return [('straight cone centred', [('S', 12.0)], [(6.0, -0.10, 0.04)], [], 70, 0.2)]
    if kind == 'static_cubes':
        # owner 2026-12-20, mirror S course: THREE 20 x 20 x 20 cm cubes in the 1.76 m lane (circle r 0.14 = half diagonal, conservative).
        # Same side: the open side gap is 0.88 + (0.25 - 0.14) = 0.99 m for a rover that needs 0.873 m. Alternating at 1.0 m spacing: keep-out along
        # the lane per cube = 0.14 + 0.07 + 0.477 = 0.69 m, so 1.0 m leaves 0.3 m of travel for a 0.5 m lateral shift (probably a physical limit).
        S = [('S', 12.0)]
        return [('three cubes same side 0.8 m apart', S, [(4.0 + j(0.1), 0.25, 0.14), (4.8 + j(0.1), 0.25, 0.14), (5.6 + j(0.1), 0.30, 0.14)], [], 80, 0.0),
                ('three cubes alternating 1.0 m apart', S, [(4.0 + j(0.1), 0.25, 0.14), (5.0 + j(0.1), -0.25, 0.14), (6.0 + j(0.1), 0.25, 0.14)], [], 90, 0.0)]
    if kind == 'static_gentle':
        return turn_cases(rng, 'gentle R6', 6.0, math.pi / 2, seq=True)
    if kind == 'static_medium':
        return turn_cases(rng, 'medium R3.5', 3.5, math.pi / 2, seq=True)
    if kind == 'static_straight':
        # gaps: cone r 0.15 at |d| 0.20 -> 0.93 m; box r 0.25 at |d| 0.28 -> 0.91 m
        S = [('S', 12.0)]
        return [('straight box left', S, [(6.0 + j(0.3), 0.28 + j(0.02), 0.25)], [], 70, 0.0),
                ('straight cone right near start', S, [c(1.5, -0.20)], [], 70, 0.0),
                # OUT OF SCOPE (physical limit): opposite cones 1.6 m apart. Keep-out along the lane per cone = 0.15 (cone) + 0.07 (margin)
                # + 0.477 (half footprint length) = 0.70 m, so 1.6 m leaves 1.6 - 1.4 = 0.2 m of free travel. The rover centre must be at
                # d <= -0.39 beside cone 1 and d >= +0.39 beside cone 2 (0.20 -+ 0.15 -+ 0.07 -+ 0.367): a 0.77 m lateral shift in 0.2 m.
                # A forward arc of radius r_min = v/w = 0.6/1.4 = 0.43 m needs 2 r sin(theta) = 0.86 m (theta 84 deg) for it, so >= 2.3 m
                # spacing is the least a forward path can do; 3.0 m (1.6 m travel, arc radius ~1.0 m) is used for the in-scope case.
                # Only an in-place rotate / sideways / rotate manoeuvre could pass 1.6 m, and its 0.60 m swing circle crosses the tape.
                ('straight two cones 1.6 m [OUT OF SCOPE: physical limit]', S, [c(4.0, 0.20), c(5.6, -0.20)], [], 70, 0.0),
                ('straight two cones in sequence 3 m', S, [c(4.0, 0.20), c(7.0, -0.20)], [], 80, 0.0),
                ('straight cone near goal', S, [c(10.8, 0.20)], [], 70, 0.0)]
    if kind == 'static_sbend':
        # S-bend R3.5: left 70 deg then right 70 deg, no link. Each arc 4.28 m; inflection at lead + 4.28.
        R, a = 3.5, math.radians(70)
        L = R * a
        lead = 3.0
        out = []
        for sgn, nm in ((1.0, 'left-right'), (-1.0, 'right-left')):
            segs = [('S', lead), ('A', R, sgn * a), ('A', R, -sgn * a), ('S', 3.0)]
            via = [lead + L, lead + 2 * L]
            cases = [('no obstacle (control)', []), ('cone at inflection', [c(lead + L, sgn * 0.20)]),
                     ('cone at inflection other side', [c(lead + L, -sgn * 0.20)])]
            if sgn > 0:
                cases += [('cone inside 1st apex', [c(lead + L / 2, sgn * 0.20)]),
                          ('cone outside 2nd apex', [c(lead + 1.5 * L, sgn * 0.20)]),
                          ('box outside 1st apex', [(lead + L / 2 + j(0.2), -sgn * (0.28 + j(0.02)), 0.25)]),
                          ('cone after exit', [c(lead + 2 * L + 0.6, sgn * 0.20)])]
            for cn, obs in cases:
                out.append((f'S-bend R3.5 {nm} {cn}', segs, obs, [], 120, 0.0, clear_via(via, obs)))
        return out
    if kind == 'static_chicane':
        # chicane: left 60 deg, 0.6 m link, right 60 deg, R3.5. Arc 3.67 m.
        R, a, link = 3.5, math.radians(60), 0.6
        L = R * a
        lead = 3.0
        segs = [('S', lead), ('A', R, a), ('S', link), ('A', R, -a), ('S', 3.0)]
        via = [lead + L, lead + L + link + L]
        cases = [('no obstacle (control)', []), ('cone in link', [c(lead + L + link / 2, 0.20)]),
                 ('cone in link other side', [c(lead + L + link / 2, -0.20)]),
                 ('cone inside 1st apex', [c(lead + L / 2, 0.20)]),
                 ('cone outside 2nd apex', [c(lead + L + link + L / 2, 0.20)]),
                 ('box outside 1st apex', [(lead + L / 2 + j(0.2), -(0.28 + j(0.02)), 0.25)]),
                 ('two cones in sequence', [c(lead + L / 2, 0.20), c(lead + L + link + L / 2, -0.20)])]
        return [(f'chicane R3.5 {cn}', segs, obs, [], 120, 0.0, clear_via(via, obs)) for cn, obs in cases]
    if kind == 'static_serpentine':
        # 2 alternating U-turns R1.5, rows 3.0 m apart (centre to centre = 2 R). Edge gap between rows 3.0 - 1.76 = 1.24 m.
        R = 1.5
        L = R * math.pi
        lead, mid = 3.0, 4.0
        segs = [('S', lead), ('A', R, math.pi), ('S', mid), ('A', R, -math.pi), ('S', 3.0)]
        s1, s2 = lead + L, lead + L + mid + L
        via = [s1, s1 + mid, s2]
        cases = [('no obstacle (control)', []), ('cone inside 1st U apex', [c(lead + L / 2, 0.20)]),
                 ('cone outside 1st U apex', [c(lead + L / 2, -0.20)]),
                 ('cone inside 2nd U apex', [c(s1 + mid + L / 2, -0.20)]),
                 ('cone on middle row', [c(s1 + mid / 2, 0.20)]),
                 ('box outside 2nd U apex', [(s1 + mid + L / 2 + j(0.2), 0.28 + j(0.02), 0.25)])]
        return [(f'serpentine R1.5 {cn}', segs, obs, [], 200, 0.0, clear_via(via, obs)) for cn, obs in cases]
    raise ValueError(kind)


def group_sections(rng, group):
    kinds = GROUPS if group == 'static' else (group,)
    out = [('warmup straight', [('S', 6.0)], [], [], 30, 0.0)]
    for k in kinds:
        out += static_sections(rng, k)
    return out


def mover_pos(m, t):
    wps = m['wps'] + ([m['wps'][0]] if m['loop'] else [])
    if len(wps) == 1:
        return wps[0]
    segl = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(wps[:-1], wps[1:])]
    tot = sum(segl)
    dist = (m['v'] * t) % tot if m['loop'] else min(m['v'] * t, tot)
    for (a, b), L in zip(zip(wps[:-1], wps[1:]), segl):
        if dist <= L:
            f = dist / L if L > 0 else 0.0
            return a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])
        dist -= L
    return wps[-1]


# ------------------------------------------------------------------ geometry helpers
def foot_corners(x, y, h):
    c, s = math.cos(h), math.sin(h)
    return [(x + c * a - s * b, y + s * a + c * b) for a, b in ((FOOT_L / 2, FOOT_W / 2), (FOOT_L / 2, -FOOT_W / 2),
                                                              (-FOOT_L / 2, -FOOT_W / 2), (-FOOT_L / 2, FOOT_W / 2))]


def foot_circle_gap(x, y, h, cx, cy, r):
    c, s = math.cos(h), math.sin(h)
    lx, ly = c * (cx - x) + s * (cy - y), -s * (cx - x) + c * (cy - y)
    dx, dy = max(abs(lx) - FOOT_L / 2, 0.0), max(abs(ly) - FOOT_W / 2, 0.0)
    return math.hypot(dx, dy) - r


def raycast(ox, oy, ang, circles):
    """Ranges from (ox, oy) along world angles ang (array) to circles [(x, y, r)]."""
    rng = np.full(ang.shape, np.inf)
    dx, dy = np.cos(ang), np.sin(ang)
    for cx, cy, r in circles:
        fx, fy = ox - cx, oy - cy
        b = fx * dx + fy * dy
        cc = fx * fx + fy * fy - r * r
        disc = b * b - cc
        ok = disc >= 0
        t = -b - np.sqrt(np.where(ok, disc, 0.0))
        hit = ok & (t > 0)
        rng = np.where(hit & (t < rng), t, rng)
    return rng


# ------------------------------------------------------------------ simulator
class Sim:
    def __init__(self, seed, only=None, drift=0.0, params=(), verbose=False, group='default'):
        self.rng = random.Random(seed)
        secs = sections(self.rng, group)
        if only:
            secs = [secs[0]] + [s for s in secs if only.lower() in s[0].lower()]
        segs, self.secs, s0 = [], [], 0.0
        for sc in secs:
            name, sg, obs, mov, tmo, lim = sc[:6]
            via = sc[6] if len(sc) > 6 else []
            tmp = Course(sg)
            self.secs.append(dict(name=name, s0=s0, s1=s0 + tmp.length, obs=obs, mov=mov, tmo=tmo, lim=lim, via=via))
            segs += sg
            s0 += tmp.length
        segs.append(('S', 4.0))               # run-out after the last checkpoint
        self.course = Course(segs)
        self.static = []
        self.real_cam = group != 'default'
        self.isolate = group != 'default'      # group runs: a case sees only its own obstacle (the next case's cone is not in the LiDAR view)
        for sc in self.secs:
            sc['static'] = []
            for s, d, r in sc['obs']:
                x, y, _ = self.course.at(sc['s0'] + s, d)
                self.static.append((x, y, r))
                sc['static'].append((x, y, r))
        self.drift = drift
        self.verbose = verbose
        self.trace = bool(os.environ.get('COURSE_TRACE'))
        self._make_nodes(params)

    # ---- nodes
    def _make_nodes(self, params):
        import rclpy
        from rclpy.parameter import Parameter
        os.environ.setdefault('ROS_DOMAIN_ID', '91')       # keep any accidental DDS traffic away from running sims
        if not rclpy.ok():
            rclpy.init(args=['--ros-args', '--log-level', 'debug' if self.verbose else 'error'])
        from igvc_perception.lidar_obstacle_node import LidarObstacleNode
        from igvc_perception.dynamic_obstacle_node import DynamicObstacleNode
        from igvc_planning.local_planner_node import LocalPlannerNode
        self.t = 0.0
        sim = self

        class _Now:
            @property
            def nanoseconds(self):
                return int(sim.t * 1e9)

        class _Clock:
            def now(self):
                return _Now()

        self.lidar, self.dyn, self.plan = LidarObstacleNode(), DynamicObstacleNode(), LocalPlannerNode()
        for n in (self.lidar, self.dyn, self.plan):
            n.get_clock = lambda: _Clock()
            if not self.verbose:
                n.get_logger().set_level(40)
        # the 2D course sim exists to test movers: switch the mover logic on (movers_enabled defaults to false; a movers_enabled:= entry in params wins)
        for n_ in (self.dyn, self.plan):
            n_.set_parameters([Parameter('movers_enabled', value=True)])
        ov = []
        for p in params:
            k, v = p.split(':=', 1)
            try:
                v = json.loads(v)
            except ValueError:
                pass
            ov.append(Parameter(k, value=v))
        if ov:
            self.plan.set_parameters(ov)
            self.dyn.set_parameters([q for q in ov if q.name == 'movers_enabled'])
        self.lidar.obs_pub.publish = lambda m: (self.dyn.obs_callback(m), self.plan.obs_cb(m))
        self.dyn.dyn_pub.publish = lambda m: self.plan.dyn_cb(m)
        self.cmd = (0.0, 0.0)
        self.plan.cmd_pub.publish = lambda m: setattr(self, 'cmd', (m.linear.x, m.angular.z))

    def close(self):
        for n in (self.lidar, self.dyn, self.plan):
            try:
                n.destroy_node()
            except Exception:
                pass

    # ---- messages
    def _stamp(self, msg):
        msg.header.stamp.sec = int(self.t)
        msg.header.stamp.nanosec = int((self.t - int(self.t)) * 1e9)

    def _pose_msg(self):
        from geometry_msgs.msg import PoseStamped
        m = PoseStamped(); m.header.frame_id = 'odom'; self._stamp(m)
        x, y = self.x, self.y
        if self.drift:
            x, y = self.ex, self.ey
        m.pose.position.x, m.pose.position.y = x, y
        m.pose.orientation.z, m.pose.orientation.w = math.sin(self.h / 2), math.cos(self.h / 2)
        return m

    def _scan(self, circles):
        from sensor_msgs.msg import LaserScan
        ox, oy = self.x + LIDAR_X * math.cos(self.h), self.y + LIDAR_X * math.sin(self.h)
        rel = np.linspace(-LIDAR_FOV, LIDAR_FOV, LIDAR_N)
        r = raycast(ox, oy, rel + self.h, circles)
        r = r + np.random.normal(0.0, 0.01, r.shape)
        m = LaserScan(); m.header.frame_id = 'lidar_link'; self._stamp(m)
        m.angle_min, m.angle_max = -LIDAR_FOV, LIDAR_FOV
        m.angle_increment = float(rel[1] - rel[0])
        m.range_min, m.range_max = 0.15, LIDAR_MAX
        m.ranges = [float(v) if np.isfinite(v) and v < LIDAR_MAX else float('inf') for v in r]
        return m

    def _occluded(self, px, py, circles):
        """Camera ray from the rover to world point (px, py) passes through an obstacle."""
        ox, oy = self.x, self.y
        dx, dy = px - ox, py - oy
        L = math.hypot(dx, dy)
        if L < 1e-6:
            return False
        ux, uy = dx / L, dy / L
        for cx, cy, r in circles:
            t = (cx - ox) * ux + (cy - oy) * uy
            if 0 < t < L and abs(-(cx - ox) * uy + (cy - oy) * ux) < r + 0.05:
                return True
        return False

    def _camera(self, circles):
        """Lane cue (Vector3) and tape points (PointCloud2 or None), from the geometry, tape hidden behind obstacles."""
        from geometry_msgs.msg import Vector3
        c, s = math.cos(self.h), math.sin(self.h)
        tan = math.tan(CAM_HFOV / 2)
        cx0, cx1 = CAM_X_REAL if self.real_cam else CAM_X
        pts, seen = [], 0
        s_now = self.s
        for side in (1.0, -1.0):
            for ds in np.arange(-0.5, 3.5, 0.1):
                wx, wy, _ = self.course.at(s_now + ds, side * HALF_LANE)
                bx, by = c * (wx - self.x) + s * (wy - self.y), -s * (wx - self.x) + c * (wy - self.y)
                if cx0 <= bx <= cx1 and abs(by) <= bx * tan and not self._occluded(wx, wy, circles):
                    pts.append((float(bx), float(by), 0.0)); seen += 1
        # cue: lane centre offset / heading error at the rover; confidence from how much tape is visible
        _, d, hl = self.course.project(self.x, self.y, self.s)
        herr = math.atan2(math.sin(self.h - hl), math.cos(self.h - hl))
        conf = min(1.0, seen / (24.0 * (cx1 - cx0) / (CAM_X[1] - CAM_X[0])))   # same confidence for the same fraction of the window
        if self.real_cam:
            d += np.random.normal(0.0, CUE_SIGMA[0]); herr += np.random.normal(0.0, CUE_SIGMA[1])
        cue = Vector3(x=float(d), y=float(herr), z=float(conf))
        cloud = None
        if conf >= 0.35 and pts:
            from sensor_msgs_py import point_cloud2
            from std_msgs.msg import Header
            hdr = Header(frame_id='base_link'); hdr.stamp.sec = int(self.t); hdr.stamp.nanosec = int((self.t - int(self.t)) * 1e9)
            cloud = point_cloud2.create_cloud_xyz32(hdr, pts)
        return cue, cloud

    # ---- run
    def place(self, s):
        self.x, self.y, self.h = self.course.at(s, 0.0)
        self.ex, self.ey = self.x, self.y
        self.v = self.w = 0.0
        self.s = s
        self.cmd = (0.0, 0.0)

    def run(self):
        from geometry_msgs.msg import PoseStamped
        from sensor_msgs.msg import Imu
        imu = Imu(); imu.orientation.w = 1.0
        self.place(0.0)
        traj, results = [], []
        for k, sc in enumerate(self.secs):
            if k > 0 and results and not results[-1]['passed']:
                self.place(sc['s0'])                         # failed section: restart at this section's start
            goals = [self.course.at(sc['s0'] + v, 0.0)[:2] for v in sc['via']] + [self.course.at(sc['s1'], 0.0)[:2]]
            gi = 0
            gx, gy = goals[0]
            wp = PoseStamped(); wp.header.frame_id = 'odom'; wp.pose.position.x, wp.pose.position.y = gx, gy
            t0 = self.t
            movers = [dict(m, wps=[(sc['s0'] + a, b) for a, b in m['wps']]) for m in sc['mov']]
            res = dict(section=sc['name'], passed=False, reached=False, contact_s=0.0, min_clr=9.0, lane_out=0.0, time=0.0)
            step = 0
            while self.t - t0 < sc['tmo']:
                ts = self.t - t0
                mc = []
                for m in movers:
                    ms, md = mover_pos(m, ts)
                    mx, my, _ = self.course.at(ms, md)
                    mc.append((mx, my, m['r']))
                circles = (sc['static'] if self.isolate else self.static) + mc
                if step % 5 == 0:                                       # 10 Hz: sensors and planner
                    wp.header.stamp.sec = int(self.t)
                    pm = self._pose_msg()
                    self.plan.pose_cb(pm); self.dyn.pose_callback(pm)
                    self.plan.imu_cb(imu)
                    sm = self._scan(circles)
                    self.lidar.scan_callback(sm); self.plan.scan_cb(sm)
                    cue, cloud = self._camera(circles)
                    self.plan.lane_cb(cue)
                    if cloud is not None:
                        self.plan.tape_cb(cloud)
                    self.plan.wp_cb(wp)
                    self.plan.plan_step()
                # physics: unicycle with acceleration limits, 500 ms command watchdog not needed (planner runs every 0.1 s)
                tv, tw = self.cmd
                self.v += max(-ACC_LIN * DT, min(ACC_LIN * DT, tv - self.v))
                self.w += max(-ACC_ANG * DT, min(ACC_ANG * DT, tw - self.w))
                self.h += self.w * DT
                self.x += self.v * DT * math.cos(self.h); self.y += self.v * DT * math.sin(self.h)
                self.ex += self.v * DT * (1.0 + self.drift) * math.cos(self.h); self.ey += self.v * DT * (1.0 + self.drift) * math.sin(self.h)
                self.s, _, _ = self.course.project(self.x, self.y, self.s)
                self.t += DT
                step += 1
                # judge
                gap = min([foot_circle_gap(self.x, self.y, self.h, *c) for c in circles] + [9.0])
                res['min_clr'] = min(res['min_clr'], gap)
                if gap <= 0.0:
                    res['contact_s'] += DT
                out = max(abs(self.course.project(cx, cy, self.s)[1]) for cx, cy in foot_corners(self.x, self.y, self.h)) - HALF_LANE
                res['lane_out'] = max(res['lane_out'], out)
                if step % 10 == 0:
                    dd_ = self.course.project(self.x, self.y, self.s)[1]
                    res['d_min'], res['d_max'] = min(res.get('d_min', 9.0), dd_), max(res.get('d_max', -9.0), dd_)   # side the rover passed on (+ = left)
                if self.trace and step % 250 == 0:
                    ss, dd, _ = self.course.project(self.x, self.y, self.s)
                    print(f"    t={ts:5.1f} s={ss - sc['s0']:5.2f} d={dd:+.2f} v={self.v:.2f} cmd=({self.cmd[0]:.2f},{self.cmd[1]:+.2f}) gap={gap:.2f}", flush=True)
                if step % 10 == 0:
                    traj.append((self.x, self.y, k, gap <= 0.0, out > sc['lim'] + 1e-3))
                if math.hypot(gx - self.x, gy - self.y) < GOAL_TOL:
                    if gi == len(goals) - 1:
                        res['reached'] = True
                        break
                    gi += 1
                    gx, gy = goals[gi]
                    wp.pose.position.x, wp.pose.position.y = gx, gy
            res['time'] = self.t - t0
            res['lane_out'] = max(0.0, res['lane_out'])
            res['passed'] = bool(res['reached'] and res['contact_s'] == 0.0 and res['lane_out'] <= sc['lim'] + 1e-3)
            res['movers_end'] = [self.course.at(*mover_pos(m, self.t - t0)) for m in movers]
            results.append(res)
            print(f"  {'PASS' if res['passed'] else 'FAIL'} {sc['name']:30s} reached={res['reached']} contact={res['contact_s']:.1f}s "
                  f"min_clr={res['min_clr']:.2f} lane_out={res['lane_out']:.2f} t={res['time']:.0f}s", flush=True)
        self.traj = traj
        return results

    def plot(self, path, results):
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(16, 10))
        for side, col in ((1, 'gold'), (-1, 'deepskyblue')):
            tp = np.array([self.course.at(s, side * HALF_LANE)[:2] for s in np.arange(0, self.course.length, 0.1)])
            ax.plot(tp[:, 0], tp[:, 1], color=col, lw=2)
        for x, y, r in self.static:
            ax.add_patch(plt.Circle((x, y), r, color='orange'))
        for sc, res in zip(self.secs, results):
            gx, gy, _ = self.course.at(sc['s1'])
            ax.plot(gx, gy, 'o', color='green' if res['passed'] else 'red', ms=10)
            ax.annotate(f"{sc['name']}\n{'PASS' if res['passed'] else 'FAIL'}", (gx, gy), fontsize=7)
            for m in sc['mov']:
                w = np.array([self.course.at(sc['s0'] + a, b)[:2] for a, b in m['wps']])
                ax.plot(w[:, 0], w[:, 1], ':', color='purple')
        tr = np.array([(a, b) for a, b, *_ in self.traj])
        bad = np.array([q[3] or q[4] for q in self.traj])
        if len(tr):
            ax.plot(tr[:, 0], tr[:, 1], '-', color='black', lw=1)
            if bad.any():
                ax.plot(tr[bad, 0], tr[bad, 1], 'x', color='red', ms=4)
        ax.set_aspect('equal'); ax.grid(alpha=0.3)
        fig.tight_layout(); fig.savefig(path, dpi=90); plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', type=int, default=1)
    ap.add_argument('--seed0', type=int, default=0)
    ap.add_argument('--only', default=None)
    ap.add_argument('--group', default='default', help="'default', 'static' or one of GROUPS (static obstacles on path types)")
    ap.add_argument('--drift', type=float, default=0.0)
    ap.add_argument('--params', nargs='*', default=[])
    ap.add_argument('--out', default='/tmp/claude-1000/course_sim')
    ap.add_argument('--verbose', action='store_true')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    table = {}
    all_res = []
    for sd in range(a.seed0, a.seed0 + a.seeds):
        np.random.seed(sd)
        w0 = time.time()
        sim = Sim(sd, a.only, a.drift, a.params, a.verbose, a.group)
        res = sim.run()
        sim.plot(os.path.join(a.out, f'course_seed{sd}.png'), res)
        sim.close()
        all_res.append(dict(seed=sd, results=res))
        line = ' '.join('P' if r['passed'] else 'F' for r in res)
        print(f'seed {sd}: {line}   ({time.time() - w0:.0f} s wall)', flush=True)
        for r in res:
            t = table.setdefault(r['section'], [0, 0, []])
            t[0] += r['passed']; t[1] += 1
            if not r['passed']:
                why = []
                if not r['reached']: why.append('not reached')
                if r['contact_s'] > 0: why.append(f"contact {r['contact_s']:.1f}s")
                if r['lane_out'] > 1e-3: why.append(f"lane_out {r['lane_out']:.2f}")
                t[2].append(f"s{sd}:" + ','.join(why))
    print('\nsection                         pass  failures')
    for k, (p, n, why) in table.items():
        print(f'{k:30s} {p:3d}/{n:<3d} {"; ".join(why[:4])}')
    with open(os.path.join(a.out, 'results.json'), 'w') as f:
        json.dump(all_res, f, indent=1, default=float)
    print(f'\nPNGs and results.json in {a.out}')


if __name__ == '__main__':
    main()
