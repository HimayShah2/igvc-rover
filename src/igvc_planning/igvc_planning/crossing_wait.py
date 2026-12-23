"""Wait-and-dash for movers that cross the rover's path (user design 2026-12-05). No ROS imports: unit-tested on its own.

Flow (one CrossingWait per planner):
  IDLE   no crossing mover ahead.
  WATCH  a mover whose path crosses the rover's path (any angle except along the lane) is seen ahead: the rover stops before its
         band (the planner keeps the band shut) and observes with the rover STILL. Seen to move while the rover is still ->
         CONFIRMED (WAIT). Not moving while the rover is still -> STATIC: it is dropped from the movers, the planner proceeds and
         treats it as a static obstacle.
  WAIT   the period / patrol ends are learned (estimate_patrol: robust, ends from the observed extremes of the mover along its axis). Dash trigger: the mover has
         just left the rover's path corridor (+ DASH_DELAY_S) AND dash_clear() says it cannot be back in the band before the rover's
         footprint has left it. Else wait for the next pass.
  (A mover with `unsure` set - direction class within a few degrees of a class limit - is never dashed past: the band stays shut.)
  DASH   the planner drives straight at max_v until the footprint is clear of the band.
  CLEAR  the band is behind the rover: normal operation (and the FSM) resume.
A mover moving along the lane (head-on or same direction) is never waited for: it is an ordinary obstacle (side choice).

Block 2b (2026-12-23):
  path      all band / corridor / dash geometry is measured along the PLANNED path (PathRef: the planner's command arc on a curve, the
            straight line otherwise), frozen when a mover is taken (WATCH / ESCAPE): on a curve the band is where the arc meets the
            mover's sweep, and the dash check drives the arc. Decision.dash_k = path curvature at the rover for the planner's dash.
  several   the dash starts only when dash_clear() holds for EVERY mover the planner tracks, not only the one being crossed.
  change    a learned patrol is dropped and learned again when STALE_N sightings in a row miss its prediction by > STALE_ERR_M, or the
            Mover model reports a stop / restart / speed change / reversal after it was learned (mover_model changed_t). A mover that
            stands still for STOP_STATIC_S while it is waited for is dropped as static (the planner then treats it as an obstacle).
  blind     no dash while a mover confirmed in the last BLIND_HOLD_S is unseen and its constant-velocity prediction is outside the LiDAR
            view (|bearing| > fov_half) within reach of the dash path (beside / behind the rover): it may come out of the blind area.
"""
import math
from dataclasses import dataclass, field

import numpy as np

from igvc_planning.mover_model import footprint_dist

CROSS_COS = 0.8           # |cos(angle between the mover's axis and the rover heading)| below this = it crosses the rover's path
LOOK_M = 8.0              # m: a band this far ahead (along the heading) is watched
STILL_V = 0.05            # m/s: the rover counts as still below this
STILL_S = 0.8             # s: still for this long before the rest check starts
MOVE_SEEN_M = 0.15        # m: net movement of the mover while the rover is still = it moves
STATIC_S = 3.0            # s: still and seen the whole time with no movement = static
FRESH_S = 0.6             # s: a mover seen this recently is 'seen'
DASH_DELAY_S = 0.2
STOP_GAP_M = 0.60         # m: the rover stops (v = 0) when the gap from its nose to the band is this small. Was 0.8. The band already holds the
                          # mover radius + dyn pad. 0.6 m makes the dash 0.2 m / 0.3 s shorter; 0.45 m made the 2D patrol case worse
                          # (course_sim 'patrol 0.4 m/s': evade + contact), so 0.6 m is the smallest value that passes
DASH_ACCEL = 0.64         # m/s^2: measured plant acceleration (S9 trace 2026-12-06: 0.22 -> 0.58 m/s in 0.57 s). The planner's own max_accel
                          # is 100 (= off), so it must not be used for the dash timing
DASH_MAX_S = 8.0
RETURN_PAD_S = 0.5
DASH_PAD_M = 0.10         # m: clearance pad around the mover in the dash check (the band uses the planner's wider dyn_pad)


# ------------------------------------------------------------------ periodicity
@dataclass
class PatrolModel:
    """Triangle wave of a patrol along one axis: position s(t) between lo and hi at constant speed."""
    ox: float
    oy: float
    ux: float
    uy: float
    lo: float
    hi: float
    speed: float
    t0: float
    s0: float
    dir0: float
    period: float

    def s_at(self, t):
        t = np.asarray(t, dtype=float)
        L = self.hi - self.lo
        q = np.mod((self.s0 - self.lo) + self.dir0 * self.speed * (t - self.t0), 2.0 * L)
        return self.lo + np.where(q <= L, q, 2.0 * L - q)

    def xy_at(self, t):
        s = self.s_at(t)
        return self.ox + s * self.ux, self.oy + s * self.uy


def _median_filter(a, k=5):
    h = k // 2
    pad = np.concatenate([np.full(h, a[0]), a, np.full(h, a[-1])])
    return np.array([np.median(pad[i:i + k]) for i in range(a.size)])


def _tri(u):
    """Triangle wave of the phase u (cycles): 0 -> 1 -> 0 over one cycle."""
    u = np.mod(u, 1.0)
    return np.where(u < 0.5, 2.0 * u, 2.0 - 2.0 * u)


def estimate_patrol(samples, min_span_m=0.5, retreat_m=0.3):
    """Approximate patrol from detections [(t, x, y), ...] -> PatrolModel or None.
    Axis = principal direction of the positions. Turn points = direction reversals of at least retreat_m of the median-filtered
    position (so centroid jitter is not a turn); one turn at each end is needed. Ends = ROBUST EXTREMES of the position along the
    axis (3rd / 97th percentile, widened by the 3 % each tail cuts off a uniform sweep), not the mean of turn points. Speed = median
    of the 1 s lag speeds. Period = 2 span / speed, which must agree with the time between turns (else jitter: None). Phase = the
    triangle wave that fits the recent samples best; fits worse than 0.3 m are rejected."""
    if len(samples) < 8:
        return None
    a = np.array(sorted(samples), dtype=float)
    t, x, y = a[:, 0], a[:, 1], a[:, 2]
    c = np.array([x.mean(), y.mean()])
    w, v = np.linalg.eigh(np.cov(np.vstack([x - c[0], y - c[1]])))
    if math.sqrt(max(float(w[1]), 0.0)) < 0.15 or (x.max() - x.min()) ** 2 + (y.max() - y.min()) ** 2 < min_span_m ** 2:
        return None
    ux, uy = float(v[0, 1]), float(v[1, 1])
    s_raw = (x - c[0]) * ux + (y - c[1]) * uy
    s = _median_filter(s_raw, 5)
    turns = []                                   # (t, s) of the extreme point of each reversal
    d, ext_i = 0, 0
    for i in range(1, len(s)):
        if d == 0:
            if abs(s[i] - s[0]) >= retreat_m:
                d = 1 if s[i] > s[0] else -1
                ext_i = i
            continue
        if d * (s[i] - s[ext_i]) > 0.0:
            ext_i = i
        elif d * (s[ext_i] - s[i]) >= retreat_m:
            turns.append((t[ext_i], s[ext_i]))
            d = -d
            ext_i = i
    if len(turns) < 2:
        return None
    mid = float(np.mean([r for _, r in turns]))
    if not any(q > mid for _, q in turns) or not any(q <= mid for _, q in turns):
        return None
    p_lo, p_hi = np.percentile(s_raw, [3.0, 97.0])
    span = float(p_hi - p_lo) / 0.94
    centre = 0.5 * float(p_hi + p_lo)
    lo, hi = centre - 0.5 * span, centre + 0.5 * span
    if span < min_span_m:
        return None
    # measured speed: median of |ds| / dt over about 1 s
    sp = []
    j = 0
    for i in range(len(t)):
        j = max(j, i + 1)
        while j < len(t) and t[j] - t[i] < 1.0:
            j += 1
        if j >= len(t):
            break
        if t[j] - t[i] <= 2.5:
            sp.append(abs(s[j] - s[i]) / (t[j] - t[i]))
    if len(sp) < 5:
        return None
    speed = float(np.median(sp))
    if speed < 0.1:
        return None
    period = 2.0 * span / speed
    half_turn = float(np.median([turns[i][0] - turns[i - 1][0] for i in range(1, len(turns))])) if len(turns) >= 3 else None
    if half_turn is not None:
        if half_turn <= 0.3 or abs(2.0 * half_turn - period) > 0.3 * period:
            return None                                  # turns that do not fit span and speed: detection jitter
        period = 0.5 * (period + 2.0 * half_turn)
    # phase: triangle wave lo + span * tri((t - T0) / period) fitted to the last 1.5 periods of samples
    keep = t >= t[-1] - 1.5 * period
    tf, sf = t[keep], s_raw[keep]
    if tf.size < 6:
        return None
    best = (1e9, 0.0)
    for T0 in t[-1] - period + np.arange(0.0, period, 0.1):
        r = np.abs(lo + span * _tri((tf - T0) / period) - sf)
        cost = float(np.mean(np.minimum(r, 0.5)))
        if cost < best[0]:
            best = (cost, float(T0))
    if best[0] > 0.3:
        return None
    return PatrolModel(float(c[0]), float(c[1]), ux, uy, float(lo), float(hi), 2.0 * span / period, best[1], float(lo), 1.0, float(period))


# ------------------------------------------------------------------ geometry
STALE_ERR_M = 0.35        # m: a sighting this far from the learned patrol's prediction misses it
STALE_N = 3               # misses in a row = the patrol changed: learned again
STOP_STATIC_S = 8.0       # s: a waited-for mover that stands still this long is dropped as static
BLIND_HOLD_S = 4.0        # s: a mover unseen for less than this may be in the blind area
BLIND_REACH_M = 1.0       # m: ... when its prediction is within this (+ the corridor) of the dash path


class PathRef:
    """Reference line of the crossing geometry: the planned path (mover_relevance.planned_path points (x, y, s); the arc on a curve),
    extended straight 3 m behind its start and to LOOK_M + 4 m ahead. None = the straight heading line from (rx, ry, yaw)."""

    def __init__(self, rx, ry, yaw, path=None, back_m=3.0):
        P = None if path is None else np.asarray(path, float)[:, :2]
        if P is None or P.shape[0] < 2 or np.hypot(*(P[-1] - P[0])) < 0.3:
            P = np.array([[rx, ry], [rx + math.cos(yaw), ry + math.sin(yaw)]])
        h0 = math.atan2(P[1, 1] - P[0, 1], P[1, 0] - P[0, 0])
        h1 = math.atan2(P[-1, 1] - P[-2, 1], P[-1, 0] - P[-2, 0])
        L = float(np.sum(np.hypot(*np.diff(P, axis=0).T)))
        ahead = max(LOOK_M + 4.0 - L, 1.0)
        P = np.vstack([[P[0, 0] - back_m * math.cos(h0), P[0, 1] - back_m * math.sin(h0)], P,
                       [P[-1, 0] + ahead * math.cos(h1), P[-1, 1] + ahead * math.sin(h1)]])
        self.P = P
        seg = np.hypot(*np.diff(P, axis=0).T)
        self.S = np.concatenate([[0.0], np.cumsum(seg)]) - back_m        # s = 0 at the path start (the rover when it was made)
        self.straight = path is None
        self.yaw0 = h0

    def frame(self, px, py):
        """(s along the path, signed lateral l, + = left) of world points (arrays)."""
        px, py = np.atleast_1d(np.asarray(px, float)), np.atleast_1d(np.asarray(py, float))
        A, B = self.P[:-1], self.P[1:]
        E = B - A
        L2 = np.maximum((E * E).sum(1), 1e-12)
        dx, dy = px[:, None] - A[None, :, 0], py[:, None] - A[None, :, 1]
        u = (dx * E[None, :, 0] + dy * E[None, :, 1]) / L2[None, :]
        n = E.shape[0]
        uc = np.clip(u, 0.0, 1.0)
        uc[:, 0] = np.minimum(u[:, 0], 1.0)              # the end segments extend for ever
        uc[:, n - 1] = np.maximum(u[:, n - 1], 0.0)
        qx, qy = A[None, :, 0] + uc * E[None, :, 0], A[None, :, 1] + uc * E[None, :, 1]
        d = np.hypot(px[:, None] - qx, py[:, None] - qy)
        k = np.argmin(d, axis=1)
        r = np.arange(px.size)
        Lk = np.sqrt(L2[k])
        s = self.S[k] + uc[r, k] * Lk
        l = (E[k, 0] * dy[r, k] - E[k, 1] * dx[r, k]) / Lk
        return s, l

    def at(self, s):
        """(x, y, heading) at path distances s (array)."""
        s = np.atleast_1d(np.asarray(s, float))
        k = np.clip(np.searchsorted(self.S, s, side='right') - 1, 0, len(self.S) - 2)
        A, B = self.P[k], self.P[k + 1]
        L = np.maximum(self.S[k + 1] - self.S[k], 1e-9)
        f = (s - self.S[k]) / L
        h = np.arctan2(B[:, 1] - A[:, 1], B[:, 0] - A[:, 0])
        return A[:, 0] + f * (B[:, 0] - A[:, 0]), A[:, 1] + f * (B[:, 1] - A[:, 1]), h

    def heading_at(self, px, py):
        s, _ = self.frame(px, py)
        return float(self.at(s)[2][0])

    def curvature_at(self, s0, ds=0.4):
        h = self.at(np.array([s0, s0 + ds]))[2]
        return float(math.atan2(math.sin(h[1] - h[0]), math.cos(h[1] - h[0]))) / ds


def path_frame(px, py, rx, ry, yaw, ref=None):
    """(forward f, left l) of world points relative to the rover: along its heading line, or along the path `ref` (PathRef; f = path
    distance from the rover's projection on it)."""
    if ref is None:
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = np.asarray(px) - rx, np.asarray(py) - ry
        return dx * c + dy * s, -dx * s + dy * c
    s_, l_ = ref.frame(px, py)
    sr = float(ref.frame(rx, ry)[0][0])
    if np.ndim(px) == 0:
        return float(s_[0] - sr), float(l_[0])
    return s_ - sr, l_


def crosses_path(ax, ay, yaw, cos_max=CROSS_COS):
    """The mover's axis (ax, ay) is not along the rover heading: a crosser (any angle) rather than a head-on / same-way mover."""
    n = math.hypot(ax, ay)
    return n > 1e-6 and abs((ax * math.cos(yaw) + ay * math.sin(yaw)) / n) < cos_max


def corridor_edge(half_w, r, pad):
    return half_w + r + pad


def band_ahead(band_xy, rx, ry, yaw, half_l, half_w, r, pad, look=LOOK_M, ref=None):
    """(f_near, f_far) of the part of the band inside the rover's corridor ahead (heading line, or the path `ref`), or None. f is measured
    from the rover centre."""
    f, l = path_frame(band_xy[0], band_xy[1], rx, ry, yaw, ref)
    ok = (np.abs(l) < corridor_edge(half_w, r, pad)) & (f > -half_l - r - pad) & (f < look)
    if not np.any(ok):
        return None
    return float(f[ok].min()), float(f[ok].max())


def dash_profile(dist, v_max, accel, dt=0.1, t_max=DASH_MAX_S):
    """Distance travelled at times dt, 2 dt, ... when starting from rest with `accel` up to v_max, until dist is reached (+ margin)."""
    ts = np.arange(dt, t_max + 1e-9, dt)
    ta = v_max / max(accel, 1e-3)
    s = np.where(ts < ta, 0.5 * accel * ts ** 2, 0.5 * accel * ta ** 2 + v_max * (ts - ta))
    n = int(np.searchsorted(s, dist)) + 1
    return ts[:n], s[:n]


def mover_xy(m, patrol, now, tt):
    """Predicted world position of the mover at now + tt: the learned patrol if there is one, else the Mover model. + sigma."""
    tt = np.asarray(tt, dtype=float)
    if patrol is not None:
        px, py = patrol.xy_at(now + tt)
        return px, py, np.minimum(0.10 + 0.01 * tt, 0.3)
    return m.predict(now, tt)


def dash_clear(m, patrol, now, rx, ry, yaw, half_l, half_w, pad, margin, v_max, accel, ref=None, band_of=None):
    """True when a dash from the rover's pose at v_max (from rest, accel-limited) leaves the band before the mover can be
    at the footprint (learned period when there is one, else the Mover model with its unseen ends). Checks until the rover's rear
    edge is past the band + RETURN_PAD_S. The dash goes straight along the heading, or along the path `ref` (PathRef: the arc on a
    curve). band_of: the Mover whose band sets the dash length (default m; Block 2b: the dash past one mover is checked against every
    mover). -> (ok, dash_time s)."""
    bm = m if band_of is None else band_of
    bx, by = bm.band(now)
    f, l = path_frame(bx, by, rx, ry, yaw, ref)
    edge = corridor_edge(half_w, bm.r, pad) + 0.2
    near = (np.abs(l) < edge) & (f > -half_l - bm.r - pad)
    far = float(f[near].max()) if np.any(near) else 0.0
    pad = min(pad, DASH_PAD_M)
    dist = max(far + bm.r + pad + half_l, 0.0) + 0.1
    ts, ss = dash_profile(dist, v_max, accel)
    if ts.size == 0:
        return True, 0.0
    tt = np.concatenate([ts, ts[-1] + np.arange(0.1, RETURN_PAD_S + 1e-9, 0.1)])
    sd = np.concatenate([ss, np.full(tt.size - ts.size, ss[-1])])
    # after the rover is clear it keeps driving, so the pad part is checked for the rover moving on (rear edge past the band)
    sd[ts.size:] = ss[-1] + v_max * (tt[ts.size:] - ts[-1])
    if ref is None:
        c, s = math.cos(yaw), math.sin(yaw)
        fx, fy, fh = rx + sd * c, ry + sd * s, np.full(sd.shape, yaw)
    else:
        fx, fy, fh = ref.at(float(ref.frame(rx, ry)[0][0]) + sd)
    px, py, sig = mover_xy(m, patrol, now, tt)
    d = footprint_dist(fx, fy, fh, px, py, half_l, half_w) - (m.r + pad + sig)
    return bool(np.all(d >= margin)), float(ts[-1])


def band_passed(m, now, rx, ry, yaw, half_l, half_w, pad, ref=None):
    """True when the rover's footprint is beyond the mover's band along its heading / the path `ref` (every band point inside the
    corridor is behind the rear edge): the dash is finished."""
    bx, by = m.band(now)
    f, l = path_frame(bx, by, rx, ry, yaw, ref)
    inside = np.abs(l) < corridor_edge(half_w, m.r, pad) + 0.2
    return bool(np.all(f[inside] < -half_l - m.r - min(pad, DASH_PAD_M))) if np.any(inside) else True


def in_band(m, now, rx, ry, yaw, half_l, half_w, pad, ref=None):
    """True when the rover is IN the mover's band, not just near it: the rover centre lies within the mover radius of the nearest band
    point inside its heading corridor (the nose is past the near edge of the stretch the mover sweeps). A rover waiting at its stand-off
    (nose 0.07 m or more outside the padded band) is never 'in'."""
    ba = band_ahead(m.band(now), rx, ry, yaw, half_l, half_w, m.r, pad, ref=ref)
    return ba is not None and ba[0] < m.r


def dash_window(m, patrol, now, rx, ry, yaw, half_l, half_w, pad, margin, v_max, accel, step=0.2, ref=None):
    """Share of one patrol period (0..1) at which a dash from the rover's pose would be clear (feasibility check) and the dash time."""
    n = max(int(patrol.period / step), 1)
    oks, td = 0, 0.0
    for k in range(n):
        ok, td = dash_clear(m, patrol, now + k * step, rx, ry, yaw, half_l, half_w, pad, margin, v_max, accel, ref=ref)
        oks += int(ok)
    return oks / n, td


def blind_threat(m, now, rx, ry, yaw, ref, half_l, half_w, pad, fov_half, lidar_x, dash_m=6.0):
    """True when the confirmed mover m, unseen for FRESH_S..BLIND_HOLD_S, is predicted (constant velocity from its last sighting, no
    reflection) outside the LiDAR view (|bearing| > fov_half - 0.1, or closer than 0.4 m) and within reach of the dash path: the
    stretch of the path from the rover's rear to dash_m ahead, widened by the corridor and BLIND_REACH_M."""
    age = now - m.t
    if age < FRESH_S or age > BLIND_HOLD_S:
        return False
    px, py = m.x + m.vx * age, m.y + m.vy * age
    c, s = math.cos(yaw), math.sin(yaw)
    bx, by = c * (px - rx) + s * (py - ry) - lidar_x, -s * (px - rx) + c * (py - ry)
    if abs(math.atan2(by, bx)) <= fov_half - 0.1 and math.hypot(bx, by) > 0.4:
        return False                                     # in view (and not seen: it is not there)
    f, l = path_frame(px, py, rx, ry, yaw, ref)
    return bool(-half_l - 1.0 <= f <= dash_m and abs(l) < corridor_edge(half_w, m.r, pad) + BLIND_REACH_M)


def rest_check(samples, still_t0, now, move_m=MOVE_SEEN_M, static_s=STATIC_S, fresh_s=FRESH_S):
    """Mover check with the rover STILL since still_t0. samples [(t, x, y)] of the mover. -> 'moving' | 'static' | 'unknown'."""
    s = [q for q in samples if q[0] >= still_t0]
    if len(s) < 3:
        return 'unknown'
    d = max(math.hypot(q[1] - s[0][1], q[2] - s[0][2]) for q in s)
    if d >= move_m:
        return 'moving'
    seen_all = (now - s[-1][0]) <= fresh_s and (s[-1][0] - s[0][0]) >= static_s - 0.5
    if now - still_t0 >= static_s and seen_all:
        return 'static'
    return 'unknown'


# ------------------------------------------------------------------ state machine
@dataclass
class _Rec:
    samples: list = field(default_factory=list)
    patrol: object = None
    patrol_t: float = -1e9       # time the patrol was learned
    miss: int = 0                # sightings in a row off the learned patrol
    state: str = 'WATCH'
    t_enter: float = 0.0
    still_t0: object = None
    side: int = 0                # -1 / +1 side of the path corridor the mover is on, 0 = inside it
    t_exit: object = None
    period_logged: bool = False
    done_t: float = -1e9
    stopped: bool = False
    limit_checked: bool = False
    ref: object = None           # PathRef frozen when the mover was taken (WATCH / ESCAPE)


@dataclass
class Decision:
    state: str = 'IDLE'
    hold: bool = False           # band stays shut (the rover waits outside it)
    stop: bool = False           # the planner publishes v = 0 (the rover stands before the band and observes)
    dash: object = None          # the Mover being crossed at top speed
    dash_k: float = 0.0          # 1/m: curvature of the frozen path at the rover (the planner's dash follows it)
    blind: bool = False          # a dash is held back: a recently confirmed mover may be in the blind area (blind_threat)
    drop: list = field(default_factory=list)   # movers found static: remove from the mover list
    logs: list = field(default_factory=list)


class CrossingWait:
    def __init__(self, half_l, half_w, pad, margin, max_v, accel, fov_half=math.radians(115.0), lidar_x=0.28):
        self.half_l, self.half_w, self.pad, self.margin = half_l, half_w, pad, margin
        self.max_v, self.accel = max_v, min(accel, DASH_ACCEL)
        self.fov_half, self.lidar_x = fov_half, lidar_x
        self.recs = {}
        self.cur = None            # Mover under watch / dash
        self._blind_logged = False

    @property
    def active(self):
        return self.cur is not None

    def _learn(self, m, rec, now, dec):
        """Sample bookkeeping, patrol learning and the stale-patrol check (Block 2b)."""
        if rec.patrol is not None:
            if getattr(m, 'changed_t', -1e9) > rec.patrol_t:
                why = 'stopped' if getattr(m, 'stopped', False) else 'speed / direction changed'
                rec.patrol, rec.miss = None, 0
                rec.samples = [q for q in rec.samples if q[0] >= m.changed_t - 0.5]
                rec.period_logged = rec.limit_checked = False
                dec.logs.append(f'crossing_wait: patrol stale ({why}): learning the period again')
            elif m.t == now:
                px, py = rec.patrol.xy_at(now)
                if math.hypot(float(px) - m.x, float(py) - m.y) > STALE_ERR_M:
                    rec.miss += 1
                    if rec.miss >= STALE_N:
                        rec.patrol, rec.miss = None, 0
                        rec.samples = rec.samples[-STALE_N:]
                        rec.period_logged = rec.limit_checked = False
                        dec.logs.append(f'crossing_wait: patrol stale ({STALE_N} sightings off its prediction): learning the period again')
                else:
                    rec.miss = 0
        if m.t == now and (not rec.samples or rec.samples[-1][0] != now):
            rec.samples.append((now, m.x, m.y))
            rec.samples = [q for q in rec.samples if now - q[0] < 60.0]
            if len(rec.samples) >= 8 and len(rec.samples) % 5 == 0 and not getattr(m, 'stopped', False):
                p = estimate_patrol(rec.samples)
                if p is not None:
                    if rec.patrol is None:
                        rec.patrol_t = now
                    rec.patrol = p
                    if not rec.period_logged:
                        rec.period_logged = True
                        dec.logs.append(f'crossing_wait: patrol learned: period {p.period:.1f} s, ends {p.lo:.1f}..{p.hi:.1f} m, speed {p.speed:.2f} m/s')

    def _crosses(self, m, ref, yaw):
        """The mover's axis crosses the path: against the path heading where the mover meets it (on a curve), else the rover heading."""
        return crosses_path(*m.axis(), yaw if ref is None or ref.straight else ref.heading_at(m.x, m.y))

    def step(self, now, rx, ry, yaw, speed, movers, path=None):
        """One planner tick. path: the planned path (mover_relevance.planned_path (N, 3) points) or None (straight heading line)."""
        dec = Decision()
        for m in list(self.recs):
            if m not in movers:
                if m is self.cur:
                    self.cur = None
                del self.recs[m]
        live = PathRef(rx, ry, yaw, path) if path is not None else None
        for m in movers:
            rec = self.recs.setdefault(m, _Rec(t_enter=now))
            if self._crosses(m, live, yaw):
                m.assume_turn = True       # an unseen end of a crosser may be a turn point (Mover.extents)
            self._learn(m, rec, now, dec)
        hl, hw, pad = self.half_l, self.half_w, self.pad
        # pick the mover to handle: the crosser whose band is nearest ahead
        if self.cur is None:
            best, esc = None, None
            for m in movers:
                rec = self.recs[m]
                ib = in_band(m, now, rx, ry, yaw, hl, hw, pad, ref=live)
                if now - rec.done_t < (3.0 if ib else 6.0) or not self._crosses(m, live, yaw):
                    continue
                if ib:
                    esc = m                                      # part of the footprint is in the band: drive on, never stand here
                    break
                ba = band_ahead(m.band(now), rx, ry, yaw, hl, hw, m.r, pad, ref=live)
                if ba is None or ba[0] < -hl:                    # beside / behind the band: the door model
                    continue
                if best is None or ba[0] < best[0]:
                    best = (ba[0], m)
            if esc is not None:
                self.cur = esc
                rec = self.recs[esc]
                rec.state, rec.t_enter, rec.still_t0, rec.t_exit, rec.side, rec.stopped = 'DASH', now, None, None, 0, False
                rec.ref = live
                dec.logs.append(f'crossing_wait: ESCAPE footprint inside the band of the mover at ({esc.x:.2f},{esc.y:.2f}): drive on at top speed until clear')
            elif best is not None:
                self.cur = best[1]
                rec = self.recs[self.cur]
                rec.state, rec.t_enter, rec.still_t0, rec.t_exit, rec.side, rec.stopped = 'WATCH', now, None, None, 0, False
                rec.ref = live
                dec.logs.append(f'crossing_wait: WATCH mover at ({self.cur.x:.2f},{self.cur.y:.2f}): stop before its band, observe'
                                + ('' if live is None or live.straight else ' (geometry along the planned arc)'))
        m = self.cur
        if m is None:
            return dec
        rec = self.recs[m]
        ref = rec.ref
        dec.state = rec.state
        if rec.state != 'DASH' and not self._crosses(m, ref, yaw):
            self.cur = None
            return dec                                           # turned out to move along the lane: an ordinary obstacle
        if rec.state in ('WATCH', 'WAIT') and in_band(m, now, rx, ry, yaw, hl, hw, pad, ref=ref):
            rec.state, rec.t_enter, rec.stopped, rec.t_exit = 'DASH', now, False, None       # never stand inside the band
            dec.state = 'DASH'
            dec.logs.append('crossing_wait: ESCAPE footprint inside the band: drive on at top speed until clear')
        if rec.state in ('WATCH', 'WAIT') and not rec.stopped:
            ba = band_ahead(m.band(now), rx, ry, yaw, hl, hw, m.r, pad, ref=ref)
            if ba is not None and ba[0] - hl - m.r - pad <= STOP_GAP_M:     # inside the pad ring is outside the disc zone: a stop there is fine
                rec.stopped = True
        dec.stop = rec.stopped and rec.state in ('WATCH', 'WAIT')
        if speed < STILL_V:
            rec.still_t0 = rec.still_t0 if rec.still_t0 is not None else now
        else:
            rec.still_t0 = None
        if rec.state == 'WATCH':
            dec.hold = True
            if rec.still_t0 is not None and now - rec.still_t0 >= STILL_S:
                rc = rest_check(rec.samples, rec.still_t0 + 0.2, now)
                if rc == 'moving':
                    rec.state, rec.t_enter = 'WAIT', now
                    dec.logs.append('crossing_wait: CONFIRMED mover (moves while the rover is still)')
                elif rc == 'static':
                    dec.drop.append(m)
                    dec.logs.append('crossing_wait: STATIC (no movement while the rover is still): proceed, static obstacle')
                    self.cur = None
                    dec.hold, dec.state = False, 'IDLE'
                    return dec
                elif now - rec.still_t0 > 6.0:                   # not in view (230 deg LiDAR): it moved before, so keep waiting
                    rec.state, rec.t_enter = 'WAIT', now
                    dec.logs.append('crossing_wait: CONFIRMED mover (seen moving before, not in view now)')
        if rec.state == 'WAIT':
            dec.hold = True
            if getattr(m, 'stopped', False) and now - m.changed_t >= STOP_STATIC_S and now - m.t < FRESH_S:
                dec.drop.append(m)
                dec.logs.append(f'crossing_wait: mover stood still {STOP_STATIC_S:.0f} s while waited for: proceed, static obstacle')
                self.cur = None
                dec.hold, dec.state = False, 'IDLE'
                return dec
            edge = corridor_edge(hw, m.r, pad)
            ux, uy = m.axis()
            leaving, sides = True, []
            # on a curve the frozen command arc is only one guess of where the rover will drive (Gazebo curve case 2026-12-23: against a
            # too-tight arc the mover looked as if it was leaving while it walked into the lane): the pass must hold against the arc AND
            # the straight heading line
            for rf in ([ref, None] if ref is not None and not ref.straight else [ref]):
                f, l = path_frame(m.x, m.y, rx, ry, yaw, rf)
                sd_ = 0 if abs(float(l)) < edge else (1 if float(l) > 0 else -1)
                hy = yaw if rf is None else rf.heading_at(m.x, m.y)
                lv_ = -ux * math.sin(hy) + uy * math.cos(hy)    # lateral speed direction of the mover (against that path there)
                sides.append(sd_)
                leaving = leaving and sd_ != 0 and lv_ * sd_ > 0.0
            side = sides[0] if all(q == sides[0] for q in sides) else 0
            seen = (now - m.t) < FRESH_S
            if side == 0:
                rec.side = 0
            elif rec.side == 0 and seen and leaving:
                rec.t_exit = now                                 # it just left the path corridor, moving away
                dec.logs.append(f'crossing_wait: WAIT mover passed the path at t={now:.1f}'
                                + (f', period {rec.patrol.period:.1f} s' if rec.patrol else ''))
            if side != 0:
                rec.side = side
            if rec.t_exit is not None and (getattr(m, 'unsure', False) or getattr(m, 'stopped', False)):
                rec.t_exit = None                                # unsure direction class / stopped mover: the band stays shut, no dash
            if rec.t_exit is not None and now - rec.t_exit >= DASH_DELAY_S:
                if now - rec.t_exit <= 1.2:
                    ok, td = dash_clear(m, rec.patrol, now, rx, ry, yaw, hl, hw, pad, self.margin, self.max_v, self.accel, ref=ref)
                    if ok and ref is not None and not ref.straight:   # curve: the dash must also be clear on the straight line
                        ok = dash_clear(m, rec.patrol, now, rx, ry, yaw, hl, hw, pad, self.margin, self.max_v, self.accel)[0]
                    other = None
                    for mm in movers:                            # the dash must be clear of EVERY tracked mover
                        if mm is m or not ok:
                            continue
                        rr = self.recs.get(mm)
                        ok_o, _ = dash_clear(mm, rr.patrol if rr else None, now, rx, ry, yaw, hl, hw, pad, self.margin, self.max_v,
                                             self.accel, ref=ref, band_of=m)
                        if not ok_o:
                            ok, other = False, mm
                    blind = [mm for mm in movers if blind_threat(mm, now, rx, ry, yaw, ref, hl, hw, pad, self.fov_half, self.lidar_x)]
                    if ok and blind:
                        ok = False
                        dec.blind = True
                        dec.logs.append(f'crossing_wait: WAIT dash held back: a mover last seen at ({blind[0].x:.2f},{blind[0].y:.2f}) '
                                        f'{now - blind[0].t:.1f} s ago may be in the blind area beside / behind the rover')
                    if ok and speed < 0.3:
                        rec.state, rec.t_enter = 'DASH', now
                        dec.stop = False
                        dec.logs.append(f'crossing_wait: DASH {self.max_v:.2f} m/s, {td:.1f} s to clear the band')
                    else:
                        if other is not None:
                            dec.logs.append(f'crossing_wait: WAIT another mover at ({other.x:.2f},{other.y:.2f}) would meet the dash: next pass')
                        elif not dec.blind:
                            dec.logs.append('crossing_wait: WAIT mover would be back in the band: next pass' if not ok else 'crossing_wait: WAIT')
                        rec.t_exit = None
                else:
                    rec.t_exit = None
            if rec.patrol is not None and not rec.limit_checked:
                rec.limit_checked = True
                share, td = dash_window(m, rec.patrol, now, rx, ry, yaw, hl, hw, pad, self.margin, self.max_v, self.accel, ref=ref)
                dec.logs.append(f'crossing_wait: dash feasibility: clear for {100.0 * share:.0f} % of the {rec.patrol.period:.1f} s period, dash {td:.1f} s'
                                + ('' if share > 0.0 else ' (PHYSICAL LIMIT: no dash fits this patrol from here; the rover keeps waiting)'))
            # No timeout hand-off to the door model: the rover keeps holding before the band. It is released only when the planner drops
            # the mover (not seen for MOVER_KEEP_S / 3 periods: it left), see the top of step().
        if rec.state == 'DASH':
            dec.state, dec.dash = 'DASH', m
            if ref is not None:
                dec.dash_k = ref.curvature_at(float(ref.frame(rx, ry)[0][0]))
            if band_passed(m, now, rx, ry, yaw, hl, hw, pad, ref=ref) and now - rec.t_enter > 0.5:
                dec.logs.append('crossing_wait: CLEAR (footprint out of the band): normal operation')
                rec.done_t = now
                self.cur = None
                dec.dash, dec.state, dec.dash_k = None, 'CLEAR', 0.0
            elif now - rec.t_enter > DASH_MAX_S:
                dec.logs.append('crossing_wait: DASH timeout: normal operation')
                rec.done_t = now
                self.cur = None
                dec.dash, dec.state, dec.dash_k = None, 'IDLE', 0.0
        return dec
