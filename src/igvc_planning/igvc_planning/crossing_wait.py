"""Wait-and-dash for movers that cross the rover's path (user design 2026-12-05). No ROS imports: unit-tested on its own.

Flow (one CrossingWait per planner):
  IDLE   no crossing mover ahead.
  WATCH  a mover whose path crosses the rover's path (any angle except along the lane) is seen ahead: the rover stops before its
         band (the planner keeps the band shut) and observes with the rover STILL. Seen to move while the rover is still ->
         CONFIRMED (WAIT). Not moving while the rover is still -> STATIC: it is dropped from the movers, the planner proceeds and
         treats it as a static obstacle.
  WAIT   the period / patrol ends are learned (estimate_patrol, approximate: LiDAR resolution limits it). Dash trigger: the mover has
         just left the rover's path corridor (+ DASH_DELAY_S) AND dash_clear() says it cannot be back in the band before the rover's
         footprint has left it. Else wait for the next pass.
  DASH   the planner drives straight at max_v until the footprint is clear of the band.
  CLEAR  the band is behind the rover: normal operation (and the FSM) resume.
A mover moving along the lane (head-on or same direction) is never waited for: it is an ordinary obstacle (side choice).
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
STOP_GAP_M = 0.8          # m: the rover stops (v = 0) when the gap from its nose to the band is this small
WAIT_TIMEOUT_S = 40.0     # s: no dash in this time: hand back to the door model (a one-way mover that never returns)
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


def estimate_patrol(samples, min_span_m=0.5, retreat_m=0.3):
    """Approximate patrol from detections [(t, x, y), ...] (>= 2 turn points seen) -> PatrolModel or None. Axis = principal direction
    of the positions; turns = direction reversals of at least retreat_m. Ends = mean of the turn points at each end, period = twice
    the median time between consecutive turns. Meant to be approximate (a 2D LiDAR centroid drifts by the object radius)."""
    if len(samples) < 8:
        return None
    a = np.array(samples, dtype=float)
    t, x, y = a[:, 0], a[:, 1], a[:, 2]
    c = np.array([x.mean(), y.mean()])
    w, v = np.linalg.eigh(np.cov(np.vstack([x - c[0], y - c[1]])))
    if math.sqrt(max(float(w[1]), 0.0)) < 0.15 or (x.max() - x.min()) ** 2 + (y.max() - y.min()) ** 2 < min_span_m ** 2:
        return None
    ux, uy = float(v[0, 1]), float(v[1, 1])
    s = (x - c[0]) * ux + (y - c[1]) * uy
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
    hi_s = [q for _, q in turns if q > mid]
    lo_s = [q for _, q in turns if q <= mid]
    if not hi_s or not lo_s:
        return None
    lo, hi = float(np.mean(lo_s)), float(np.mean(hi_s))
    half = float(np.median([turns[i][0] - turns[i - 1][0] for i in range(1, len(turns))]))
    if half <= 0.3 or hi - lo < min_span_m:
        return None
    dts = np.diff(t)
    ok = (dts > 0.04) & (dts < 0.6)
    if np.count_nonzero(ok) < 5:
        return None
    hint = float(np.median(np.abs(np.diff(s))[ok] / dts[ok]))      # measured speed along the axis
    if hint < 0.1 or abs((hi - lo) / half - hint) > 0.35 * hint:
        return None                                                  # turns that do not fit the measured speed: detection jitter
    tl, sl = turns[-1]
    dir0 = -1.0 if sl >= 0.5 * (lo + hi) else 1.0           # it leaves the end it turned at
    return PatrolModel(float(c[0]), float(c[1]), ux, uy, lo, hi, (hi - lo) / half, float(tl), float(sl), dir0, 2.0 * half)


# ------------------------------------------------------------------ geometry
def path_frame(px, py, rx, ry, yaw):
    """(forward f, left l) of world points relative to the rover heading line."""
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = np.asarray(px) - rx, np.asarray(py) - ry
    return dx * c + dy * s, -dx * s + dy * c


def crosses_path(ax, ay, yaw, cos_max=CROSS_COS):
    """The mover's axis (ax, ay) is not along the rover heading: a crosser (any angle) rather than a head-on / same-way mover."""
    n = math.hypot(ax, ay)
    return n > 1e-6 and abs((ax * math.cos(yaw) + ay * math.sin(yaw)) / n) < cos_max


def corridor_edge(half_w, r, pad):
    return half_w + r + pad


def band_ahead(band_xy, rx, ry, yaw, half_l, half_w, r, pad, look=LOOK_M):
    """(f_near, f_far) of the part of the band inside the rover's heading corridor ahead, or None. f is measured from the rover centre."""
    f, l = path_frame(band_xy[0], band_xy[1], rx, ry, yaw)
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


def dash_clear(m, patrol, now, rx, ry, yaw, half_l, half_w, pad, margin, v_max, accel):
    """True when a straight dash from the rover's pose at v_max (from rest, accel-limited) leaves the band before the mover can be
    at the footprint (learned period when there is one, else the Mover model with its unseen ends). Checks until the rover's rear
    edge is past the band + RETURN_PAD_S. -> (ok, dash_time s)."""
    bx, by = m.band(now)
    f, l = path_frame(bx, by, rx, ry, yaw)
    edge = corridor_edge(half_w, m.r, pad) + 0.2
    near = (np.abs(l) < edge) & (f > -half_l - m.r - pad)
    far = float(f[near].max()) if np.any(near) else 0.0
    pad = min(pad, DASH_PAD_M)
    dist = max(far + m.r + pad + half_l, 0.0) + 0.1
    ts, ss = dash_profile(dist, v_max, accel)
    if ts.size == 0:
        return True, 0.0
    tt = np.concatenate([ts, ts[-1] + np.arange(0.1, RETURN_PAD_S + 1e-9, 0.1)])
    sd = np.concatenate([ss, np.full(tt.size - ts.size, ss[-1])])
    # after the rover is clear it keeps driving, so the pad part is checked for the rover moving on (rear edge past the band)
    sd[ts.size:] = ss[-1] + v_max * (tt[ts.size:] - ts[-1])
    c, s = math.cos(yaw), math.sin(yaw)
    px, py, sig = mover_xy(m, patrol, now, tt)
    d = footprint_dist(rx + sd * c, ry + sd * s, np.full(sd.shape, yaw), px, py, half_l, half_w) - (m.r + pad + sig)
    return bool(np.all(d >= margin)), float(ts[-1])


def band_passed(m, now, rx, ry, yaw, half_l, half_w, pad):
    """True when the rover's footprint is beyond the mover's band along its heading (every band point inside the corridor is
    behind the rear edge): the dash is finished."""
    bx, by = m.band(now)
    f, l = path_frame(bx, by, rx, ry, yaw)
    inside = np.abs(l) < corridor_edge(half_w, m.r, pad) + 0.2
    return bool(np.all(f[inside] < -half_l - m.r - min(pad, DASH_PAD_M))) if np.any(inside) else True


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
    state: str = 'WATCH'
    t_enter: float = 0.0
    still_t0: object = None
    side: int = 0                # -1 / +1 side of the path corridor the mover is on, 0 = inside it
    t_exit: object = None
    period_logged: bool = False
    done_t: float = -1e9
    stopped: bool = False


@dataclass
class Decision:
    state: str = 'IDLE'
    hold: bool = False           # band stays shut (the rover waits outside it)
    stop: bool = False           # the planner publishes v = 0 (the rover stands before the band and observes)
    dash: object = None          # the Mover being crossed at top speed
    drop: list = field(default_factory=list)   # movers found static: remove from the mover list
    logs: list = field(default_factory=list)


class CrossingWait:
    def __init__(self, half_l, half_w, pad, margin, max_v, accel):
        self.half_l, self.half_w, self.pad, self.margin = half_l, half_w, pad, margin
        self.max_v, self.accel = max_v, accel
        self.recs = {}
        self.cur = None            # Mover under watch / dash

    @property
    def active(self):
        return self.cur is not None

    def step(self, now, rx, ry, yaw, speed, movers):
        dec = Decision()
        for m in list(self.recs):
            if m not in movers:
                if m is self.cur:
                    self.cur = None
                del self.recs[m]
        for m in movers:
            rec = self.recs.setdefault(m, _Rec(t_enter=now))
            if crosses_path(*m.axis(), yaw):
                m.assume_turn = True       # an unseen end of a crosser may be a turn point (Mover.extents)
            if m.t == now and (not rec.samples or rec.samples[-1][0] != now):
                rec.samples.append((now, m.x, m.y))
                rec.samples = [q for q in rec.samples if now - q[0] < 60.0]
                if len(rec.samples) >= 8 and len(rec.samples) % 5 == 0:
                    p = estimate_patrol(rec.samples)
                    if p is not None:
                        rec.patrol = p
                        if not rec.period_logged:
                            rec.period_logged = True
                            dec.logs.append(f'crossing_wait: patrol learned: period {p.period:.1f} s, ends {p.lo:.1f}..{p.hi:.1f} m, speed {p.speed:.2f} m/s')
        # pick the mover to handle: the crosser whose band is nearest ahead
        if self.cur is None:
            best = None
            for m in movers:
                rec = self.recs[m]
                if now - rec.done_t < 6.0 or not crosses_path(*m.axis(), yaw):
                    continue
                ba = band_ahead(m.band(now), rx, ry, yaw, self.half_l, self.half_w, m.r, self.pad)
                if ba is None or ba[0] < -self.half_l:           # the rover is already in the band: the door model gets it out
                    continue
                if best is None or ba[0] < best[0]:
                    best = (ba[0], m)
            if best is not None:
                self.cur = best[1]
                rec = self.recs[self.cur]
                rec.state, rec.t_enter, rec.still_t0, rec.t_exit, rec.side, rec.stopped = 'WATCH', now, None, None, 0, False
                dec.logs.append(f'crossing_wait: WATCH mover at ({self.cur.x:.2f},{self.cur.y:.2f}): stop before its band, observe')
        m = self.cur
        if m is None:
            return dec
        rec = self.recs[m]
        dec.state = rec.state
        if rec.state != 'DASH' and not crosses_path(*m.axis(), yaw):
            self.cur = None
            return dec                                           # turned out to move along the lane: an ordinary obstacle
        if rec.state in ('WATCH', 'WAIT') and not rec.stopped:
            ba = band_ahead(m.band(now), rx, ry, yaw, self.half_l, self.half_w, m.r, self.pad)
            if ba is not None and ba[0] - self.half_l - m.r - self.pad <= STOP_GAP_M:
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
                elif now - rec.still_t0 > 6.0:                   # not in view (160 deg LiDAR): it moved before, so keep waiting
                    rec.state, rec.t_enter = 'WAIT', now
                    dec.logs.append('crossing_wait: CONFIRMED mover (seen moving before, not in view now)')
        if rec.state == 'WAIT':
            dec.hold = True
            f, l = path_frame(m.x, m.y, rx, ry, yaw)
            edge = corridor_edge(self.half_w, m.r, self.pad)
            side = 0 if abs(float(l)) < edge else (1 if float(l) > 0 else -1)
            ux, uy = m.axis()
            lv = -ux * math.sin(yaw) + uy * math.cos(yaw)       # lateral speed direction of the mover
            seen = (now - m.t) < FRESH_S
            if side == 0:
                rec.side = 0
            elif rec.side == 0 and seen and lv * side > 0.0:
                rec.t_exit = now                                 # it just left the path corridor, moving away
                dec.logs.append(f'crossing_wait: WAIT mover passed the path at t={now:.1f}'
                                + (f', period {rec.patrol.period:.1f} s' if rec.patrol else ''))
            if side != 0:
                rec.side = side
            if rec.t_exit is not None and now - rec.t_exit >= DASH_DELAY_S:
                if now - rec.t_exit <= 1.2:
                    ok, td = dash_clear(m, rec.patrol, now, rx, ry, yaw, self.half_l, self.half_w, self.pad, self.margin, self.max_v, self.accel)
                    if ok and speed < 0.3:
                        rec.state, rec.t_enter = 'DASH', now
                        dec.stop = False
                        dec.logs.append(f'crossing_wait: DASH {self.max_v:.2f} m/s, {td:.1f} s to clear the band')
                    else:
                        dec.logs.append('crossing_wait: WAIT mover would be back in the band: next pass' if not ok else 'crossing_wait: WAIT')
                        rec.t_exit = None
                else:
                    rec.t_exit = None
            if rec.state == 'WAIT' and now - rec.t_enter > max(WAIT_TIMEOUT_S, 3.0 * (rec.patrol.period if rec.patrol else 0.0)):
                dec.logs.append('crossing_wait: WAIT timeout: back to the door model')
                rec.done_t = now
                self.cur = None
                dec.hold, dec.state = False, 'IDLE'
                return dec
        if rec.state == 'DASH':
            dec.state, dec.dash = 'DASH', m
            if band_passed(m, now, rx, ry, yaw, self.half_l, self.half_w, self.pad) and now - rec.t_enter > 0.5:
                dec.logs.append('crossing_wait: CLEAR (footprint out of the band): normal operation')
                rec.done_t = now
                self.cur = None
                dec.dash, dec.state = None, 'CLEAR'
            elif now - rec.t_enter > DASH_MAX_S:
                dec.logs.append('crossing_wait: DASH timeout: normal operation')
                rec.done_t = now
                self.cur = None
                dec.dash, dec.state = None, 'IDLE'
        return dec
