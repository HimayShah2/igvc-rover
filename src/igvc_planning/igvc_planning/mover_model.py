"""Generic model of a moving obstacle (mover) for the rollout planner. No ROS imports: unit-tested on its own.

A mover is kept for MOVER_KEEP_S after its last sighting (a mover beside the body is not seen by the 230 deg LiDAR).
- band: the stretch of floor it has been seen on (history discs) plus its predicted path for the next BAND_AHEAD_S.
  The rover must not ENTER the band unless the door is open.
- prediction: constant speed along its axis of motion, reflected at the ends of its band where it has been SEEN to turn
  (an end never seen as a turn point is open: the mover keeps going). Uncertainty grows with time.
- door: an arc may enter the band only if, at every time step until its footprint has left the band again, the footprint
  stays clear of the predicted mover (time-indexed check).
- change (Block 2b): the positions of the last few seconds are checked against the model. A mover that stands still for STOP_S is
  `stopped`; one whose fitted speed differs from the model for 2 sightings gets the new speed; a reversal is a turn. Each of these sets
  `changed_t` and clears the learned turn times: a period learned before the change is stale and is learned again (crossing_wait too).
"""
import math
import numpy as np

MOVER_KEEP_S = 25.0
HIST_STEP_M = 0.15        # m: history points closer than this to the last kept one are not stored
TURN_BACK_M = 0.30        # m: the mover has gone this far back from its furthest point along its motion: it turned
BAND_AHEAD_S = 3.0
SIGMA0, SIGMA_RATE, SIGMA_MAX = 0.10, 0.05, 0.40
ASSUME_END_M = 0.8        # m: assumed turn point beyond the furthest seen point, for a crossing mover with an unseen end
TURN_PAD_M = 0.35         # m: see Mover.extents
CROSS_COS_MAX = 0.5       # |cos(angle between the mover's axis and the rover heading)| below this = it crosses the rover's path


STOP_S = 1.0             # s: no more than STOP_M of movement over this long = the mover stopped
STOP_M = 0.08
GO_M = 0.15              # m: a stopped mover that moved this far within GO_S goes again
GO_S = 0.8
REFIT_S = 1.5            # s: window of the speed re-fit
REFIT_TOL = 0.3          # fitted speed off the model by more than max(0.08, this x the model speed) = it changed speed


MOVE_SPAN_S = 1.2        # s: shortest history to judge motion while the rover drives
MOVE_MIN_N = 5           # samples: detections of a mover come at about 3 Hz while the rover drives (S9 e12: 5 samples, contact)
MOVE_DISP_M = 0.45       # m: net displacement that viewpoint drift of a small object's centroid cannot fake
MOVE_RMS_M = 0.12        # m: positions must lie on a straight line (a wall centroid sliding with the rover zig-zags)
MOVE_MIN_SPEED = 0.10    # m/s: slowest mover (Block 2b: was 0.2; the tracker and the mover definition use 0.10)


def motion_from_history(hist):
    """Velocity of a detection from its world positions [(t, x, y), ...] taken while the rover may be driving, or None.
    A 2D LiDAR centroid drifts with the viewpoint by up to the object radius, so only a net, straight displacement of at least
    MOVE_DISP_M over at least MOVE_SPAN_S counts as motion. The shortest recent window that has both is used (motion_window: a slow mover
    needs a longer one)."""
    from igvc_planning.mover_definition import motion_window
    hist = motion_window(hist, MOVE_SPAN_S, MOVE_DISP_M)
    if len(hist) < MOVE_MIN_N:
        return None
    t = np.array([h[0] for h in hist]); x = np.array([h[1] for h in hist]); y = np.array([h[2] for h in hist])
    span = t[-1] - t[0]
    if span < MOVE_SPAN_S or math.hypot(x[-1] - x[0], y[-1] - y[0]) < MOVE_DISP_M:
        return None
    tc = t - t.mean()
    den = float(np.dot(tc, tc))
    vx, vy = float(np.dot(tc, x - x.mean())) / den, float(np.dot(tc, y - y.mean())) / den
    rx, ry = x - x.mean() - vx * tc, y - y.mean() - vy * tc
    if math.sqrt(float(np.mean(rx * rx + ry * ry))) > MOVE_RMS_M:
        return None
    sp = math.hypot(vx, vy)
    return (vx, vy) if MOVE_MIN_SPEED <= sp <= 2.0 else None


RAY_TOL_M = 0.15         # m: a return this close to a spot (along the beam) is the spot itself


def ray_state(ranges, a0, inc, brg, rng, tol=RAY_TOL_M):
    """What the LiDAR says about a spot at bearing brg (rad) and range rng (m, LiDAR frame), from the raw scan
    (ranges[i] at angle a0 + i * inc; inf / nan / <= 0 = no return). Checks every beam that passes within tol of the spot.
    -> 'through' (every such beam goes clearly past it: the spot is empty), 'hit' (a beam returns at the spot), 'blocked'
    (something nearer hides it) or 'unseen' (outside the scan). Resolution-independent: a sparse wall seen at a shallow
    angle has gaps BETWEEN its points, but no beam passes THROUGH it, so its old spot is never 'through'."""
    r = np.asarray(ranges, dtype=float)
    if r.size == 0 or rng <= tol:
        return 'unseen'
    half = math.atan2(tol, rng)
    i0 = int(math.ceil((brg - half - a0) / inc))
    i1 = int(math.floor((brg + half - a0) / inc))
    k = int(round((brg - a0) / inc))
    if i1 < i0:
        i0 = i1 = k                                  # beams wider than the spot: the nearest beam
    i0, i1 = max(i0, 0), min(i1, r.size - 1)
    if i1 < i0 or k < -1 or k > r.size:
        return 'unseen'
    b = r[i0:i1 + 1]
    b = np.where(np.isfinite(b) & (b > 0.0), b, np.inf)
    if np.any(np.abs(b - rng) <= tol):
        return 'hit'
    if np.all(b > rng + tol):
        return 'through'
    return 'blocked'


def reflect(s, lo, hi):
    """Position on a line after reflecting at lo and hi (either may be +-inf = open end)."""
    s = np.asarray(s, dtype=float)
    if math.isinf(lo) and math.isinf(hi):
        return s
    if math.isinf(hi):
        return np.where(s < lo, 2.0 * lo - s, s)          # one bounce at lo, then it leaves
    if math.isinf(lo):
        return np.where(s > hi, 2.0 * hi - s, s)
    L = hi - lo
    if L < 1e-6:
        return np.full(s.shape, lo)
    q = np.mod(s - lo, 2.0 * L)
    return lo + np.where(q <= L, q, 2.0 * L - q)


def footprint_dist(x, y, th, px, py, half_l, half_w):
    """Distance from the rectangle footprint (centre x, y, heading th) to points px, py. Shapes broadcast."""
    dx, dy = px - x, py - y
    c, s = np.cos(th), np.sin(th)
    lx, ly = dx * c + dy * s, -dx * s + dy * c
    return np.hypot(np.maximum(np.abs(lx) - half_l, 0.0), np.maximum(np.abs(ly) - half_w, 0.0))


class Mover:
    def __init__(self, t, x, y, vx, vy, r):
        self.hist = [(x, y)]
        self.turns = []                  # world points where it was seen to reverse
        self.t, self.x, self.y, self.vx, self.vy, self.r = t, x, y, vx, vy, r
        self.far = (x, y)                # furthest point along the current direction of motion
        self.recent = [(t, x, y)]        # sightings of the last 3 s (change detection)
        self.stopped = False
        self.changed_t = -1e9            # time of the last stop / restart / speed change / reversal seen
        self._off = 0                    # consecutive sightings whose fitted speed is off the model
        self.v_go = math.hypot(vx, vy)   # last moving speed (a stopped mover may go again at about this)

    @property
    def speed(self):
        return math.hypot(self.vx, self.vy)

    def axis(self):
        sp = self.speed
        return (self.vx / sp, self.vy / sp) if sp > 1e-6 else (1.0, 0.0)

    def update(self, t, x, y, vx=None, vy=None, r=None):
        """New sighting. vx, vy: a fresh velocity measurement (rover still), or None (keep the speed, check for a turn from the
        positions: the velocity is not re-measured while the rover drives)."""
        ux, uy = self.axis()
        if vx is not None and (vx * self.vx + vy * self.vy) < 0.0 and math.hypot(vx, vy) > 0.1:
            self._turn(ux, uy)
            self.vx, self.vy = vx, vy
        elif vx is not None:
            self.vx, self.vy = vx, vy
        else:
            back = (self.far[0] - x) * ux + (self.far[1] - y) * uy
            if back > TURN_BACK_M:
                self._turn(ux, uy)
                self.vx, self.vy = -self.vx, -self.vy
        self.recent = [q for q in self.recent if t - q[0] <= 3.0] + [(t, x, y)]
        self._check_change(t, x, y, fresh=vx is not None)
        ux, uy = self.axis()
        if (x - self.far[0]) * ux + (y - self.far[1]) * uy > 0.0:
            self.far = (x, y)
        if r is not None:
            self.r = r
        self.t, self.x, self.y = t, x, y
        hx, hy = self.hist[-1]
        if math.hypot(x - hx, y - hy) >= HIST_STEP_M:
            self.hist.append((x, y))
            if len(self.hist) > 200:
                self.hist = self.hist[-200:]

    def _check_change(self, t, x, y, fresh=False):
        """Stop / restart / speed change / reversal from the positions of the last seconds (see the module doc)."""
        rc = self.recent
        win = [q for q in rc if t - q[0] <= STOP_S + 1e-6]
        if not self.stopped:
            if len(win) >= 3 and t - win[0][0] >= STOP_S - 0.15 and max(math.hypot(q[1] - win[0][1], q[2] - win[0][2]) for q in win) < STOP_M:
                self.stopped, self.changed_t, self.turn_t = True, t, []
                self.v_go = max(self.speed, self.v_go)
                return
        else:
            go = [q for q in rc if t - q[0] <= GO_S + 1e-6]
            if go and math.hypot(x - go[0][1], y - go[0][2]) >= GO_M:
                self.stopped, self.changed_t, self.turn_t = False, t, []
                dt = max(t - go[0][0], 1e-3)
                self.vx, self.vy = (x - go[0][1]) / dt, (y - go[0][2]) / dt
                self.far = (x, y)
            return
        if fresh:
            self._off = 0
            return
        fit = [q for q in rc if t - q[0] <= REFIT_S + 1e-6]
        if len(fit) < 4 or fit[-1][0] - fit[0][0] < REFIT_S - 0.3:
            return
        tt = np.array([q[0] for q in fit]); xx = np.array([q[1] for q in fit]); yy = np.array([q[2] for q in fit])
        tc = tt - tt.mean()
        den = float(np.dot(tc, tc))
        fvx, fvy = float(np.dot(tc, xx - xx.mean())) / den, float(np.dot(tc, yy - yy.mean())) / den
        ux, uy = self.axis()
        along = fvx * ux + fvy * uy
        if abs(abs(along) - self.speed) > max(0.08, REFIT_TOL * self.speed) and along > 0.0:
            self._off += 1
            if self._off >= 2:
                self.vx, self.vy, self.changed_t, self.turn_t, self._off = along * ux, along * uy, t, [], 0
        else:
            self._off = 0

    def _turn(self, ux, uy):
        self.turns.append(self.far)
        self.turns = self.turns[-6:]
        self.turn_t = (getattr(self, 'turn_t', []) + [self.t])[-6:]
        self.far = (self.x, self.y)

    def period(self):
        """Patrol period (s): median time between turns at the SAME end (every second turn), from >= 3 turns; None if unknown
        or irregular (spread > 25 %). Senior's advice 2026-12-04: detect the periodicity of a patrol, then map it."""
        tt = getattr(self, 'turn_t', [])
        if len(tt) < 3:
            return None
        ps = sorted(tt[i] - tt[i - 2] for i in range(2, len(tt)))
        med = ps[len(ps) // 2]
        if med <= 0.5 or (ps[-1] - ps[0]) > 0.25 * med:
            return None
        return med

    def extents(self, pad=False):
        """(lo, hi) along the axis, relative to the last seen position. Open (inf) on a side with no seen turn point."""
        ux, uy = self.axis()
        s = [(hx - self.x) * ux + (hy - self.y) * uy for hx, hy in self.hist]
        lo, hi = min(s + [0.0]), max(s + [0.0])
        ts = [(tx - self.x) * ux + (ty - self.y) * uy for tx, ty in self.turns]
        lo_k = any(v <= lo + 0.4 for v in ts)
        hi_k = any(v >= hi - 0.4 for v in ts)
        if lo_k:
            lo = min([lo] + ts)
        if hi_k:
            hi = max([hi] + ts)
        if getattr(self, 'assume_turn', False):
            # a mover crossing the rover's path whose end was never seen as a turn: it may turn back at any time (a patrol: S9 Gazebo
            # run 10, the model said "keeps leaving the lane", the rover drove in, the patrol turned and swept it). The unseen end is
            # taken just beyond the furthest point seen so far; it moves out as the mover is seen going further.
            self.ends_known = lo_k and hi_k
            # Timing (predict) reflects at the SEEN extents: an unknown end means 'it may turn at the furthest point seen', so the door
            # stays shut until the turn has been seen once. Padding the turn points outward delays the predicted return across the
            # lane and opens the door after the real window has closed. The padded extents are for the spatial band only.
            if pad:
                return lo - (TURN_PAD_M if lo_k else ASSUME_END_M), hi + (TURN_PAD_M if hi_k else ASSUME_END_M)
            return lo, hi
        return (lo if lo_k else -math.inf), (hi if hi_k else math.inf)

    def predict(self, now, tt, pad=False):
        """World positions and sigma at times now + tt (array). A stopped mover is predicted where it stands (its band and the
        hold of crossing_wait cover a restart)."""
        ux, uy = self.axis()
        lo, hi = self.extents(pad)
        lag = max(0.0, now - self.t)
        sp = 0.0 if getattr(self, 'stopped', False) else self.speed
        s = reflect(sp * (np.asarray(tt, dtype=float) + lag), lo, hi)
        sig = np.minimum(SIGMA0 + SIGMA_RATE * (np.asarray(tt, dtype=float) + min(lag, 5.0)), SIGMA_MAX)
        return self.x + s * ux, self.y + s * uy, sig

    def band(self, now):
        """(px, py) of the band discs (radius self.r)."""
        hx = np.array([h[0] for h in self.hist])
        hy = np.array([h[1] for h in self.hist])
        px, py, _ = self.predict(now, np.arange(0.0, BAND_AHEAD_S + 1e-9, 0.3), pad=True)
        return np.concatenate([hx, px]), np.concatenate([hy, py])


def band_clearance(movers, now, x, y, th, half_l, half_w, pad):
    """Footprint clearance (steps,) to the bands of all movers; 9.0 where none."""
    out = np.full(np.shape(x), 9.0)
    for m in movers:
        px, py = m.band(now)
        d = footprint_dist(x[:, None], y[:, None], th[:, None], px[None, :], py[None, :], half_l, half_w) - (m.r + pad)
        out = np.minimum(out, d.min(axis=1))
    return out


def timed_clearance(movers, now, x, y, th, dt, half_l, half_w, pad):
    """Footprint clearance (steps,) at step i (time (i+1) dt) to each mover's predicted position at that time, minus sigma."""
    out = np.full(np.shape(x), 9.0)
    tt = dt * np.arange(1, np.shape(x)[0] + 1)
    for m in movers:
        px, py, sig = m.predict(now, tt)
        out = np.minimum(out, footprint_dist(x, y, th, px, py, half_l, half_w) - (m.r + pad + sig))
    return out


def door_open(movers, now, x, y, th, dt, half_l, half_w, pad, margin):
    """An arc (extended to the look-ahead) may enter / stay in a band only if it is clear of every predicted mover until its
    footprint has left all bands (plus 0.5 s). -> (open, timed clearance (steps,), band clearance (steps,))."""
    bc = band_clearance(movers, now, x, y, th, half_l, half_w, pad)
    tc = timed_clearance(movers, now, x, y, th, dt, half_l, half_w, pad)
    inside = np.nonzero(bc < margin)[0]
    if inside.size == 0:
        return True, tc, bc
    k = min(len(x), int(inside[-1]) + 1 + int(round(0.5 / dt)))
    return bool(np.all(tc[:k] >= margin)), tc, bc


WALL_NEAR_M = 0.30      # m: scan points this close to a detection describe its local shape
WALL_FLAT_M = 0.035     # m: their spread across the fitted line is below this: flat (a wall face, or a box face)
WALL_FAR = (0.40, 1.20) # m: points this far from the detection ...
WALL_ON_M = 0.06        # m: ... and this close to the same line continue it
WALL_MIN_PTS = 4
WALL_NEAR_MAX_M = 0.60  # m: sparse case: the WALL_MIN_PTS nearest points, if all within this


def on_straight_wall(P, cx, cy):
    """True when the detection at (cx, cy) is a piece of a long straight structure (a wall): its nearby scan points P (N, 2) are
    flat and the same line continues more than WALL_FAR[0] m past it. A partly seen wall gives a centroid that slides with the rover,
    so it looks like a mover (S1 tunnel 2026-12-03: wall piece tracked at -0.65 m/s, rover backed off and stalled). A mover (person,
    barrel, box <= 0.8 m) ends within WALL_FAR[0] of its centre, so the line does not continue."""
    P = np.asarray(P, dtype=float)
    if P.shape[0] < WALL_MIN_PTS:
        return False
    d = np.hypot(P[:, 0] - cx, P[:, 1] - cy)
    near = P[d < WALL_NEAR_M]
    if near.shape[0] < WALL_MIN_PTS:                         # far / shallow-angle wall: its points are sparse (1 deg beams ~0.3 m apart)
        idx = np.argsort(d)[:WALL_MIN_PTS]
        if d[idx[-1]] > WALL_NEAR_MAX_M:
            return False
        near = P[idx]
    m = near.mean(axis=0)
    w, v = np.linalg.eigh(np.cov((near - m).T))
    if math.sqrt(max(float(w[0]), 0.0)) > WALL_FLAT_M:
        return False                                         # curved or blob-like: a cylinder, a person
    n = v[:, 0]                                              # normal of the line
    far = P[(d >= WALL_FAR[0]) & (d <= WALL_FAR[1])]
    on = np.abs((far - m) @ n) < WALL_ON_M
    return int(np.count_nonzero(on)) >= WALL_MIN_PTS
