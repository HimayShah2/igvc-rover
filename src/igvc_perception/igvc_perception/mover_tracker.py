"""Mover candidate tracker of dynamic_obstacle_node (Block 2, 2026-12-23). No ROS imports: unit-tested on its own.

Input per /obstacle_list frame: clusters (x, y, radius) in the LiDAR frame, the frame time, and the rover pose (x, y, yaw) in the odom frame
AT THAT TIME (the node interpolates its /pose history to the scan stamp, so pose latency does not smear static things during a turn).
A cluster is a mover candidate only when its track passes, for N CONSECUTIVE frames (consecutive_frames_req):
  view      the cluster lies inside the LiDAR view minus a margin (view_half_angle_rad, view_max_range_m): at the edge of the view the
            visible part of a wall or a big object changes from frame to frame, so its centroid slides.
  chain     touching clusters (chain_gap_m) are merged first: a wall comes as a chain of <= 0.45 m pieces (then too big for the size
            gate), a 0.5 m barrel as two pieces (then one detection).
  size      diameter (2 x radius) within [min_diameter_m, max_diameter_m].
  turn      the rover yaw rate is below max_rover_turn_rad_s (a fast turn sweeps static things; the pose and the scan are never exactly
            in step). A faster turn resets the count of every track. Below it the turn is compensated (Block 2b): the pose is taken at the
            scan stamp (pose_at, extrapolated over a short pose gap), and the speed gate grows by the error a pose timing error of
            ego_sigma_s makes at that range and yaw rate (ego margin), so a slow turn on a curve no longer blinds the tracker.
  wall      a detection near a piece of a recently seen wall chain (3+ pieces, or 2 pieces larger than max_diameter_m + WALL_EXTRA_M, within
            the last WALL_MEM_S, world frame)
            is a cut piece of that wall: when a dropout breaks the chain, the piece slides along the wall like a slow mover.
  size      a track merged from pieces (merge_chains) keeps its radius within max(SIZE_JUMP_M, SIZE_JUMP_F x median) over NET_WIN_S: when
            a piece of a board or box drops in and out of the scan, the merged centroid jumps by the piece, along the structure. (A single
            cluster partly hidden behind a pole changes size too, but is not merged: not gated.)
  one end   an unconfirmed track whose radius changes by about as much as it moves keeps one end in place: the far end of a board cut
            at the 0.45 m span limit, while the cut slides (both ends of a mover move). A confirmed track is not checked (a mover coming
            out from behind a pole looks the same).
  speed     world-frame speed from a >= BASE_S baseline within [speed_threshold + ego margin, max_speed]. A slow track (less than
            BASE_DISP_M over BASE_S) takes a longer baseline, up to SLOW_BASE_S, so 3 cm of centroid noise does not read as 0.1 m/s.
  direction the velocity direction stays within dir_tol_deg of the previous frame's direction.
  ego lock  with the rover moving or turning, the world velocity must differ by >= ego_min_rel_speed from the velocity a point FIXED in the
            rover frame would have there (rover velocity + yaw rate x lever arm): a cluster that keeps a fixed place in the rover frame is
            a view artefact (the visible end of a wall that moves with the rover), not a mover.
  recent    the displacement over the last RECENT_S follows the velocity (a single hop is not motion).
  no jump   no frame-to-frame step faster than max_step_speed (a hop between wall fragments restarts the track history).
A confirmed track keeps its confirmation through up to KEEP_FRAMES frames that fail only a soft check (Block 2b: a 0.1 m/s mover's
measured speed dips below the gate now and then; the planner needs its sightings without gaps).
  net move  the net world displacement over the last NET_WIN_S is >= 0.8 x speed_threshold x the span, and over the whole history
            (<= HIST_S) >= min_net_m (the cut point of a 0.45 m cluster slides along a short wall, but only by a few cm).
Association is one-to-one (greedy, nearest first) against each track's predicted position, within match_dist_limit: two cones next to each
other never share a track, so an ID swap cannot look like motion. A track not seen for MISS_S is dropped; a CONFIRMED track is held
through an occlusion or dropout for coast_s at its predicted position (association gate widened with the gap), and keeps its confirmation
when it is found again there (Block 2b: several movers, one hidden behind another or behind a pole).
The planner (local_planner_node: mover_definition.judge + crossing_wait rest check) still applies the full mover definition on top.
"""
import math
from dataclasses import dataclass, field


@dataclass
class TrackerParams:
    speed_threshold: float = 0.10
    max_speed: float = 0.6
    match_dist_limit: float = 0.6
    consecutive_frames_req: int = 4
    min_diameter_m: float = 0.1
    max_diameter_m: float = 0.8
    view_half_angle_rad: float = 1.807    # half of the 230 deg LiDAR view (owner 2026-12-23) minus 0.2 rad; the node passes the robot_geometry value
    view_max_range_m: float = 5.8
    max_rover_turn_rad_s: float = 0.35  # rad/s: faster = every count reset (was 0.15 before the ego compensation, Block 2b)
    dir_tol_deg: float = 35.0
    ego_min_rel_speed: float = 0.12
    lidar_x: float = 0.28
    chain_gap_m: float = 0.20       # m: a cluster whose edge is this close to another cluster is a piece of a longer structure
    min_net_m: float = 0.2          # m: net world displacement over the track history (<= HIST_S) needed; a cut piece of a short wall slides less
    max_step_speed: float = 1.2     # m/s: a frame-to-frame step faster than this = the track jumped to another fragment / object
    ego_sigma_s: float = 0.03       # s: pose / scan timing error left after pose_at; at range r and yaw rate w it moves a static point by
                                    # r w ego_sigma_s, which the speed gate adds (x 2, over the baseline)
    coast_s: float = 1.5            # s: a confirmed track unseen this long is dropped (prediction through occlusion / dropouts)


BASE_S = 0.35       # s: velocity baseline (centroid jitter of a few cm over a 0.1 s step would read as 0.3 m/s)
SLOW_BASE_S = 1.2   # s: longest baseline, for a slow track (Block 2b: 0.10-0.15 m/s movers)
BASE_DISP_M = 0.10  # m: displacement wanted over the baseline before it is lengthened
WALL_MEM_S = 2.0    # s: life of the wall-chain pieces kept for the wall check
WALL_EXTRA_M = 0.4  # m: a 2-piece chain counts as a wall only above max_diameter_m + this
WALL_EXT_M = 0.35   # m: the remembered wall line is extended this far past its end pieces
WALL_TOL_M = 0.12   # m: a detection centre this close to a remembered wall line (beyond its half width) is a piece of it
SIZE_JUMP_M = 0.10  # m: cluster radius range over NET_WIN_S above max(this, SIZE_JUMP_F x median) = the visible part of a structure
SIZE_JUMP_F = 0.35  #    changes (a piece of a board drops in and out), so its centroid jumps: not a mover
END_FIXED_M = 0.04  # m: an unconfirmed track whose radius changes by more than max(this, END_FIXED_F x its net move over NET_WIN_S) has
END_FIXED_F = 0.5   #    one end fixed: a cut piece of a longer structure sliding with the view
NET_WIN_S = 1.0     # s: window of the net-displacement check
MISS_S = 0.5        # s: a track not seen this long is dropped
CENTRE_K = 0.7     # centroid -> centre shift along the line of sight, in cluster radii (near half of a cylinder)
RECENT_S = 0.15    # s: span of the recent-motion check
KEEP_FRAMES = 5    # frames a CONFIRMED track may fail a soft check (speed dips below the gate, net move, direction, no recent motion)
                   # before it loses the confirmation; any hard check (view, size, turn, wall, too fast, ego lock, jump) drops it at once
SOFT_REASONS = ('speed', 'net move', 'direction changed', 'no recent motion', 'baseline too short')
REACQ_S = 1.0      # s after a confirmed track is found again behind an occlusion: a too-high speed is soft too (twice KEEP_FRAMES)
HIST_S = 2.5        # s: history kept per track (a 0.1 m/s mover covers min_net_m in 2 s)


def _seg_dist(px, py, x0, y0, x1, y1):
    ex, ey = x1 - x0, y1 - y0
    L2 = ex * ex + ey * ey
    u = 0.0 if L2 < 1e-12 else min(1.0, max(0.0, ((px - x0) * ex + (py - y0) * ey) / L2))
    return math.hypot(px - x0 - u * ex, py - y0 - u * ey)


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def pose_at(hist, t, max_extrap=0.3):
    """Pose (x, y, yaw) at time t, linear interpolation in a [(t, x, y, yaw), ...] history (oldest first). Before the first: the first.
    After the last (the scan is newer than the latest /pose): extrapolated with the velocity and yaw rate of the last 0.2 s for up to
    max_extrap s (ego-motion compensation: a stale pose during a turn rotates every static point by yaw rate x pose age)."""
    if not hist:
        return None
    if t <= hist[0][0]:
        return hist[0][1:]
    if t >= hist[-1][0]:
        t1, x1, y1, a1 = hist[-1]
        old = [h for h in hist if t1 - h[0] >= 0.05]
        if not old or t - t1 <= 1e-6:
            return hist[-1][1:]
        t0, x0, y0, a0 = next((h for h in reversed(old) if t1 - h[0] >= 0.2), old[0])
        f = min(t - t1, max_extrap) / max(t1 - t0, 1e-3)
        return x1 + f * (x1 - x0), y1 + f * (y1 - y0), a1 + f * _wrap(a1 - a0)
    for (t0, x0, y0, a0), (t1, x1, y1, a1) in zip(hist, hist[1:]):
        if t0 <= t <= t1:
            f = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
            return x0 + f * (x1 - x0), y0 + f * (y1 - y0), a0 + f * _wrap(a1 - a0)
    return hist[-1][1:]


@dataclass
class Track:
    x: float
    y: float
    t: float
    hist: list = field(default_factory=list)    # [(t, x, y)]
    rhist: list = field(default_factory=list)   # [(t, cluster radius)] of the last NET_WIN_S
    count: int = 0
    vdir: object = None                         # direction (rad) of the last good velocity
    vx: float = 0.0
    vy: float = 0.0
    confirmed: bool = False
    soft_fails: int = 0                         # consecutive soft-failed frames of a confirmed track (hysteresis)
    reacq_t: float = -1e9                       # time it was found again after a gap > 0.25 s (occlusion)


class MoverTracker:
    def __init__(self, params=None):
        self.p = params or TrackerParams()
        self.tracks = []
        self.rover_hist = []        # [(t, x, y, yaw)] of the poses passed to update()
        self.last_reasons = []      # per detection of the last frame: why it is / is not a mover (debug, tests)
        self.walls = []             # [(t, x0, y0, x1, y1, half width)] world lines of recent wall chains (merge_chains)

    # ---------------------------------------------------------------- rover motion
    def _rover_motion(self, t):
        """(vx, vy, |yaw rate| max, signed mean yaw rate) of the rover over the last ~0.5 s of the poses given to update()."""
        h = [q for q in self.rover_hist if t - q[0] <= 0.5]
        if len(h) < 2 or h[-1][0] - h[0][0] < 1e-3:
            return 0.0, 0.0, 0.0, 0.0
        dt = h[-1][0] - h[0][0]
        yr = max(abs(_wrap(b[3] - a[3])) / max(b[0] - a[0], 1e-3) for a, b in zip(h, h[1:]))
        wm = sum(_wrap(b[3] - a[3]) for a, b in zip(h, h[1:])) / dt
        return (h[-1][1] - h[0][1]) / dt, (h[-1][2] - h[0][2]) / dt, yr, wm

    def _to_world(self, ox, oy, pose, rad=0.05):
        rx, ry, ryaw = pose
        # centre, not centroid: the LiDAR sees only the near side of a round object, so the centroid of its points lies about
        # CENTRE_K x radius towards the LiDAR and swings round the centre as the viewpoint moves (a fake velocity while driving past)
        rng = math.hypot(ox, oy)
        k = 1.0 + CENTRE_K * max(rad - 0.05, 0.0) / rng if rng > 0.1 else 1.0
        lx, ly = ox * k + self.p.lidar_x, oy * k
        c, s = math.cos(ryaw), math.sin(ryaw)
        return rx + lx * c - ly * s, ry + lx * s + ly * c

    def _in_view(self, ox, oy, rad=0.05):
        """The WHOLE cluster (centroid + its extent) lies inside the view minus the margins: a piece cut by the range limit or the edge
        of the field of view changes its visible part from frame to frame."""
        rng = math.hypot(ox, oy)
        ext = max(rad - 0.05, 0.0)
        half = math.atan2(ext, rng) if rng > 1e-6 else 0.0
        return abs(math.atan2(oy, ox)) + half <= self.p.view_half_angle_rad and 0.0 < rng + ext <= self.p.view_max_range_m

    # ---------------------------------------------------------------- main step
    @staticmethod
    def merge_chains(detections, gap):
        """lidar_obstacle_node cuts every cluster at 0.45 m span, so one object wider than that (a 0.5 m barrel seen from the side) and a
        wall both come as a chain of touching pieces whose cut points slide as the view changes. Pieces whose edges are within `gap` are
        merged into one detection: -> [((x, y, radius), [member indices])]. A long chain (wall) becomes one big detection: the size gate
        rejects it."""
        n = len(detections)
        parent = list(range(n))

        def root(i):
            while parent[i] != i:
                parent[i] = parent[parent[i]]
                i = parent[i]
            return i
        for i in range(n):
            xi, yi, ri = detections[i]
            for j in range(i + 1, n):
                xj, yj, rj = detections[j]
                if math.hypot(xi - xj, yi - yj) - (ri - 0.05) - (rj - 0.05) < gap:
                    parent[root(i)] = root(j)
        groups = {}
        for i in range(n):
            groups.setdefault(root(i), []).append(i)
        out = []
        for mem in groups.values():
            if len(mem) == 1:
                out.append((tuple(detections[mem[0]]), mem))
                continue
            w = [max(detections[i][2] - 0.05, 0.01) for i in mem]
            cx = sum(detections[i][0] * wi for i, wi in zip(mem, w)) / sum(w)
            cy = sum(detections[i][1] * wi for i, wi in zip(mem, w)) / sum(w)
            r = max(math.hypot(detections[i][0] - cx, detections[i][1] - cy) + detections[i][2] - 0.05 for i in mem) + 0.05
            out.append(((cx, cy, r), mem))
        return out

    def update(self, t, detections, pose):
        """detections: [(x, y, radius)] in the LiDAR frame (lidar_obstacle_node clusters); touching pieces are merged first (merge_chains).
        -> list of indices into `detections` that belong to confirmed mover candidates this frame."""
        groups = self.merge_chains(list(detections), self.p.chain_gap_m)
        self.walls = [w for w in self.walls if t - w[0] <= WALL_MEM_S]
        if pose is not None:
            for (gx, gy, gr), mem in groups:
                if len(mem) >= 3 or (len(mem) >= 2 and 2.0 * gr > self.p.max_diameter_m + WALL_EXTRA_M):
                    # a wall chain (3+ pieces, or 2 pieces clearly too big for a mover; a 0.6 m barrel cut in two reads up to 0.85 m):
                    # remember the line it lies on (world), extended by WALL_EXT_M past its end pieces: the last piece before the range
                    # limit or a gap is often cut off the chain, and it slides along the wall with the rover
                    pts = [self._to_world(detections[i][0], detections[i][1], pose) for i in mem]
                    rs = [detections[i][2] for i in mem]
                    cx_ = sum(q[0] for q in pts) / len(pts)
                    cy_ = sum(q[1] for q in pts) / len(pts)
                    sxx = sum((q[0] - cx_) ** 2 for q in pts)
                    syy = sum((q[1] - cy_) ** 2 for q in pts)
                    sxy = sum((q[0] - cx_) * (q[1] - cy_) for q in pts)
                    th_ = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
                    ux_, uy_ = math.cos(th_), math.sin(th_)
                    pr = [((q[0] - cx_) * ux_ + (q[1] - cy_) * uy_, r_) for q, r_ in zip(pts, rs)]
                    lo = min(a - (r_ - 0.05) for a, r_ in pr) - WALL_EXT_M
                    hi = max(a + (r_ - 0.05) for a, r_ in pr) + WALL_EXT_M
                    wid = max(abs(-(q[0] - cx_) * uy_ + (q[1] - cy_) * ux_) for q in pts) + 0.05
                    self.walls.append((t, cx_ + lo * ux_, cy_ + lo * uy_, cx_ + hi * ux_, cy_ + hi * uy_, wid))
        idx = self._update_merged(t, [g[0] for g in groups], pose, [len(g[1]) for g in groups])
        reasons = [''] * len(detections)
        for g, why in zip(groups, self.last_reasons):
            for i in g[1]:
                reasons[i] = why
        self.last_reasons = reasons
        return sorted(i for k in idx for i in groups[k][1])

    def _update_merged(self, t, detections, pose, pieces=None):
        """detections: [(x, y, radius)] in the LiDAR frame; pose: (x, y, yaw) at time t, or None (no pose: nothing is a mover).
        -> list of indices into `detections` that are confirmed mover candidates this frame."""
        p = self.p
        self.last_reasons = ['' for _ in detections]
        if pose is None:
            self.tracks = []
            for i in range(len(detections)):
                self.last_reasons[i] = 'no pose'
            return []
        self.rover_hist.append((t, pose[0], pose[1], pose[2]))
        self.rover_hist = [q for q in self.rover_hist if t - q[0] <= 2.0]
        rvx, rvy, yaw_rate, wm = self._rover_motion(t)
        turning = yaw_rate >= p.max_rover_turn_rad_s
        rover_moving = math.hypot(rvx, rvy) > 0.08 or abs(wm) > 0.05

        self.tracks = [tr for tr in self.tracks if t - tr.t <= (p.coast_s if tr.confirmed else MISS_S)]
        world = [self._to_world(d[0], d[1], pose, d[2]) for d in detections]
        # one-to-one association, nearest pairs first, against the predicted track position
        pairs = []
        for i, (wx, wy) in enumerate(world):
            for j, tr in enumerate(self.tracks):
                dt = t - tr.t
                px, py = tr.x + tr.vx * dt, tr.y + tr.vy * dt
                d = math.hypot(wx - px, wy - py)
                if d < p.match_dist_limit + min(0.3 * max(dt - 0.15, 0.0), 0.4):    # gate widened with the gap (held through occlusion)
                    pairs.append((d, i, j))
        pairs.sort()
        det_tr, used = {}, set()
        for d, i, j in pairs:
            if i in det_tr or j in used:
                continue
            det_tr[i] = j
            used.add(j)

        new_tracks, out = [], []
        for i, (ox, oy, rad) in enumerate(detections):
            wx, wy = world[i]
            if i not in det_tr:
                new_tracks.append(Track(wx, wy, t, hist=[(t, wx, wy)]))
                self.last_reasons[i] = 'new track'
                continue
            tr = self.tracks[det_tr[i]]
            gap = t - tr.t
            if gap > 0.25:      # found again after a dropout: the step is measured against the prediction, not the last sighting
                tr.reacq_t = t
                step = math.hypot(wx - tr.x - tr.vx * gap, wy - tr.y - tr.vy * gap) / gap + math.hypot(tr.vx, tr.vy)
            else:
                step = math.hypot(wx - tr.x, wy - tr.y) / max(gap, 1e-3)
            jumped = step > p.max_step_speed
            if jumped:
                # a hop between wall fragments / neighbouring objects: restart the history, it is not motion
                tr.hist, tr.vx, tr.vy, tr.vdir = [], 0.0, 0.0, None
                tr.confirmed, tr.soft_fails = False, 0
            tr.hist = [h for h in tr.hist if t - h[0] <= HIST_S] + [(t, wx, wy)]
            tr.x, tr.y, tr.t = wx, wy, t
            tr.rhist = [q for q in tr.rhist if t - q[0] <= NET_WIN_S] + [(t, rad, pieces[i] if pieces else 1)]
            rr_ = [q[1] for q in tr.rhist]
            multi_ = any(q[2] >= 2 for q in tr.rhist)       # merged from pieces in the window (a partly hidden single cluster is not)
            why = ''
            sp_low = False
            base = [h for h in tr.hist if t - h[0] >= BASE_S]
            if not base:
                why = 'baseline too short'
            else:
                b = base[-1]
                if math.hypot(wx - b[1], wy - b[2]) < BASE_DISP_M:
                    # slow track: lengthen the baseline (up to SLOW_BASE_S) until it spans BASE_DISP_M, so centroid noise stays small
                    for h in reversed(base):
                        if t - h[0] > SLOW_BASE_S:
                            break
                        b = h
                        if math.hypot(wx - h[1], wy - h[2]) >= BASE_DISP_M:
                            break
                bdt = t - b[0]
                vx, vy = (wx - b[1]) / bdt, (wy - b[2]) / bdt
                sp = math.hypot(vx, vy)
                # ego margin: a pose timing error of ego_sigma_s during a turn at yaw_rate moves a static point at range rng by
                # rng x yaw_rate x ego_sigma_s; that much over the baseline (x 2) is added to the speed gate
                rng_ = math.hypot(ox + p.lidar_x, oy)
                thr = p.speed_threshold + 2.0 * p.ego_sigma_s * yaw_rate * rng_ / bdt
                # velocity a point fixed in the rover frame has at this spot: rover velocity + yaw rate x lever arm
                fvx, fvy = rvx - wm * (wy - pose[1]), rvy + wm * (wx - pose[0])
                tr.vx, tr.vy = (vx, vy) if sp <= p.max_speed * 2.0 else (0.0, 0.0)
                win = [h for h in tr.hist if t - h[0] <= NET_WIN_S]
                span = t - win[0][0]
                net = math.hypot(wx - win[0][1], wy - win[0][2])
                d_ok = p.min_diameter_m <= 2.0 * rad <= p.max_diameter_m
                if not self._in_view(ox, oy, rad):
                    why = 'edge of the LiDAR view'
                elif not d_ok:
                    why = f'cluster size {2.0 * rad:.2f} m'
                elif turning:
                    why = f'rover turning {yaw_rate:.2f} rad/s'
                elif any(_seg_dist(wx, wy, q[1], q[2], q[3], q[4]) < q[5] + WALL_TOL_M for q in self.walls):
                    why = 'piece of a wall chain seen in the last 2 s'
                elif multi_ and max(rr_) - min(rr_) > max(SIZE_JUMP_M, SIZE_JUMP_F * sorted(rr_)[len(rr_) // 2]):
                    why = f'cluster size unstable ({min(rr_):.2f}-{max(rr_):.2f} m radius)'
                elif not tr.confirmed and len(rr_) >= 6 and abs(sorted(rr_[-3:])[1] - sorted(rr_[:3])[1]) > max(END_FIXED_M, END_FIXED_F * net):
                    # the radius changes by about as much as the centroid moves: one end of the cluster stays put (the far end of a board
                    # or wall cut at the 0.45 m span limit) while the cut end slides. Both ends of a real mover move.
                    why = f'one end fixed (radius {sorted(rr_[:3])[1]:.2f} -> {sorted(rr_[-3:])[1]:.2f} m while it moved {net:.2f} m)'
                elif not thr <= sp <= p.max_speed:
                    why = f'speed {sp:.2f} m/s (gate {thr:.2f})'
                    sp_low = sp < thr
                elif tr.vdir is not None and abs(math.degrees(_wrap(math.atan2(vy, vx) - tr.vdir))) > p.dir_tol_deg:
                    why = 'direction changed'
                elif rover_moving and math.hypot(vx - fvx, vy - fvy) < p.ego_min_rel_speed:
                    why = 'moves with the rover (view artefact)'
                elif span < BASE_S or net < 0.8 * p.speed_threshold * span:
                    why = f'net move {net:.2f} m in {span:.2f} s'
                elif math.hypot(wx - tr.hist[0][1], wy - tr.hist[0][2]) < p.min_net_m:
                    why = f'net move {math.hypot(wx - tr.hist[0][1], wy - tr.hist[0][2]):.2f} m < {p.min_net_m:.2f} m'
                else:
                    # the motion must go on NOW: one hop between fragments (across a dropout) gives a baseline velocity for several frames,
                    # but no recent motion. Displacement over the last >= RECENT_S along the velocity >= half of what the velocity predicts.
                    rec = [h for h in tr.hist if t - h[0] >= RECENT_S]
                    if rec:
                        r_ = rec[-1]
                        along = ((wx - r_[1]) * vx + (wy - r_[2]) * vy) / max(sp, 1e-6)
                        if along < 0.5 * sp * (t - r_[0]):
                            why = 'no recent motion (a hop, not a mover)'
                if why:
                    tr.vdir = math.atan2(vy, vx) if thr <= sp <= p.max_speed else None
                else:
                    tr.vdir = math.atan2(vy, vx)
            emerging = t - tr.reacq_t < REACQ_S         # coming out from behind something: its centroid is biased until fully seen
            soft = (why.startswith(SOFT_REASONS) and not why.startswith('speed') or (why.startswith('speed') and sp_low)
                    or (emerging and why.startswith('speed')))
            if why and tr.confirmed and soft and tr.soft_fails < (2 * KEEP_FRAMES if emerging else KEEP_FRAMES):
                tr.soft_fails += 1          # hysteresis: a confirmed slow mover whose speed / net move dips for a few frames stays confirmed
            elif why:
                tr.count = 0
                tr.confirmed = False
                tr.soft_fails = 0
            else:
                tr.count += 1
                tr.soft_fails = 0
                tr.confirmed = tr.count >= p.consecutive_frames_req
            self.last_reasons[i] = why or ('mover' if tr.confirmed else f'consistent {tr.count}/{p.consecutive_frames_req}')
            if tr.confirmed:
                out.append(i)
            new_tracks.append(tr)
        # tracks not seen this frame are kept (dropout) until MISS_S
        seen = set(det_tr.values())
        new_tracks += [tr for j, tr in enumerate(self.tracks) if j not in seen]
        self.tracks = new_tracks
        if turning:
            for tr in self.tracks:
                tr.count, tr.confirmed = 0, False
        return out
