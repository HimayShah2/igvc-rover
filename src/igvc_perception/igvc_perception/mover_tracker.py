"""Mover candidate tracker of dynamic_obstacle_node (Block 2, 2026-12-23). No ROS imports: unit-tested on its own.

Input per /obstacle_list frame: clusters (x, y, radius) in the LiDAR frame, the frame time, and the rover pose (x, y, yaw) in the odom frame
AT THAT TIME (the node interpolates its /pose history to the scan stamp, so pose latency does not smear static things during a turn).
A cluster is a mover candidate only when its track passes, for N CONSECUTIVE frames (consecutive_frames_req):
  view      the cluster lies inside the LiDAR view minus a margin (view_half_angle_rad, view_max_range_m): at the edge of the view the
            visible part of a wall or a big object changes from frame to frame, so its centroid slides.
  chain     touching clusters (chain_gap_m) are merged first: a wall comes as a chain of <= 0.45 m pieces (then too big for the size
            gate), a 0.5 m barrel as two pieces (then one detection).
  size      diameter (2 x radius) within [min_diameter_m, max_diameter_m].
  turn      the rover yaw rate is below max_rover_turn_rad_s (a turning scan sweeps static things; the pose and the scan are never exactly
            in step). A faster turn resets the count of every track.
  speed     world-frame speed from a >= BASE_S baseline within [speed_threshold, max_speed].
  direction the velocity direction stays within dir_tol_deg of the previous frame's direction.
  ego lock  with the rover moving, the world velocity must differ from the rover velocity by >= ego_min_rel_speed: a cluster that keeps a
            fixed place in the rover frame is a view artefact (the visible end of a wall that moves with the rover), not a mover.
  recent    the displacement over the last RECENT_S follows the velocity (a single hop is not motion).
  no jump   no frame-to-frame step faster than max_step_speed (a hop between wall fragments restarts the track history).
  net move  the net world displacement over the last NET_WIN_S is >= 0.8 x speed_threshold x the span, and over the whole history
            (<= HIST_S) >= min_net_m (the cut point of a 0.45 m cluster slides along a short wall, but only by a few cm).
Association is one-to-one (greedy, nearest first) against each track's predicted position, within match_dist_limit: two cones next to each
other never share a track, so an ID swap cannot look like motion. A track not seen for MISS_S is dropped.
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
    max_rover_turn_rad_s: float = 0.15
    dir_tol_deg: float = 35.0
    ego_min_rel_speed: float = 0.12
    lidar_x: float = 0.28
    chain_gap_m: float = 0.20       # m: a cluster whose edge is this close to another cluster is a piece of a longer structure
    min_net_m: float = 0.2          # m: net world displacement over the track history (<= HIST_S) needed; a cut piece of a short wall slides less
    max_step_speed: float = 1.2     # m/s: a frame-to-frame step faster than this = the track jumped to another fragment / object


BASE_S = 0.35       # s: velocity baseline (centroid jitter of a few cm over a 0.1 s step would read as 0.3 m/s)
NET_WIN_S = 1.0     # s: window of the net-displacement check
MISS_S = 0.5        # s: a track not seen this long is dropped
CENTRE_K = 0.7     # centroid -> centre shift along the line of sight, in cluster radii (near half of a cylinder)
RECENT_S = 0.15    # s: span of the recent-motion check
HIST_S = 2.5        # s: history kept per track (a 0.1 m/s mover covers min_net_m in 2 s)


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def pose_at(hist, t):
    """Pose (x, y, yaw) at time t, linear interpolation in a [(t, x, y, yaw), ...] history (oldest first). Outside: nearest end."""
    if not hist:
        return None
    if t <= hist[0][0]:
        return hist[0][1:]
    if t >= hist[-1][0]:
        return hist[-1][1:]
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
    count: int = 0
    vdir: object = None                         # direction (rad) of the last good velocity
    vx: float = 0.0
    vy: float = 0.0
    confirmed: bool = False


class MoverTracker:
    def __init__(self, params=None):
        self.p = params or TrackerParams()
        self.tracks = []
        self.rover_hist = []        # [(t, x, y, yaw)] of the poses passed to update()
        self.last_reasons = []      # per detection of the last frame: why it is / is not a mover (debug, tests)

    # ---------------------------------------------------------------- rover motion
    def _rover_motion(self, t):
        """(vx, vy, |yaw rate|) of the rover over the last ~0.5 s of the poses given to update()."""
        h = [q for q in self.rover_hist if t - q[0] <= 0.5]
        if len(h) < 2 or h[-1][0] - h[0][0] < 1e-3:
            return 0.0, 0.0, 0.0
        dt = h[-1][0] - h[0][0]
        yr = max(abs(_wrap(b[3] - a[3])) / max(b[0] - a[0], 1e-3) for a, b in zip(h, h[1:]))
        return (h[-1][1] - h[0][1]) / dt, (h[-1][2] - h[0][2]) / dt, yr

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
        idx = self._update_merged(t, [g[0] for g in groups], pose)
        reasons = [''] * len(detections)
        for g, why in zip(groups, self.last_reasons):
            for i in g[1]:
                reasons[i] = why
        self.last_reasons = reasons
        return sorted(i for k in idx for i in groups[k][1])

    def _update_merged(self, t, detections, pose):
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
        rvx, rvy, yaw_rate = self._rover_motion(t)
        turning = yaw_rate >= p.max_rover_turn_rad_s
        rover_moving = math.hypot(rvx, rvy) > 0.08

        self.tracks = [tr for tr in self.tracks if t - tr.t <= MISS_S]
        world = [self._to_world(d[0], d[1], pose, d[2]) for d in detections]
        # one-to-one association, nearest pairs first, against the predicted track position
        pairs = []
        for i, (wx, wy) in enumerate(world):
            for j, tr in enumerate(self.tracks):
                dt = t - tr.t
                px, py = tr.x + tr.vx * dt, tr.y + tr.vy * dt
                d = math.hypot(wx - px, wy - py)
                if d < p.match_dist_limit:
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
            step = math.hypot(wx - tr.x, wy - tr.y) / max(t - tr.t, 1e-3)
            if step > p.max_step_speed:
                # a hop between wall fragments / neighbouring objects: restart the history, it is not motion
                tr.hist, tr.vx, tr.vy, tr.vdir = [], 0.0, 0.0, None
            tr.hist = [h for h in tr.hist if t - h[0] <= HIST_S] + [(t, wx, wy)]
            tr.x, tr.y, tr.t = wx, wy, t
            why = ''
            base = [h for h in tr.hist if t - h[0] >= BASE_S]
            if not base:
                why = 'baseline too short'
            else:
                b = base[-1]
                vx, vy = (wx - b[1]) / (t - b[0]), (wy - b[2]) / (t - b[0])
                sp = math.hypot(vx, vy)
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
                elif not p.speed_threshold <= sp <= p.max_speed:
                    why = f'speed {sp:.2f} m/s'
                elif tr.vdir is not None and abs(math.degrees(_wrap(math.atan2(vy, vx) - tr.vdir))) > p.dir_tol_deg:
                    why = 'direction changed'
                elif rover_moving and math.hypot(vx - rvx, vy - rvy) < p.ego_min_rel_speed:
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
                    tr.vdir = math.atan2(vy, vx) if p.speed_threshold <= sp <= p.max_speed else None
                else:
                    tr.vdir = math.atan2(vy, vx)
            if why:
                tr.count = 0
                tr.confirmed = False
            else:
                tr.count += 1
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
