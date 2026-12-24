"""Block 5 (Emergency Response Zone, 2026-12-23): blocked-route detection and alternate-branch selection. No ROS imports: unit-tested on its own.

Rule: detect a blocked route, select an alternate path, reach the destination autonomously.

BLOCKED (corridor_check + BlockMonitor):
  * The corridor is the route polyline from the rover's projection on the current leg to the current target waypoint (not past it: a
    wall beyond a corner must not read as "across the lane"), corridor_half_m to each side (default = the lane half width 0.88 m).
  * The rover centre may use only the strip |lateral| <= corridor_half_m - (half_w + margin) (footprint width from robot_geometry.yaml + 0.07 m
    margin inside the lane). Obstacles (odom circles x, y, r from the LiDAR) are grown by half_w + margin. A breadth-first search on a 0.05 m grid from the
    cross-section at the rover to the end of the corridor decides: no connection = no legal gap = blocked. A chicane (gaps at different
    stations) stays open. Rover cross-section itself fully covered (the rover is passing something) = unknown (None), never "blocked".
  * BlockMonitor confirms a block only when it persists persist_s (3 s) over at least min_scans LiDAR scans and the barrier (centroid of the
    obstacles at the search frontier) stays within static_m of where it was first seen. A mover crossing the lane moves the barrier point,
    so the window restarts and it never confirms. Obstacles matched to a /dynamic_obstacles track (Block 2 mover tracker, movers_enabled)
    are removed before the check (exclude_movers).
ALTERNATE (route YAML key `alternates`, see parse_alternates): an alternate replaces one or more main waypoints and rejoins the main route
  at the `rejoin` waypoint (same destination). select_branch picks the unused alternate whose replaced set contains the current target;
  several = the shortest (rover -> branch -> rejoin). splice_branch returns the new waypoint list.
FALLBACK (no alternate): grid_route = grid_path.plan_route over the obstacle memory plus the venue-map walls with a widened horizon.
"""
import math

import numpy as np

from igvc_planning import grid_path

try:
    from igvc_description.geometry import geo
except ImportError:          # unit tests without the package installed: the robot_geometry.yaml values (owner 2026-12-17)
    def geo(name, default, logger=None):
        return default

HALF_W = geo('footprint_width', 0.71) / 2.0       # planner footprint (robot_geometry.yaml, owner-measured 2026-12-17)
MARGIN = 0.07
# Substrings with a meaning in task_state_machine_node (stop / turn / special states). Alternate and finish names must not contain them.
RESERVED = ('yaw=', 'dwell=', 'Home', 'Branch', 'Entry', 'Payload', 'Decision', 'Parking', 'Bridge', 'Tunnel')


# ---------------------------------------------------------------- route format
class Alternate:
    def __init__(self, name, replaces, rejoin, waypoints):
        self.name = str(name)
        self.replaces = [str(r) for r in replaces]
        self.rejoin = str(rejoin)
        self.waypoints = [(float(w[0]), float(w[1]), str(w[2]) if len(w) > 2 else f'{self.name} {k + 1}') for k, w in enumerate(waypoints)]

    def __repr__(self):
        return f'Alternate({self.name!r}, replaces={self.replaces}, rejoin={self.rejoin!r}, {len(self.waypoints)} wps)'


def reserved_words(name):
    return [w for w in RESERVED if w in str(name)]


def parse_alternates(data, main_names):
    """`alternates:` list of the route YAML -> [Alternate]. Each item:
         name: "North bypass"                 (free text, for the log)
         replaces: ["Main 2"]   or  alt_for: "Main 2"     (main waypoint names the branch replaces, in route order)
         rejoin: "Main 3"                     (optional: default = the main waypoint after the last replaced one)
         waypoints: [[x, y, "name"], ...]     (the branch, driven in order, then the rejoin waypoint)
    Raises ValueError on a name that is not in the main route, a rejoin before the replaced waypoints, an empty branch, or a reserved word."""
    out = []
    names = [str(n) for n in main_names]
    for k, a in enumerate(data or []):
        nm = str(a.get('name', f'alternate {k + 1}'))
        rep = a.get('replaces', a.get('alt_for'))
        rep = [rep] if isinstance(rep, str) else list(rep or [])
        if not rep:
            raise ValueError(f'alternate "{nm}": needs replaces or alt_for')
        for r in rep:
            if r not in names:
                raise ValueError(f'alternate "{nm}": replaced waypoint "{r}" is not in the route')
        last = max(names.index(r) for r in rep)
        rj = a.get('rejoin')
        if rj is None:
            if last + 1 >= len(names):
                raise ValueError(f'alternate "{nm}": replaces the last waypoint, give rejoin')
            rj = names[last + 1]
        if rj not in names or names.index(rj) <= last:
            raise ValueError(f'alternate "{nm}": rejoin "{rj}" must be a route waypoint after the replaced ones')
        wps = a.get('waypoints') or []
        if not wps:
            raise ValueError(f'alternate "{nm}": empty waypoint list')
        alt = Alternate(nm, rep, rj, wps)
        bad = [w[2] for w in alt.waypoints if reserved_words(w[2])]
        if bad:
            raise ValueError(f'alternate "{nm}": waypoint names {bad} contain a reserved word {RESERVED}')
        out.append(alt)
    return out


def _path_len(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def select_branch(waypoints, idx, alternates, rover_xy, used=()):
    """Alternate for a block on the leg that ends at waypoints[idx], or None. Candidates: not in `used` (names), the target waypoint is one
    of the replaced ones or the rejoin waypoint itself (the block is on the last leg of the replaced segment), and the rejoin waypoint is
    at or after idx. Several: the shortest rover -> branch -> rejoin."""
    if not (0 <= idx < len(waypoints)):
        return None
    target = str(waypoints[idx][2])
    names = [str(w[2]) for w in waypoints]
    best, best_len = None, float('inf')
    for a in alternates:
        if a.name in used or (target not in a.replaces and target != a.rejoin) or a.rejoin not in names[idx:]:
            continue
        if target == a.rejoin and not (idx > 0 and names[idx - 1] in a.replaces):
            continue                       # the leg into the rejoin waypoint must come from the replaced segment
        j = idx + names[idx:].index(a.rejoin)
        L = _path_len([tuple(rover_xy)] + [w[:2] for w in a.waypoints] + [waypoints[j][:2]])
        if L < best_len:
            best, best_len = a, L
    return best


def splice_branch(waypoints, idx, alt):
    """New waypoint list: waypoints before idx, the branch, then the rejoin waypoint and the rest (waypoints idx .. rejoin-1 dropped).
    The current index stays idx (it now points at the first branch waypoint)."""
    names = [str(w[2]) for w in waypoints]
    j = idx + names[idx:].index(alt.rejoin)
    return list(waypoints[:idx]) + list(alt.waypoints) + list(waypoints[j:])


# ---------------------------------------------------------------- corridor check
def corridor_polyline(rover_xy, waypoints, idx, prev_xy=None, lookahead_m=4.0):
    """[(x, y), ...] from the rover's projection on the leg (prev -> target) to the target waypoint, cut at lookahead_m. prev = the waypoint
    before idx (or prev_xy; at idx 0 the rover itself). A zero-length leg = from the rover straight to the target."""
    tx, ty = waypoints[idx][:2]
    if prev_xy is None:
        prev_xy = waypoints[idx - 1][:2] if idx > 0 else rover_xy
    px, py = prev_xy
    lx, ly = tx - px, ty - py
    L = math.hypot(lx, ly)
    if L < 1e-6:
        sx, sy = rover_xy
    else:
        u = max(0.0, min(1.0, ((rover_xy[0] - px) * lx + (rover_xy[1] - py) * ly) / (L * L)))
        sx, sy = px + u * lx, py + u * ly
    d = math.hypot(tx - sx, ty - sy)
    if d > lookahead_m:
        tx, ty = sx + (tx - sx) * lookahead_m / d, sy + (ty - sy) * lookahead_m / d
    return [(sx, sy), (tx, ty)]


def _seg_dist_s(px, py, poly):
    """Distance of every point to the polyline and the arc length of the nearest point."""
    best_d = np.full(px.shape, np.inf)
    best_s = np.zeros(px.shape)
    s0 = 0.0
    for (ax, ay), (bx, by) in zip(poly, poly[1:]):
        dx, dy = bx - ax, by - ay
        L2 = max(dx * dx + dy * dy, 1e-12)
        t = np.clip(((px - ax) * dx + (py - ay) * dy) / L2, 0.0, 1.0)
        d = np.hypot(px - ax - t * dx, py - ay - t * dy)
        m = d < best_d
        best_d[m] = d[m]
        best_s[m] = s0 + t[m] * math.sqrt(L2)
        s0 += math.sqrt(L2)
    return best_d, best_s


def corridor_check(poly, circles, corridor_half_m=0.88, half_w=HALF_W, margin=MARGIN, res=0.05, start_band_m=0.25, end_band_m=0.15):
    """Is there a legal way for the footprint through the corridor along `poly`?
    circles: [(x, y, r), ...] odom. Returns None (unknown: no free cell at the rover cross-section, or the corridor is too narrow for the
    rover at all) or dict(blocked=bool, barrier=(x, y) or None, reach_s=m reached, length=m)."""
    length = _path_len(poly)
    strip = corridor_half_m - half_w - margin
    if strip <= 0.0 or length < 2 * res:
        return None
    xs = [p[0] for p in poly]
    ys = [p[1] for p in poly]
    pad = corridor_half_m + res
    x0, y0 = min(xs) - pad, min(ys) - pad
    nx = int(math.ceil((max(xs) + pad - x0) / res))
    ny = int(math.ceil((max(ys) + pad - y0) / res))
    cx = x0 + (np.arange(nx) + 0.5) * res
    cy = y0 + (np.arange(ny) + 0.5) * res
    gx, gy = np.meshgrid(cx, cy)                     # [iy, ix]
    d, s = _seg_dist_s(gx, gy, poly)
    free = d <= strip
    grow = half_w + margin
    inside = []
    for (ox, oy, orad) in circles:
        if (ox < x0 - orad - grow or ox > x0 + nx * res + orad + grow
                or oy < y0 - orad - grow or oy > y0 + ny * res + orad + grow):
            continue
        hit = np.hypot(gx - ox, gy - oy) <= orad + grow
        if np.any(hit & free):
            inside.append((ox, oy, orad))
        free &= ~hit
    start = free & (s <= start_band_m)
    if not np.any(start):
        return None
    seen = start.copy()
    frontier = list(zip(*np.nonzero(start)))
    while frontier:
        nxt = []
        for iy, ix in frontier:
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    jy, jx = iy + dy, ix + dx
                    if 0 <= jy < ny and 0 <= jx < nx and free[jy, jx] and not seen[jy, jx]:
                        seen[jy, jx] = True
                        nxt.append((jy, jx))
        frontier = nxt
    reach = float(s[seen].max())
    blocked = not np.any(seen & (s >= length - end_band_m))
    barrier, barrier_pts = None, []
    if blocked and inside:
        # obstacles at the search frontier: their station (arc length of the centre) within 0.6 m past the reach
        _, so = _seg_dist_s(np.array([o[0] for o in inside]), np.array([o[1] for o in inside]), poly)
        near = [o for o, si in zip(inside, so) if reach - 0.3 <= si <= reach + grow + 0.6]
        if near:
            barrier = (float(np.mean([o[0] for o in near])), float(np.mean([o[1] for o in near])))
            barrier_pts = [(float(o[0]), float(o[1])) for o in near]
    return dict(blocked=blocked, barrier=barrier, barrier_pts=barrier_pts, reach_s=reach, length=length)


def exclude_movers(circles, movers, excl_m=0.5):
    """Drop the circles within excl_m (+ the circle radius) of a tracked mover position (x, y) (Block 2 /dynamic_obstacles, odom)."""
    if not movers:
        return list(circles)
    return [c for c in circles if all(math.hypot(c[0] - mx, c[1] - my) > excl_m + c[2] for mx, my in movers)]


class BlockMemory:
    """Short odom memory of LiDAR circles for the corridor check: the 230 deg LiDAR may look away for a moment (a turn, an escape leg).
    An entry is the same object when within merge_m; its position is NOT moved (a mover leaves a trail that the static gate rejects).
    circles() returns entries seen at least min_hits times in the last hold_s."""

    def __init__(self, hold_s=1.5, merge_m=0.15, min_hits=2):
        self.hold_s, self.merge_m, self.min_hits = float(hold_s), float(merge_m), int(min_hits)
        self.items = []     # [t_last, x, y, r, hits]

    def add(self, t, circles):
        self.items = [i for i in self.items if t - i[0] <= self.hold_s]
        for x, y, r in circles:
            for i in self.items:
                if math.hypot(i[1] - x, i[2] - y) <= self.merge_m:
                    i[0], i[3], i[4] = t, max(i[3], r) if t - i[0] < 0.5 else r, i[4] + 1
                    break
            else:
                self.items.append([t, x, y, r, 1])

    def circles(self, t):
        return [(i[1], i[2], i[3]) for i in self.items if t - i[0] <= self.hold_s and i[4] >= self.min_hits]

    def clear(self):
        self.items = []


class BlockMonitor:
    """Persistence + static gate. update(t, result) with result = corridor_check(...) output (None = unknown) and new_scan = True when a new
    LiDAR scan was added since the last call. Returns 'clear', 'suspect' or 'confirmed'.
      confirmed: blocked for >= persist_s, over >= min_scans scans, and the barrier static: at least half of the frontier obstacles
      (result['barrier_pts']) lie within static_m of a frontier obstacle seen when the window opened (the centroid alone jumps when the
      view of a wide barrier changes; a crossing mover's points are all new). Without barrier_pts the centroid is compared.
      not static = the window restarts (a mover); more than miss_max open results in a row = clear."""

    def __init__(self, persist_s=3.0, min_scans=5, static_m=0.4, miss_max=3):
        self.persist_s, self.min_scans, self.static_m, self.miss_max = float(persist_s), int(min_scans), float(static_m), int(miss_max)
        self.reset()

    def reset(self):
        self.since = None
        self.xy0 = None
        self.pts0 = []
        self.scans = 0
        self.misses = 0
        self.restarts = 0

    def _moved(self, xy, pts):
        if pts and self.pts0:
            kept = sum(1 for p in pts if any(math.hypot(p[0] - q[0], p[1] - q[1]) <= self.static_m for q in self.pts0))
            return kept < 0.5 * len(pts)
        return xy is not None and self.xy0 is not None and math.hypot(xy[0] - self.xy0[0], xy[1] - self.xy0[1]) > self.static_m

    def update(self, t, result, new_scan=True):
        if result is None:
            return 'suspect' if self.since is not None else 'clear'
        if not result['blocked']:
            self.misses += 1
            if self.misses > self.miss_max:
                self.reset()
            return 'suspect' if self.since is not None else 'clear'
        self.misses = 0
        xy = result.get('barrier')
        pts = list(result.get('barrier_pts') or [])
        if self.since is None:
            self.since, self.xy0, self.pts0, self.scans = t, xy, pts, (1 if new_scan else 0)
            return 'suspect'
        if self._moved(xy, pts):
            self.since, self.xy0, self.pts0, self.scans = t, xy, pts, (1 if new_scan else 0)       # the barrier moved: a mover, not a closed route
            self.restarts += 1
            return 'suspect'
        if self.xy0 is None:
            self.xy0 = xy
        if new_scan:
            self.scans += 1
        if t - self.since >= self.persist_s and self.scans >= self.min_scans:
            return 'confirmed'
        return 'suspect'


# ---------------------------------------------------------------- fallback
def _sample_segments(segs, step):
    pts = []
    for x0, y0, x1, y1 in segs:
        n = max(1, int(math.ceil(math.hypot(x1 - x0, y1 - y0) / step)))
        for k in range(n + 1):
            pts.append((x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n))
    return pts


def grid_route(rover_xy, goal_xy, circles, map_segs=(), half_w=HALF_W, margin=MARGIN, res=0.1, min_half_m=8.0, max_half_m=15.0, spacing=1.5):
    """Route (odom points every `spacing` m, last = goal) from the rover to goal_xy over the obstacle circles and the venue-map wall segments,
    on a grid widened to cover the goal (half size = distance + 2 m, clamped to [min_half_m, max_half_m]). None = no free route.
    Circles are drawn as their disc points (grid_path grows every point by the same radius, so no radius column is passed)."""
    rx, ry = rover_xy
    pts = []
    for ox, oy, orad in circles:
        pts.append((ox, oy))
        n = max(6, int(2 * math.pi * orad / (res / 2)))
        for k in range(n):
            a = 2 * math.pi * k / n
            for f in (0.5, 1.0):
                pts.append((ox + f * orad * math.cos(a), oy + f * orad * math.sin(a)))
    pts += _sample_segments(map_segs, res / 2)
    obs = np.array([(x - rx, y - ry) for x, y in pts], dtype=float).reshape(-1, 2)
    dist = math.hypot(goal_xy[0] - rx, goal_xy[1] - ry)
    half = max(min_half_m, min(max_half_m, dist + 2.0))
    r = grid_path.plan_route(obs, (goal_xy[0] - rx, goal_xy[1] - ry), half_w, margin, res=res, half_size=half, spacing=spacing)
    if r is None:
        return None
    route, _ = r
    return [(x + rx, y + ry) for x, y in route]
