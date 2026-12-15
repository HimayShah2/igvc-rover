"""Route waypoint inside the clearance zone of a live obstacle (pure Python, no ROS).

Sim run box_dy08 (2026-12-15): a static box sat on route waypoint 2, the goal was unreachable and the planner dithered for 60 s.
`resolve_waypoint` decides what the route owner (task_state_machine_node) does:
  'ok'    the waypoint is free (clearance to every circle),
  'slide' use the nearest free point ON THE ROUTE (the legs prev -> wp and wp -> next, sampled every `step_m`), at most `max_slide_m` away,
  'skip'  a plain via point with no free route point in reach: go on to the next waypoint (never the last one),
  'hold'  a protected target (NAV STOP, dwell, PARK, payload, decision zone, entries that need a heading) or no free point for the last
          waypoint: do not move it, the caller logs it and keeps the planner on the original target.
Obstacles are circles (x, y, r) in the route/odom frame; the waypoint is blocked when it lies closer than r + clearance_m to a centre.
"""
import math

PROTECTED_WORDS = ('Nav Stop', 'NAV STOP', 'dwell=', 'Park', 'PARK', 'Payload', 'Decision Zone', 'Bridge Entry', 'Tunnel Entry', 'Home')


def is_protected(desc):
    d = str(desc)
    return any(w in d for w in PROTECTED_WORDS)


def blocked(xy, circles, clearance_m):
    """The circle (x, y, r) whose clearance zone holds the point, nearest centre first, or None."""
    best = None
    for c in circles:
        d = math.hypot(xy[0] - c[0], xy[1] - c[1])
        if d < c[2] + clearance_m and (best is None or d < best[0]):
            best = (d, c)
    return None if best is None else best[1]


def _leg_points(a, b, step_m, origin_first):
    """Points on the segment a -> b every step_m, ordered by distance from `origin_first` end (excluding that end itself)."""
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    n = int(length / step_m)
    pts = []
    for k in range(1, n + 1):
        f = min(1.0, k * step_m / length) if length > 0 else 0.0
        pts.append((a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f))
    return pts


def resolve_waypoint(waypoints, idx, circles, clearance_m=0.45, step_m=0.1, max_slide_m=1.0, prev_xy=None):
    """Returns (action, (x, y), obstacle). `waypoints` = [(x, y, desc), ...]; `prev_xy` = where the leg to waypoint idx starts (the rover or the
    previous waypoint) when idx is 0. (x, y) is the new point for 'slide', else the old one. obstacle = the blocking circle or None."""
    x, y, desc = waypoints[idx][:3]
    obs = blocked((x, y), circles, clearance_m)
    if obs is None:
        return 'ok', (x, y), None
    if is_protected(desc):
        return 'hold', (x, y), obs
    cands = []
    prev = tuple(waypoints[idx - 1][:2]) if idx > 0 else prev_xy
    if prev is not None:                    # back along the incoming leg
        cands += _leg_points((x, y), prev, step_m, True)
    if idx + 1 < len(waypoints):            # forward along the outgoing leg
        cands += _leg_points((x, y), tuple(waypoints[idx + 1][:2]), step_m, True)
    cands = sorted(cands, key=lambda p: math.hypot(p[0] - x, p[1] - y))
    for p in cands:
        if math.hypot(p[0] - x, p[1] - y) > max_slide_m:
            break
        if blocked(p, circles, clearance_m) is None:
            return 'slide', p, obs
    if idx + 1 < len(waypoints):
        return 'skip', (x, y), obs
    return 'hold', (x, y), obs


class StuckTracker:
    """True once the distance to the current waypoint has not shrunk by `min_progress_m` for `stuck_s` seconds (owner 2026-12-15: act only when stuck).
    Reset by a new waypoint index, by a gap of more than `gap_s` between updates (a hold or pause), and by `reset()` after a slide or skip."""

    def __init__(self, stuck_s=5.0, min_progress_m=0.15, gap_s=1.0):
        self.stuck_s, self.min_progress_m, self.gap_s = float(stuck_s), float(min_progress_m), float(gap_s)
        self.reset()

    def reset(self):
        self.idx, self.ref_d, self.ref_t, self.last_t = None, None, None, None

    def update(self, now, idx, dist):
        if idx != self.idx or self.last_t is None or now - self.last_t > self.gap_s:
            self.idx, self.ref_d, self.ref_t = idx, float(dist), float(now)
        elif dist < self.ref_d - self.min_progress_m:
            self.ref_d, self.ref_t = float(dist), float(now)
        self.last_t = float(now)
        return now - self.ref_t >= self.stuck_s
