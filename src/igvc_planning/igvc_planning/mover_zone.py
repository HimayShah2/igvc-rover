"""Mover zone switch (Block 2, 2026-12-23): the mover stack runs only where the course has movers. No ROS imports: unit-tested on its own.

Rules (one decision per planner tick, MoverZoneGate.update):
  movers_enabled false                    -> OFF everywhere (PoC default, unchanged).
  movers_enabled true, route has no tag   -> ON everywhere (legacy behaviour, S3 harness without a route).
  movers_enabled true, route has tags     -> ON only while the current /target_waypoint is a route waypoint whose name contains the
                                             tag (default "dynamic zone", case-insensitive), i.e. on the leg that ENDS at a tagged
                                             waypoint. Tag every waypoint of a dynamic section. A busy crossing_wait (WATCH / WAIT /
                                             DASH) keeps it ON until it is done, so a dash is never cut in the middle.
Matching of the target to a waypoint: within match_m (the state machine publishes the route x, y unchanged).
"""
import math
import os


def load_route_waypoints(path):
    """[(x, y, name), ...] from a route yaml (`waypoints: [[x, y, "name"], ...]`). '' or a missing file -> []."""
    if not path:
        return []
    p = os.path.expanduser(str(path))
    if not os.path.isfile(p):
        return []
    import yaml
    with open(p) as f:
        data = yaml.safe_load(f) or {}
    out = []
    for w in data.get('waypoints', []) or []:
        if len(w) >= 2:
            out.append((float(w[0]), float(w[1]), str(w[2]) if len(w) > 2 else ''))
    return out


def tagged_points(waypoints, tag='dynamic zone'):
    """(x, y) of the waypoints whose name contains `tag` (case-insensitive)."""
    t = str(tag).strip().lower()
    if not t:
        return []
    return [(x, y) for x, y, name in waypoints if t in str(name).lower()]


class MoverZoneGate:
    def __init__(self, zone_points=None, match_m=0.25):
        self.points = list(zone_points or [])
        self.match_m = float(match_m)
        self.active = False

    @property
    def has_zones(self):
        return bool(self.points)

    def target_in_zone(self, target_xy):
        if target_xy is None:
            return False
        return any(math.hypot(target_xy[0] - x, target_xy[1] - y) <= self.match_m for x, y in self.points)

    def update(self, movers_enabled, target_xy, busy=False):
        """-> (active, change) where change is None, 'ENTER' or 'EXIT'."""
        if not movers_enabled:
            want = False
        elif not self.points:
            want = True
        else:
            want = self.target_in_zone(target_xy) or (self.active and busy)
        change = None
        if want != self.active:
            change = 'ENTER' if want else 'EXIT'
        self.active = want
        return want, change
