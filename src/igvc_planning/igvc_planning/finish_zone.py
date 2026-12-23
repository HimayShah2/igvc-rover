"""Block 6 (Return Mission, 2026-12-23): after all tasks, return to the finish zone and stop with the whole footprint inside it. No ROS imports.

Route YAML key (route frame = odom, metres; ASSUMED until the rulebook gives the zone):
    finish_zone:
      rect: [x0, y0, x1, y1]          # axis-aligned zone, or
      # corners: [[x, y], [x, y], [x, y], [x, y]]   convex quadrilateral (any order around the zone)
      target: [x, y, yaw_deg]         # stop pose (yaw optional: not used to steer, only logged), default = zone centre
      via: [[x, y, "name"], ...]      # optional return route; none = grid route over the venue map at the start of the return leg
FinishStop decides per tick (the pose is the ESTIMATE: the ground-truth result depends on the localisation, see expected_stop_error):
  'drive' far away, 'slow' within slow_radius_m (speed cap), 'stop' when every footprint corner is inside the zone by margin_m AND the
  target is no more than stop_tol_m ahead along the heading (or within stop_tol_m). 'stop_outside' = timeout_s inside slow_radius_m
  without that: the rover stops anyway and says so.
"""
import math

try:
    from igvc_description.geometry import geo
except ImportError:          # unit tests without the package installed: the robot_geometry.yaml values (owner 2026-12-17)
    def geo(name, default, logger=None):
        return default

FOOT_HALF_L = geo('footprint_length', 0.98) / 2.0   # robot_geometry.yaml (owner-measured 2026-12-17)
FOOT_HALF_W = geo('footprint_width', 0.71) / 2.0
FINISH_NAME = 'Finish Zone'


def _convex_ccw(pts):
    cx = sum(p[0] for p in pts) / len(pts)
    cy = sum(p[1] for p in pts) / len(pts)
    return sorted(pts, key=lambda p: math.atan2(p[1] - cy, p[0] - cx))


class FinishZone:
    def __init__(self, corners, target=None, via=()):
        if len(corners) < 3:
            raise ValueError('finish zone needs at least 3 corners')
        self.corners = _convex_ccw([(float(p[0]), float(p[1])) for p in corners])
        cx = sum(p[0] for p in self.corners) / len(self.corners)
        cy = sum(p[1] for p in self.corners) / len(self.corners)
        if target is None:
            target = (cx, cy)
        self.target = (float(target[0]), float(target[1]))
        self.target_yaw = math.radians(float(target[2])) if len(target) > 2 and target[2] is not None else None
        self.via = [(float(w[0]), float(w[1]), str(w[2]) if len(w) > 2 else f'Return {k + 1}') for k, w in enumerate(via or [])]
        if edge_distance(self.target, self.corners) < 0.0:
            raise ValueError(f'finish target {self.target} is outside the zone')

    @classmethod
    def from_yaml(cls, d):
        """The `finish_zone:` dict of a route YAML -> FinishZone (None for None / {})."""
        if not d:
            return None
        if 'rect' in d:
            x0, y0, x1, y1 = (float(v) for v in d['rect'])
            corners = [(min(x0, x1), min(y0, y1)), (max(x0, x1), min(y0, y1)), (max(x0, x1), max(y0, y1)), (min(x0, x1), max(y0, y1))]
        elif 'corners' in d:
            corners = d['corners']
        else:
            raise ValueError('finish_zone needs rect or corners')
        return cls(corners, d.get('target'), d.get('via'))


def edge_distance(p, corners):
    """Signed distance of point p to the edges of a convex CCW polygon: > 0 inside (distance to the nearest edge), < 0 outside."""
    best = float('inf')
    n = len(corners)
    for k in range(n):
        ax, ay = corners[k]
        bx, by = corners[(k + 1) % n]
        L = math.hypot(bx - ax, by - ay) or 1e-12
        best = min(best, ((bx - ax) * (p[1] - ay) - (by - ay) * (p[0] - ax)) / L)    # left of the CCW edge = inside
    return best


def footprint_corners(x, y, yaw, half_l=FOOT_HALF_L, half_w=FOOT_HALF_W):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * dx - s * dy, y + s * dx + c * dy) for dx, dy in ((half_l, half_w), (half_l, -half_w), (-half_l, -half_w), (-half_l, half_w))]


def footprint_margin(pose, zone, half_l=FOOT_HALF_L, half_w=FOOT_HALF_W):
    """Smallest signed distance of the 4 footprint corners to the zone edges (m): >= 0 = whole footprint inside."""
    return min(edge_distance(p, zone.corners) for p in footprint_corners(pose[0], pose[1], pose[2], half_l, half_w))


def footprint_inside(pose, zone, margin=0.0, half_l=FOOT_HALF_L, half_w=FOOT_HALF_W):
    return footprint_margin(pose, zone, half_l, half_w) >= margin


class FinishStop:
    def __init__(self, zone, slow_radius_m=1.5, stop_tol_m=0.10, margin_m=0.05, timeout_s=40.0, half_l=FOOT_HALF_L, half_w=FOOT_HALF_W):
        self.zone = zone
        self.slow_radius_m, self.stop_tol_m, self.margin_m, self.timeout_s = float(slow_radius_m), float(stop_tol_m), float(margin_m), float(timeout_s)
        self.half_l, self.half_w = half_l, half_w
        self.t_near = None

    def update(self, t, pose):
        """pose (x, y, yaw) estimate -> (decision, info dict)."""
        x, y, yaw = pose
        tx, ty = self.zone.target
        d = math.hypot(tx - x, ty - y)
        along = (tx - x) * math.cos(yaw) + (ty - y) * math.sin(yaw)
        fm = footprint_margin(pose, self.zone, self.half_l, self.half_w)
        info = dict(dist=d, along=along, foot_margin=fm)
        if fm >= self.margin_m and (along <= self.stop_tol_m or d <= self.stop_tol_m):
            return 'stop', info
        if d <= self.slow_radius_m:
            if self.t_near is None:
                self.t_near = t
            elif t - self.t_near > self.timeout_s:
                return ('stop' if fm >= 0.0 else 'stop_outside'), info
            return 'slow', info
        self.t_near = None
        return 'drive', info


def expected_stop_error(dist_since_fix_m, drift_frac=0.03, fix_sigma_m=0.05, stop_tol_m=0.10):
    """Rough 1-sigma ground-truth stop error (m): position drift of the flow + IMU dead reckoning since the last absolute fix
    (drift_frac x distance, ASSUMED 3 % until the floor calibration measures it), the fix's own error, and the stop rule tolerance
    (the rover may stop up to stop_tol_m short of the target), root-sum-squared."""
    return math.sqrt((drift_frac * max(0.0, dist_since_fix_m)) ** 2 + fix_sigma_m ** 2 + stop_tol_m ** 2)
