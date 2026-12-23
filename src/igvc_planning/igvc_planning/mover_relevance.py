"""Which measured movers matter, by geometry against the rover's PLANNED path (Block 2, 2026-12-23, owner: movers can appear anywhere).
No ROS imports: unit-tested on its own.

planned_path(): the path the rover is about to drive, as points (x, y, s) over a look-ahead length: the arc of the current command (v, w) on a curve, a straight
line to the goal when the rover stands still or drives straight. relevance(): predicts the mover at constant velocity over the horizon and
compares it with that path:
  'crossing'  the predicted mover track enters the path corridor (half width + mover radius + pad) from outside within the horizon, or is
              inside it and moves across it -> wait-and-dash (crossing_wait) or yield.
  'along'     inside the corridor and moving along the path (head-on or same way) -> a static obstacle for the planner (side pass).
  'ignore'    never in the corridor within the horizon: moving away, or parallel outside the footprint corridor -> not a mover (the LiDAR
              memory still holds its points, so the planner's collision veto still applies).
The returned path yaw is the path heading where the mover meets it (on a curve that is not the rover's present heading): the direction
class of mover_definition is taken against it.
on_map_wall(): a track on a wall of the venue map (soft_map_file, NOT the virtual route corridor) is known static structure.
"""
import math

import numpy as np


def planned_path(rx, ry, yaw, v, w, goal=None, length_m=6.0, ds=0.2):
    """(N, 3) array of (x, y, s) points of the path ahead, `length_m` long (s = distance along it).
    v > 0.05 and |w| > 0.05: the arc of the command (curve; at most half a circle); else a straight line towards `goal` (or along the heading).
    The mover's time horizon is separate (relevance horizon_s): the path is only where the rover is going."""
    if v > 0.05 and abs(w) > 0.05:
        k = w / v                                   # curvature 1/m
        L = min(length_m, math.pi / abs(k))
        ss = np.arange(0.0, L + 1e-9, ds)
        th = yaw + k * ss
        x = rx + (np.sin(th) - math.sin(yaw)) / k
        y = ry - (np.cos(th) - math.cos(yaw)) / k
    else:
        ss = np.arange(0.0, length_m + 1e-9, ds)
        h = math.atan2(goal[1] - ry, goal[0] - rx) if goal is not None and math.hypot(goal[0] - rx, goal[1] - ry) > 0.3 else yaw
        x = rx + ss * math.cos(h)
        y = ry + ss * math.sin(h)
    return np.stack([x, y, ss], 1)


def _nearest_on_path(path, px, py):
    """-> (distance, signed lateral offset (+ = left of the path), path yaw at the nearest point, index) of the point (px, py)."""
    best = (math.inf, 0.0, 0.0, 0)
    for k in range(len(path) - 1):
        ax, ay, bx, by = path[k, 0], path[k, 1], path[k + 1, 0], path[k + 1, 1]
        ex, ey = bx - ax, by - ay
        L2 = ex * ex + ey * ey
        if L2 < 1e-12:
            continue
        u = min(1.0, max(0.0, ((px - ax) * ex + (py - ay) * ey) / L2))
        qx, qy = ax + u * ex, ay + u * ey
        d = math.hypot(px - qx, py - qy)
        if d < best[0]:
            best = (d, (ex * (py - ay) - ey * (px - ax)) / math.sqrt(L2), math.atan2(ey, ex), k)
    return best


def relevance(mx, my, vx, vy, path, half_w, r, pad=0.2, horizon_s=4.0, dt=0.2, along_cos=0.8):
    """-> (cls, path_yaw) with cls 'crossing' | 'along' | 'ignore'. See the module doc."""
    edge = half_w + r + pad
    d0, l0, yaw0, _ = _nearest_on_path(path, mx, my)
    sp = math.hypot(vx, vy)
    if d0 < edge:
        if sp < 1e-6:
            return 'along', yaw0
        c = abs((vx * math.cos(yaw0) + vy * math.sin(yaw0)) / sp)
        return ('along' if c >= along_cos else 'crossing'), yaw0
    for t in np.arange(dt, horizon_s + 1e-9, dt):
        d, l_, yaw_, _ = _nearest_on_path(path, mx + vx * t, my + vy * t)
        if d < edge or l_ * l0 < 0.0 and d < edge + 0.5:
            return 'crossing', yaw_
    return 'ignore', yaw0


def dist_to_segments(px, py, segs):
    s = np.asarray(segs, float).reshape(-1, 4)
    if s.size == 0:
        return math.inf
    ex, ey = s[:, 2] - s[:, 0], s[:, 3] - s[:, 1]
    L2 = np.maximum(ex * ex + ey * ey, 1e-12)
    u = np.clip(((px - s[:, 0]) * ex + (py - s[:, 1]) * ey) / L2, 0.0, 1.0)
    return float(np.min(np.hypot(px - (s[:, 0] + u * ex), py - (s[:, 1] + u * ey))))


def on_map_wall(x, y, r, segs, tol=0.15):
    """True when a track at (x, y) with radius r touches a venue-map wall segment (within tol)."""
    return segs is not None and len(segs) > 0 and dist_to_segments(x, y, segs) <= r + tol
