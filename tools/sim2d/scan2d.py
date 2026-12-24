"""2D LiDAR ray-cast + the clustering of lidar_obstacle_node, for the mover tests and the mover sweep (Block 2b, 2026-12-23).
No ROS imports. The view and the LiDAR offset come from robot_geometry.yaml (lidar_fov_deg, lidar_x) when it can be read.

World shapes: ('seg', (x0, y0, x1, y1)) wall segments and ('cyl', (cx, cy, r)) cylinders, in the world frame.
scan(): beams over +-half view (0.72 deg step, RPLiDAR C1 class, ASSUMED) and RMAX range, optional Gaussian range noise, then gap
clustering (consecutive points closer than 0.25 m, span < 0.45 m, >= 2 points), centroid + radius (max point distance + 0.05 m), in the
LiDAR frame, as lidar_obstacle_node publishes them on /obstacle_list.
"""
import math
import os

import numpy as np
import yaml

_GEO = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src', 'igvc_description', 'config', 'robot_geometry.yaml')


def geometry():
    """robot_geometry dict from the source tree (the tools run without an installed workspace)."""
    try:
        with open(_GEO) as f:
            return dict(yaml.safe_load(f)['robot_geometry'])
    except Exception:
        return {}


G = geometry()
LIDAR_X = float(G.get('lidar_x', 0.28))
FOV = math.radians(float(G.get('lidar_fov_deg', 230.0)) / 2.0)     # half view, rad
FOOT_L = float(G.get('footprint_length', 0.98))
FOOT_W = float(G.get('footprint_width', 0.71))
RMAX = 6.0
BEAM = math.radians(0.72)


def ray_ranges(world, lx, ly, ang, rmax=RMAX):
    """Ranges along world angles `ang` (array) from (lx, ly) to the shapes; inf where nothing within rmax."""
    dx, dy = np.cos(ang), np.sin(ang)
    best = np.full(ang.shape, np.inf)
    for kind, g in world:
        if kind == 'seg':
            x0, y0, x1, y1 = g
            ex, ey = x1 - x0, y1 - y0
            den = dx * ey - dy * ex
            ok = np.abs(den) > 1e-12
            den_ = np.where(ok, den, 1.0)
            tt = ((x0 - lx) * ey - (y0 - ly) * ex) / den_
            u = ((x0 - lx) * dy - (y0 - ly) * dx) / den_
            hit = ok & (tt > 0.0) & (u >= 0.0) & (u <= 1.0)
        else:
            cx, cy, r = g
            fx, fy = lx - cx, ly - cy
            bq = fx * dx + fy * dy
            cq = fx * fx + fy * fy - r * r
            disc = bq * bq - cq
            tt = -bq - np.sqrt(np.maximum(disc, 0.0))
            hit = (disc >= 0.0) & (tt > 0.0)
        best = np.where(hit & (tt < best), tt, best)
    return np.where(best <= rmax, best, np.inf)


def cluster(pts, gap=0.25, span=0.45):
    out, cur = [], []
    for q in pts:
        if cur and (math.hypot(q[0] - cur[-1][0], q[1] - cur[-1][1]) >= gap or math.hypot(q[0] - cur[0][0], q[1] - cur[0][1]) >= span):
            out.append(cur)
            cur = []
        cur.append(q)
    if cur:
        out.append(cur)
    res = []
    for cl in out:
        if len(cl) < 2:
            continue
        a = np.array(cl)
        cx, cy = a.mean(0)
        res.append((float(cx), float(cy), float(np.hypot(a[:, 0] - cx, a[:, 1] - cy).max() + 0.05)))
    return res


def scan(world, pose, rng=None, noise=0.0, fov=None, lidar_x=None):
    """-> [(x, y, radius)] clusters in the LiDAR frame for the rover at pose (x, y, yaw)."""
    fov = FOV if fov is None else fov
    lidar_x = LIDAR_X if lidar_x is None else lidar_x
    rx, ry, yaw = pose
    lx, ly = rx + lidar_x * math.cos(yaw), ry + lidar_x * math.sin(yaw)
    b = np.arange(-fov, fov + 1e-9, BEAM)
    r = ray_ranges(world, lx, ly, yaw + b)
    ok = np.isfinite(r)
    if noise and rng is not None:
        r = r + rng.normal(0.0, noise, r.shape)
    pts = [(float(rr * math.cos(bb)), float(rr * math.sin(bb))) for rr, bb, k in zip(r, b, ok) if k]
    return cluster(pts)
