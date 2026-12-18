"""Soft prior map of the venue (competition map, 2026-12-15): a list of wall segments that only COST score, never cut an arc.

The map file (YAML, ASSUMED: taken from the drawing, edit on site) holds one frame rule: every number is in DRAWING metres (origin = the
bottom-left corner of the 12 x 8 m field); `origin: [ox, oy]` is the drawing position of the rover START, and the loader subtracts it, so
the result is in the odom frame of the route (rover at (0, 0) facing +x). LiDAR and ultrasonics keep the hard veto: this module has no
influence on `bad`; the planner subtracts `soft_map_penalty(...) * soft_map_w` from the rollout score. The static box is NOT in the file.
"""
import math

import numpy as np
import yaml


def load_soft_map(path):
    """Returns dict(segments=(N,4) array in the route frame, boundary=flat list x0,y0,... or [], origin=(ox, oy)). Raises on a bad file."""
    with open(path) as f:
        d = yaml.safe_load(f) or {}
    ox, oy = (float(v) for v in d.get('origin', [0.0, 0.0]))
    segs = []
    for s in d.get('segments', []) or []:
        if len(s) != 4:
            raise ValueError(f'soft map segment needs 4 numbers [x0,y0,x1,y1], got {s}')
        segs.append([float(s[0]) - ox, float(s[1]) - oy, float(s[2]) - ox, float(s[3]) - oy])
    b = d.get('boundary', []) or []
    boundary = []
    for p in b:
        boundary += [float(p[0]) - ox, float(p[1]) - oy]
    return {'segments': np.array(segs, dtype=float).reshape(-1, 4), 'boundary': boundary, 'origin': (ox, oy)}


def dist_to_segments(px, py, segs):
    """Distance (m) of every point (arrays px, py) to the nearest of the N segments (N,4). Empty map = +inf."""
    px = np.asarray(px, dtype=float)
    py = np.asarray(py, dtype=float)
    if segs is None or len(segs) == 0:
        return np.full(px.shape, np.inf)
    x0, y0, x1, y1 = (segs[:, i][None, :] for i in range(4))
    dx, dy = x1 - x0, y1 - y0
    L2 = np.maximum(dx * dx + dy * dy, 1e-12)
    ux = px.reshape(-1, 1) - x0
    uy = py.reshape(-1, 1) - y0
    t = np.clip((ux * dx + uy * dy) / L2, 0.0, 1.0)
    d = np.hypot(ux - t * dx, uy - t * dy)
    return d.min(axis=1).reshape(px.shape)


def soft_map_penalty(px, py, segs, body_half_w, range_m):
    """Penalty in [0, 1] for an arc (world points px, py): 0 while the body edge (distance - body_half_w) is farther than `range_m` from every
    soft wall, rising linearly to 1 when the body edge touches a wall. Mean over the points, so a short brush costs less than hugging a wall.
    Bounded and monotonic in the distance; it never forbids anything."""
    if segs is None or len(segs) == 0 or range_m <= 0.0:
        return 0.0
    d = dist_to_segments(px, py, segs) - body_half_w
    pen = np.clip((range_m - d) / range_m, 0.0, 1.0)
    return float(pen.mean()) if pen.size else 0.0


def _ccw(ax, ay, bx, by, cx, cy):
    return (cy - ay) * (bx - ax) > (by - ay) * (cx - ax)


def segments_intersect(a, b, c, d):
    """True when the segments a-b and c-d cross (proper crossing; touching ends count as no crossing)."""
    return (_ccw(*a, *c, *d) != _ccw(*b, *c, *d)) and (_ccw(*a, *b, *c) != _ccw(*a, *b, *d))


def lidar_tilt_blocked(pitch, roll, limit_rad):
    """True while the scan plane is too far from level (|pitch| or |roll| above limit_rad; limit <= 0 = gate off): the scan is then ignored,
    so a ramp end or the 30 mm uneven blocks cannot create phantom obstacles or clear real ones."""
    if limit_rad <= 0.0:
        return False
    return abs(pitch) > limit_rad or abs(roll) > limit_rad


def scan_alive(now, scan_t, gated_t, timeout_s):
    """Scan watchdog: True while a scan (used OR ignored by the tilt gate) arrived within timeout_s. A gated scan proves the LiDAR is alive; without this the
    planner held still on the ramp slope for good (pitch stays above the gate while it stands)."""
    ts = [t for t in (scan_t, gated_t) if t is not None]
    return bool(ts) and (now - max(ts)) <= timeout_s


def load_optional_map(path):
    """Planner entry: '' / blanks / none / off = map OFF: no soft walls and no boundary, the planner runs on waypoints + LiDAR + ultrasonics only.
    Returns (segments (N,4) array or None, boundary flat list [] when none)."""
    if str(path or '').strip().lower() in ('', 'none', 'off', 'false', '0'):     # ros2 launch rejects an empty value ('map_file:=' is malformed): use none
        return None, []
    m = load_soft_map(str(path).strip())
    return m['segments'], m['boundary']


def corridor_segments(waypoints, width, back_m=0.5):
    """Soft walls of a corridor of `width` centred on the route polyline (owner 2026-12-18: the course is a 1 m corridor along the route,
    walls soft). The polyline starts at the rover start (0, 0) (extended `back_m` behind it) and runs through the waypoints (x, y) in the
    route frame. Each side is offset width/2 and joined at the corners (miter: line intersection). Returns an (N, 4) array [x0, y0, x1, y1]."""
    pts = [(0.0, 0.0)] + [(float(w[0]), float(w[1])) for w in waypoints]
    clean = [pts[0]]
    for p in pts[1:]:
        if math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > 1e-3:
            clean.append(p)
    if len(clean) < 2 or width <= 0.0:
        return np.zeros((0, 4))
    d0 = (clean[1][0] - clean[0][0], clean[1][1] - clean[0][1])
    L0 = math.hypot(*d0)
    clean[0] = (clean[0][0] - back_m * d0[0] / L0, clean[0][1] - back_m * d0[1] / L0)
    h = 0.5 * float(width)
    out = []
    for side in (1.0, -1.0):
        lines = []                                   # (point on the offset line, direction) per leg
        for a, b in zip(clean, clean[1:]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            L = math.hypot(dx, dy)
            nx, ny = -dy / L * side, dx / L * side   # left normal for side +1
            lines.append(((a[0] + h * nx, a[1] + h * ny), (dx, dy), (b[0] + h * nx, b[1] + h * ny)))
        verts = [lines[0][0]]
        for (p1, d1, _), (p2, d2, _) in zip(lines, lines[1:]):
            den = d1[0] * d2[1] - d1[1] * d2[0]
            if abs(den) < 1e-9:                      # straight on: the offset lines meet at the shared end
                verts.append(p2)
                continue
            t = ((p2[0] - p1[0]) * d2[1] - (p2[1] - p1[1]) * d2[0]) / den
            verts.append((p1[0] + t * d1[0], p1[1] + t * d1[1]))
        verts.append(lines[-1][2])
        out += [[a[0], a[1], b[0], b[1]] for a, b in zip(verts, verts[1:])]
    return np.array(out, dtype=float).reshape(-1, 4)
