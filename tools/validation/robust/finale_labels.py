#!/usr/bin/env python3
"""Auto labels for a finale dataset: project the ground-truth objects into the saved camera frames with the pinhole model of
robot_geometry.yaml, keeping only what is visible and not hidden.

  python3 tools/validation/robust/finale_labels.py DATA_DIR       # reads frames.csv, targets.json, (objects.csv) -> labels.csv

Camera frame: x forward, y left, z up; image u right, v down. The rover pose is the ground truth of base_link (z = ground)."""
import csv
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'sim2d'))
from scan2d import geometry as _geometry  # noqa: E402

MAX_RANGE = 12.0          # m
MIN_PIX = 8               # smaller boxes are not labelled


def camera(g=None):
    g = g or _geometry()
    w, h = g['camera_width_px'], g['camera_height_px']
    return dict(x=g['camera_x'], y=g['camera_y'], z=g['camera_z'], roll=g.get('camera_roll', 0.0), pitch=g.get('camera_pitch', 0.0),
                yaw=g.get('camera_yaw', 0.0), f=w / 2 / math.tan(g['camera_hfov'] / 2), w=w, h=h)


def rot(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr), (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr), (-sp, cp * sr, cp * cr))


def apply(R, v):
    return tuple(sum(R[i][k] * v[k] for k in range(3)) for i in range(3))


def unapply(R, v):
    return tuple(sum(R[k][i] * v[k] for k in range(3)) for i in range(3))


def camera_world(pose, cam):
    """(position, rotation) of the camera in the world for a rover pose (x, y, z, yaw, roll, pitch)."""
    x, y, z, yaw, roll, pitch = pose
    Rr = rot(roll, pitch, yaw)
    off = apply(Rr, (cam['x'], cam['y'], cam['z']))
    Rc = rot(cam['roll'], cam['pitch'], cam['yaw'])
    cols = [apply(Rr, tuple(Rc[i][k] for i in range(3))) for k in range(3)]
    return (x + off[0], y + off[1], z + off[2]), tuple(tuple(cols[k][i] for k in range(3)) for i in range(3))


def project(p, pos, R, cam):
    """Pixel (u, v, depth) of world point p, or None behind the camera."""
    q = unapply(R, (p[0] - pos[0], p[1] - pos[1], p[2] - pos[2]))
    if q[0] <= 0.05:
        return None
    return cam['w'] / 2 - cam['f'] * q[1] / q[0], cam['h'] / 2 - cam['f'] * q[2] / q[0], q[0]


def inside(p, s):
    if s[0] == 'cyl':
        _, x, y, r, z0, z1 = s
        return z0 <= p[2] <= z1 and (p[0] - x) ** 2 + (p[1] - y) ** 2 <= r * r
    _, cx, cy, hx, hy, yaw, z0, z1 = s
    if not z0 <= p[2] <= z1:
        return False
    c, sn = math.cos(yaw), math.sin(yaw)
    return abs(c * (p[0] - cx) + sn * (p[1] - cy)) <= hx and abs(-sn * (p[0] - cx) + c * (p[1] - cy)) <= hy


def hidden(a, b, solids, skip=0.15, step=0.04):
    """True when something stands on the line from a to b (the last `skip` m, the target's own pole and face, are ignored)."""
    d = math.dist(a, b)
    near = [s for s in solids if math.hypot((s[1]) - a[0], (s[2]) - a[1]) < d + 4.0]
    for k in range(1, int((d - skip) / step)):
        t = k * step / d
        p = tuple(a[i] + (b[i] - a[i]) * t for i in range(3))
        if any(inside(p, s) for s in near):
            return True
    return False


def label_face(t, pose, cam, solids):
    """[u0, v0, u1, v1, dist] of a flat target (dict x, y, z, yaw, w, h; its front looks along -yaw), or None when not visible."""
    pos, R = camera_world(pose, cam)
    n = (-math.cos(t['yaw']), -math.sin(t['yaw']))
    dx, dy = pos[0] - t['x'], pos[1] - t['y']
    dist = math.hypot(dx, dy)
    if dist > MAX_RANGE or dist < 0.1 or (n[0] * dx + n[1] * dy) / dist < math.cos(math.radians(70)):
        return None
    side = (-math.sin(t['yaw']), math.cos(t['yaw']))
    pts = [(t['x'] + side[0] * a * t['w'] / 2, t['y'] + side[1] * a * t['w'] / 2, t['z'] + b * t['h'] / 2) for a in (-1, 1) for b in (-1, 1)]
    return _box(pts, (t['x'], t['y'], t['z']), pos, R, cam, solids, dist)


def label_cylinder(x, y, z0, z1, r, pose, cam, solids):
    pos, R = camera_world(pose, cam)
    dist = math.hypot(x - pos[0], y - pos[1])
    if dist > MAX_RANGE or dist < r + 0.05:
        return None
    sx, sy = -(y - pos[1]) / dist * r, (x - pos[0]) / dist * r
    pts = [(x + s * sx, y + s * sy, z) for s in (-1, 1) for z in (z0, z1)]
    return _box(pts, (x, y, (z0 + z1) / 2), pos, R, cam, solids, dist, skip=r + 0.05)


def _box(pts, centre, pos, R, cam, solids, dist, skip=0.15):
    uv = [project(p, pos, R, cam) for p in pts]
    c = project(centre, pos, R, cam)
    if c is None or any(q is None for q in uv) or not (0 <= c[0] < cam['w'] and 0 <= c[1] < cam['h']):
        return None
    u0, u1 = min(q[0] for q in uv), max(q[0] for q in uv)
    v0, v1 = min(q[1] for q in uv), max(q[1] for q in uv)
    cu0, cu1, cv0, cv1 = max(u0, 0), min(u1, cam['w']), max(v0, 0), min(v1, cam['h'])
    if cu1 - cu0 < MIN_PIX or cv1 - cv0 < MIN_PIX or (cu1 - cu0) * (cv1 - cv0) < 0.5 * (u1 - u0) * (v1 - v0):
        return None
    probe = [centre] + [tuple(centre[i] + 0.8 * (p[i] - centre[i]) for i in range(3)) for p in pts]
    if hidden(pos, centre, solids, skip) or sum(not hidden(pos, p, solids, skip) for p in probe) < 4:
        return None
    return [round(cu0, 1), round(cv0, 1), round(cu1, 1), round(cv1, 1), round(dist, 2)]


def label_dataset(data):
    meta = json.load(open(os.path.join(data, 'targets.json')))
    cam, solids = camera(), [tuple(s) for s in meta['solids']]
    moving = {}
    obj = os.path.join(data, 'objects.csv')
    if os.path.exists(obj):
        for r in csv.DictReader(open(obj)):
            moving.setdefault(r['name'], []).append((float(r['t']), float(r['x']), float(r['y']), float(r['z'])))
    rows = []
    for f in csv.DictReader(open(os.path.join(data, 'frames.csv'))):
        t = float(f['t'])
        pose = tuple(float(f[k]) for k in ('rover_x', 'rover_y', 'rover_z', 'rover_yaw', 'rover_roll', 'rover_pitch'))
        for tg in meta['targets']:
            box = label_face(tg, pose, cam, solids)
            if box:
                cls = f'traffic_light_{f["signal"]}' if tg['cls'] == 'traffic_light' and f['signal'] else tg['cls']
                rows.append([f['file'], cls] + box)
        for m in meta['moving']:
            tr = moving.get(m['name'])
            if not tr:
                continue
            _, x, y, z = min(tr, key=lambda q: abs(q[0] - t))
            box = label_cylinder(x, y, z - m['h'] / 2, z + m['h'] / 2, m['r'], pose, cam, solids)
            if box:
                rows.append([f['file'], m['cls']] + box)
    with open(os.path.join(data, 'labels.csv'), 'w', newline='') as out:
        w = csv.writer(out)
        w.writerow(['file', 'class', 'u0', 'v0', 'u1', 'v1', 'distance_m'])
        w.writerows(rows)
    return len(rows)


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    print(label_dataset(sys.argv[1]), 'labels')
