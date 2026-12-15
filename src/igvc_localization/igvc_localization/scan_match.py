"""LiDAR position fix against a map of STATIC landmarks (walls, poles, pylons). Pure functions, no ROS.

Translation only: the heading stays the IMU yaw (CLAUDE.md section 4.B). The fix is applied only along the directions
the matched points constrain. Example: tunnel walls fix the lateral position but not the position along the tunnel.

Map YAML:
    segments: [[x0, y0, x1, y1], ...]   vertical faces (box footprint edges), odom frame. One-sided: the face is seen only
                                         from its outward side, the side of normal (dy, -dx) (counter-clockwise box edges)
    circles:  [[x, y, r], ...]           poles / pylons / pedestals
"""
import math

import numpy as np
import yaml


def load_map(path, use_optional=False):
    """segments / circles always; `optional_segments` / `optional_circles` (low-trust features, e.g. an obstacle that the rules place at random)
    only with use_optional=True (OFF by default). Optional key `origin: [ox, oy]`: every number in the file is then in DRAWING metres and the
    loader subtracts the origin (same rule as the venue map YAML); without it the numbers are in the odom frame as before."""
    with open(path, 'r') as f:
        data = yaml.safe_load(f) or {}
    ox, oy = (float(v) for v in data.get('origin', [0.0, 0.0]))
    segs = list(data.get('segments') or []) + (list(data.get('optional_segments') or []) if use_optional else [])
    circ = list(data.get('circles') or []) + (list(data.get('optional_circles') or []) if use_optional else [])
    segs = np.array(segs, dtype=float).reshape(-1, 4) - np.array([ox, oy, ox, oy])
    circ = np.array(circ, dtype=float).reshape(-1, 3) - np.array([ox, oy, 0.0])
    return segs, circ


def nearest_feature(pts, segs, circ, sensor=None, return_idx=False):
    """For each point (N,2): distance to the closest map feature (N,) and the unit vector from that feature to the point (N,2).
    sensor (2,): faces whose outward side does not hold the sensor are skipped (the far face of a thin wall cannot be seen).
    return_idx: also return the feature index (N,): segment i -> i, circle j -> len(segs) + j."""
    n = len(pts)
    best_d = np.full(n, np.inf)
    best_u = np.zeros((n, 2))
    best_i = np.full(n, -1)
    if len(segs):
        a, b = segs[:, 0:2], segs[:, 2:4]
        ab = b - a
        L2 = np.maximum((ab ** 2).sum(axis=1), 1e-12)
        ap = pts[:, None, :] - a[None, :, :]                                  # (N,S,2)
        t = np.clip((ap * ab[None]).sum(axis=2) / L2[None], 0.0, 1.0)
        q = a[None] + t[..., None] * ab[None]
        diff = pts[:, None, :] - q
        d = np.hypot(diff[..., 0], diff[..., 1])
        if sensor is not None:
            nrm = np.stack([ab[:, 1], -ab[:, 0]], axis=1)
            hidden = ((np.asarray(sensor)[None] - a) * nrm).sum(axis=1) <= 0.0
            d[:, hidden] = np.inf
        k = d.argmin(axis=1)
        dk = d[np.arange(n), k]
        better = dk < best_d
        best_d = np.where(better, dk, best_d)
        best_u[better] = diff[np.arange(n), k][better] / np.maximum(dk[better, None], 1e-9)
        best_i[better] = k[better]
    if len(circ):
        diff = pts[:, None, :] - circ[None, :, 0:2]
        r = np.hypot(diff[..., 0], diff[..., 1])
        d = np.abs(r - circ[None, :, 2])
        k = d.argmin(axis=1)
        dk = d[np.arange(n), k]
        better = dk < best_d
        best_d = np.where(better, dk, best_d)
        rk = np.maximum(r[np.arange(n), k], 1e-9)
        sgn = np.sign(rk - circ[k, 2])                    # outside the pole: away from the centre
        sgn[sgn == 0] = 1.0
        best_u[better] = (diff[np.arange(n), k] / rk[:, None] * sgn[:, None])[better]
        best_i[better] = len(segs) + k[better]
    if return_idx:
        return best_d, best_u, best_i
    return best_d, best_u


def coarse_offset(pts, segs, circ, radius, step, gate, sensor=None):
    """Grid search of a translation: the offset that puts the most points within gate of a feature.
    Ties (within 5 %): the smallest offset. Returns (offset (2,), best count, offsets (M,2), counts (M,))."""
    g = np.arange(-radius, radius + 1e-9, step)
    ox, oy = np.meshgrid(g, g)
    offs = np.stack([ox.ravel(), oy.ravel()], axis=1)
    counts = np.empty(len(offs), dtype=int)
    for i, o in enumerate(offs):
        d, _ = nearest_feature(pts + o, segs, circ, None if sensor is None else sensor + o)
        counts[i] = int((d < gate).sum())
    best = counts.max() if len(counts) else 0
    near_best = counts >= best - max(1, int(0.05 * best))
    mag = np.hypot(offs[:, 0], offs[:, 1])
    i = int(np.where(near_best, mag, np.inf).argmin())
    return offs[i], int(best), offs, counts


def refine(pts, segs, circ, d0, gate, iters=6, sensor=None):
    """Translation-only ICP (point to feature) from offset d0. Returns (offset, H (2x2), inlier count, rms)."""
    d = np.array(d0, dtype=float)
    H = np.zeros((2, 2)); n_in = 0; rms = float('inf')
    for _ in range(iters):
        dist, u = nearest_feature(pts + d, segs, circ, None if sensor is None else sensor + d)
        m = dist < gate
        n_in = int(m.sum())
        if n_in < 3:
            return d, np.zeros((2, 2)), n_in, float('inf')
        um, dm = u[m], dist[m]
        H = um.T @ um
        b = -(um * dm[:, None]).sum(axis=0)
        step = np.linalg.solve(H + 1e-3 * np.eye(2), b)
        d = d + step
        if np.hypot(*step) < 1e-3:
            break
    dist, u = nearest_feature(pts + d, segs, circ, None if sensor is None else sensor + d)
    m = dist < gate
    n_in = int(m.sum())
    if n_in >= 3:
        H = u[m].T @ u[m]
        rms = float(np.sqrt((dist[m] ** 2).mean()))
    return d, H, n_in, rms


def constrained(delta, H, min_eig):
    """Keep only the part of delta along eigen-directions of H with eigenvalue >= min_eig. Returns (delta, list of unit dirs)."""
    w, V = np.linalg.eigh(H)
    out = np.zeros(2); dirs = []
    for k in range(2):
        if w[k] >= min_eig:
            v = V[:, k]
            out += v * float(v @ delta)
            dirs.append(v)
    return out, dirs


def match(pts, segs, circ, sensor=None, search_m=2.0, step_m=0.2, gate_m=0.15, min_inliers=15, max_rms=0.05, min_eig=8.0, ambig_m=0.6,
          pole_min_features=3, pole_min_inliers=6, pole_min_eig=1.5, pole_max_rms=0.03, pole_max_offset_m=0.8,
          ambig_ratio=0.8, one_axis_max_offset_m=0.6, one_axis_min_eig=40.0):
    """Full fix. pts: (N,2) scan points in the odom frame, placed with the current pose estimate.
    Returns dict(ok, delta (2,), reason, n_in, rms, eig, n_feat). delta is the correction to ADD to the pose (only constrained directions).
    Two acceptance modes: STRONG (n_in >= min_inliers, eigenvalue >= min_eig: walls) or POLE (the inliers lie on at least
    pole_min_features distinct features, n_in >= pole_min_inliers, eigenvalue >= pole_min_eig: a few thin posts give few points,
    but several separate posts pin the position as well as a wall does)."""
    res = dict(ok=False, delta=np.zeros(2), reason='', n_in=0, rms=float('inf'), eig=(0.0, 0.0), n_feat=0)
    low = min(min_inliers, pole_min_inliers)
    if len(pts) == 0 or (len(segs) == 0 and len(circ) == 0):
        res['reason'] = 'no points or empty map'
        return res
    if sensor is not None:
        sensor = np.asarray(sensor, dtype=float)
    d0, _ = nearest_feature(pts, segs, circ)
    pts = pts[d0 < search_m + gate_m + 0.3]          # only points that can reach a feature inside the search window
    if len(pts) < low:
        res['reason'] = f'{len(pts)} points near the map'
        return res
    off, best, offs, counts = coarse_offset(pts, segs, circ, search_m, step_m, max(gate_m, step_m), sensor)
    d, H, n_in, rms = refine(pts, segs, circ, off, gate_m, sensor=sensor)
    w = np.linalg.eigvalsh(H) if n_in >= 3 else np.zeros(2)
    dist, _, fidx = nearest_feature(pts + d, segs, circ, None if sensor is None else sensor + d, return_idx=True)
    n_feat = len(np.unique(fidx[dist < gate_m]))
    res.update(n_in=n_in, rms=rms, eig=(float(w[0]), float(w[1])), n_feat=n_feat, feat_idx=[int(i) for i in np.unique(fidx[dist < gate_m]) if i >= 0])
    # Any fix on fewer than min_inliers points (posts, or a few wall points) is low-evidence: the strict limits below apply to all
    # of them, not only to post-dominated ones. S9 e00 2026-12-03 17:15: 6 points mostly on wall faces, rms 0.058, offset +1.71 m.
    pole_mode = n_in < min_inliers
    if n_in >= min_inliers:
        eig_lim = min_eig
    elif n_feat >= pole_min_features and n_in >= pole_min_inliers:
        eig_lim = pole_min_eig
    else:
        res['reason'] = f'{n_in} inliers on {n_feat} features (need {min_inliers}, or {pole_min_inliers} on {pole_min_features})'
        return res
    if rms > max_rms:
        res['reason'] = f'rms {rms:.3f} > {max_rms}'
        return res
    # POLE mode has few points, so unrelated objects (a mover, cones, a wall edge) can line up with distant posts. S9 e00 2026-12-03:
    # 8 points, rms 0.060, offset +1.73 m while the estimate was right to 0.04 m. Real pole fixes have rms < 0.02 and offsets < 0.8 m.
    if pole_mode and rms > pole_max_rms:
        res['reason'] = f'few-point fix rms {rms:.3f} > {pole_max_rms}'
        return res
    if pole_mode and float(np.hypot(*d)) > pole_max_offset_m:
        res['reason'] = f'few-point fix offset {float(np.hypot(*d)):.2f} m > {pole_max_offset_m} m (a few points can alias to distant posts)'
        return res
    delta, dirs = constrained(d, H, eig_lim)
    if not dirs:
        res['reason'] = f'no constrained direction (eig {w[0]:.1f}, {w[1]:.1f})'
        return res
    # Degenerate geometry: only ONE direction is constrained (one wall, a row of posts). Such a match slides along the
    # structure and cannot tell a true offset from an alias, so it may only make a small correction. PoC map 3 2026-12-07:
    # eig (5, 17), offset -2.21 m while the estimate was right.
    # A big one-direction offset is believed only with strong evidence (a long wall: eigenvalue >= one_axis_min_eig).
    if len(dirs) < 2 and float(np.hypot(*delta)) > one_axis_max_offset_m and float(w[1]) < one_axis_min_eig:
        res['reason'] = (f'degenerate: one constrained direction (eig {w[0]:.1f}, {w[1]:.1f} < {one_axis_min_eig}) and offset '
                         f'{float(np.hypot(*delta)):.2f} m > {one_axis_max_offset_m} m')
        return res
    rivals = offs[counts >= ambig_ratio * best] - off          # another, distant offset almost as good: aliasing (e.g. two similar poles)
    for v in dirs:
        if len(rivals) and np.abs(rivals @ v).max() > ambig_m:
            res['reason'] = 'ambiguous (a distant offset matches almost as well)'
            return res
    res.update(ok=True, delta=delta)
    return res


def scan_to_points(ranges, angle_min, angle_inc, pose_xy_yaw, lidar_x, r_min=0.15, r_max=8.0, self_mask=None):
    """LaserScan ranges -> (N,2) odom-frame points, lidar_link lidar_x ahead of base_link, same heading."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r > r_min) & (r < r_max)
    r, a = r[ok], a[ok]
    x, y, yaw = pose_xy_yaw
    bx = lidar_x + r * np.cos(a)
    by = r * np.sin(a)
    if self_mask is not None:
        keep = ~self_mask(bx - lidar_x, by)                # the rover's own wheels / rods are not landmarks
        bx, by = bx[keep], by[keep]
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([x + c * bx - s * by, y + s * bx + c * by], axis=1)
