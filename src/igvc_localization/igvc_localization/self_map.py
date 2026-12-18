"""Self-mapping LiDAR landmarks for game day, when no surveyed landmark map exists. Pure functions and one class, no ROS.

The rover builds its own map of STATIC features (straight wall segments and compact posts / boxes as circles) from its own scans
while the pose is still trusted, then matches later scans against the CONFIRMED features with scan_match.match (same segments /
circles format, same eigen / inlier / rms gates, same FixGate). Translation only: the heading stays the IMU yaw (CLAUDE.md 4.B).

Rules that keep the map from confirming its own errors:
  * One scan is first MATCHED against the map as it was before the scan, and only then used to update the map: a feature built
    from a scan is never matched against that same scan.
  * A feature becomes usable ("confirmed") only after >= min_obs sightings from positions >= min_spread_m apart.
  * New features are built only while the odometry travel since the last fully verified pose (start of run, or the last
    accepted map match that constrained BOTH directions) is below build_max_travel_m. Between fixes the pose drifts; this bounds the drift that gets baked into the map.
  * A confirmed feature is refined only by scans whose pose was verified by an accepted match, never by drifted scans.
  * A feature that should be visible (inside the field of view, in range, nothing in front of it) but is not returned
    for drop_misses scans in a row is dropped (moved or dynamic object).
Limit: the map lives in the (drifted) odom frame as it was while it was built, so absolute accuracy is bounded by the
drift accumulated before a feature was confirmed. Re-observation removes the drift GROWTH, not that initial error.
"""
import math
import os
import time

import numpy as np
import yaml

from igvc_localization import scan_match

DEFAULTS = dict(
    min_obs=6, min_spread_m=1.0, max_features=120, build_max_travel_m=5.0, drop_misses=6,
    post_radius_m=0.06, post_max_extent_m=0.4, post_min_pts=3,
    seg_min_len_m=0.4, seg_min_pts=6, seg_dev_m=0.05, seg_rms_m=0.025,
    merge_dist_m=0.12, merge_gap_m=0.3, merge_angle_deg=8.0, post_merge_m=0.15,
    vis_tol_m=0.3, vis_max_range_m=4.0, weight_cap=20,
)


# ---------------------------------------------------------------- extraction
def _fit_line(P):
    c = P.mean(axis=0)
    _, _, vt = np.linalg.svd(P - c, full_matrices=False)
    d = vt[0]
    nrm = np.array([d[1], -d[0]])
    perp = (P - c) @ nrm
    t = (P - c) @ d
    return c, d, perp, t


def _split_segments(P, seg_min_pts, seg_min_len, seg_dev, seg_rms, out):
    """Douglas-Peucker style: fit a line; where it does not fit, split at the worst point and recurse."""
    if len(P) < seg_min_pts:
        return
    c, d, perp, t = _fit_line(P)
    dev = np.abs(perp)
    if dev.max() <= seg_dev:
        if float(np.sqrt((perp ** 2).mean())) <= seg_rms and float(t.max() - t.min()) >= seg_min_len:
            out.append((c + d * t.min(), c + d * t.max()))
        return
    k = int(dev.argmax())
    if k < 1 or k > len(P) - 2:
        k = len(P) // 2
    _split_segments(P[:k + 1], seg_min_pts, seg_min_len, seg_dev, seg_rms, out)
    _split_segments(P[k:], seg_min_pts, seg_min_len, seg_dev, seg_rms, out)


def _fit_circle(P, sensor, r):
    """Centre of a circle of fixed radius r whose NEAR side the points lie on (Gauss-Newton from centroid + r away from the sensor)."""
    c = P.mean(axis=0)
    away = c - sensor
    away = away / max(float(np.hypot(*away)), 1e-9)
    c = c + away * r
    for _ in range(5):
        diff = P - c
        rho = np.maximum(np.hypot(diff[:, 0], diff[:, 1]), 1e-9)
        J = -diff / rho[:, None]
        res = rho - r
        step = np.linalg.solve(J.T @ J + 1e-3 * np.eye(2), -J.T @ res)
        c = c + step
        if float(np.hypot(*step)) < 1e-4:
            break
    return c


def extract_features(pts, sensor, p=None):
    """pts (N,2) odom-frame scan points IN SCAN ORDER, sensor (2,). Returns (segments, circles):
    segments [(a, b)] oriented so that the outward normal (dy, -dx) faces the sensor (scan_match one-sided convention);
    circles [(centre, r)]. Clusters by gaps, splits clusters at corners, long straight pieces = segments,
    short compact clusters = posts / boxes."""
    q = dict(DEFAULTS, **(p or {}))
    segs, circs = [], []
    pts = np.asarray(pts, dtype=float).reshape(-1, 2)
    sensor = np.asarray(sensor, dtype=float)
    if len(pts) < q['post_min_pts']:
        return segs, circs
    rng = np.hypot(pts[:, 0] - sensor[0], pts[:, 1] - sensor[1])
    step = np.hypot(*(pts[1:] - pts[:-1]).T) if len(pts) > 1 else np.zeros(0)
    brk = np.where(step > 0.10 + 0.05 * rng[:-1])[0] + 1
    for P in np.split(pts, brk):
        if len(P) < q['post_min_pts']:
            continue
        _, d, _, t = _fit_line(P)
        extent = float(t.max() - t.min())
        found = []
        if extent >= q['seg_min_len_m']:
            _split_segments(P, q['seg_min_pts'], q['seg_min_len_m'], q['seg_dev_m'], q['seg_rms_m'], found)
        elif extent <= q['post_max_extent_m']:
            r = float(min(0.25, max(q['post_radius_m'], 0.5 * extent)))
            circs.append((_fit_circle(P, sensor, r), r))
        for a, b in found:
            nrm = np.array([(b - a)[1], -(b - a)[0]])
            if float((sensor - a) @ nrm) <= 0.0:
                a, b = b, a
            segs.append((a, b))
    return segs, circs


# ------------------------------------------------------------------- the map
class SelfMap:
    def __init__(self, **params):
        self.p = dict(DEFAULTS, **params)
        self.feats = []              # dicts: kind 's' (a, b) or 'c' (c, r), n, obs (sensor positions), miss, fixed
        self.travel = 0.0            # odometry path since the last verified pose
        self.n_scans = 0
        self.n_built = 0
        self.n_dropped = 0
        self.last_verified = False
        self.match_nseg = 0

    # -- bookkeeping
    def add_travel(self, d):
        self.travel += float(d)

    def seed(self, segs, circ):
        """Surveyed features (fixed: always usable, never merged or dropped)."""
        for a in np.asarray(segs, dtype=float).reshape(-1, 4):
            self.feats.append(dict(kind='s', a=a[0:2].copy(), b=a[2:4].copy(), n=999, obs=[], miss=0, fixed=True))
        for c in np.asarray(circ, dtype=float).reshape(-1, 3):
            self.feats.append(dict(kind='c', c=c[0:2].copy(), r=float(c[2]), n=999, obs=[], miss=0, fixed=True))

    @staticmethod
    def spread(f):
        o = f['obs']
        if len(o) < 2:
            return 0.0
        a = np.asarray(o)
        return float(np.hypot(*(a[:, None, :] - a[None, :, :]).transpose(2, 0, 1)).max())

    def confirmed(self, f):
        return bool(f.get('fixed')) or (f['n'] >= self.p['min_obs'] and self.spread(f) >= self.p['min_spread_m'])

    def confirmed_arrays(self):
        segs = [np.concatenate([f['a'], f['b']]) for f in self.feats if f['kind'] == 's' and self.confirmed(f)]
        circ = [np.array([f['c'][0], f['c'][1], f['r']]) for f in self.feats if f['kind'] == 'c' and self.confirmed(f)]
        return np.array(segs, dtype=float).reshape(-1, 4), np.array(circ, dtype=float).reshape(-1, 3)

    def counts(self):
        s = sum(1 for f in self.feats if f['kind'] == 's' and self.confirmed(f))
        c = sum(1 for f in self.feats if f['kind'] == 'c' and self.confirmed(f))
        return s, c, len(self.feats)

    def learned_dict(self):
        """Confirmed LEARNED features in the landmark_map.yaml format (segments, circles; odom frame)."""
        out_s = [[round(float(v), 3) for v in np.concatenate([f['a'], f['b']])] for f in self.feats
                 if f['kind'] == 's' and not f.get('fixed') and self.confirmed(f)]
        out_c = [[round(float(f['c'][0]), 3), round(float(f['c'][1]), 3), round(float(f['r']), 3)] for f in self.feats
                 if f['kind'] == 'c' and not f.get('fixed') and self.confirmed(f)]
        return dict(segments=out_s, circles=out_c)

    def save(self, directory='~/.ros/igvc_maps'):
        """Write landmarks_<time>.yaml; returns the path, or '' when there is nothing confirmed."""
        d = self.learned_dict()
        if not d['segments'] and not d['circles']:
            return ''
        directory = os.path.expanduser(directory)
        os.makedirs(directory, exist_ok=True)
        path = os.path.join(directory, time.strftime('landmarks_%Y%m%d_%H%M%S.yaml'))
        header = ('# Landmarks learned by checkpoint_correction_node (scan_match_self_map) in ONE run. Same format as landmark_map.yaml.\n'
                  '# Frame: the odom frame of that run (origin = where the rover started, +x = its start heading). Valid for another run only\n'
                  '# if the rover starts at the SAME place and heading. Accuracy: bounded by the odometry drift while features were built.\n'
                  '# Reuse: landmark_map:=<this file> scan_match_enabled:=true\n')
        with open(path, 'w') as f:
            f.write(header)
            yaml.safe_dump(d, f, default_flow_style=None)
        return path

    # -- association / merge
    def _find_seg(self, a, b):
        p = self.p
        d2 = (b - a) / max(float(np.hypot(*(b - a))), 1e-9)
        best, best_d = None, 1e9
        for f in self.feats:
            if f['kind'] != 's' or f.get('fixed'):
                continue
            d1 = (f['b'] - f['a'])
            L1 = max(float(np.hypot(*d1)), 1e-9)
            d1 = d1 / L1
            if float(d1 @ d2) < math.cos(math.radians(p['merge_angle_deg'])):
                continue
            n1 = np.array([d1[1], -d1[0]])
            dist = max(abs(float((q - f['a']) @ n1)) for q in (a, b, 0.5 * (a + b)))
            if dist > p['merge_dist_m']:
                continue
            t1 = sorted((float(f['a'] @ d1), float(f['b'] @ d1)))
            t2 = sorted((float(a @ d1), float(b @ d1)))
            if max(t1[0], t2[0]) - min(t1[1], t2[1]) > p['merge_gap_m']:
                continue
            if dist < best_d:
                best, best_d = f, dist
        return best

    def _find_circ(self, c, r):
        best, best_d = None, 1e9
        for f in self.feats:
            if f['kind'] != 'c' or f.get('fixed'):
                continue
            d = float(np.hypot(*(f['c'] - c)))
            if d < self.p['post_merge_m'] and abs(f['r'] - r) < 0.1 and d < best_d:
                best, best_d = f, d
        return best

    def _merge_seg(self, f, a2, b2):
        w = min(f['n'], self.p['weight_cap'])
        d1 = (f['b'] - f['a'])
        d1 = d1 / max(float(np.hypot(*d1)), 1e-9)
        d2 = (b2 - a2) / max(float(np.hypot(*(b2 - a2))), 1e-9)
        d = w * d1 + d2
        d = d / max(float(np.hypot(*d)), 1e-9)
        n = np.array([d[1], -d[0]])
        off = (w * float((0.5 * (f['a'] + f['b'])) @ n) + float((0.5 * (a2 + b2)) @ n)) / (w + 1.0)
        ts = [float(v @ d) for v in (f['a'], f['b'], a2, b2)]
        f['a'], f['b'] = d * min(ts) + n * off, d * max(ts) + n * off

    def _merge_circ(self, f, c, r):
        w = min(f['n'], self.p['weight_cap'])
        f['c'] = (w * f['c'] + c) / (w + 1.0)
        f['r'] = (w * f['r'] + r) / (w + 1.0)

    @staticmethod
    def _note_obs(f, sensor):
        if all(float(np.hypot(*(o - sensor))) > 0.25 for o in f['obs']):
            f['obs'].append(np.array(sensor, dtype=float))
            if len(f['obs']) > 12:
                f['obs'].pop(1)          # keep the oldest position (the spread baseline) and the newest ones

    # -- visibility (decay)
    def _expected_unseen(self, f, sensor, yaw, ranges, a0, ainc):
        """True when the feature should be in view (in the field of view, in range, side facing the sensor) and the beams
        there return something much farther away: it is not there any more. Beams that return something nearer = hidden."""
        p = self.p
        if f['kind'] == 's':
            samples = [f['a'] + t * (f['b'] - f['a']) for t in (0.25, 0.5, 0.75)]
            d = f['b'] - f['a']
            nrm = np.array([d[1], -d[0]])
            nrm = nrm / max(float(np.hypot(*nrm)), 1e-9)
            if float((sensor - f['a']) @ nrm) <= 0.0:
                return False
        else:
            samples = [f['c']]
        n_miss = 0
        for s in samples:
            rel = s - sensor
            rho = float(np.hypot(*rel))
            if rho < 0.4 or rho > p['vis_max_range_m']:
                return False
            if f['kind'] == 's':
                if abs(float(rel @ nrm)) / rho < 0.35:          # grazing: the beam hardly returns from such a face
                    return False
                expect = rho
            else:
                expect = rho - f['r']
            bearing = math.atan2(rel[1], rel[0]) - yaw
            bearing = (bearing + math.pi) % (2 * math.pi) - math.pi
            k = int(round((bearing - a0) / ainc))
            if k < 1 or k > len(ranges) - 2:
                return False
            near = ranges[k - 1:k + 2]
            near = np.where(np.isfinite(near) & (near > 0.05), near, np.inf)
            if np.any(np.abs(near - expect) < p['vis_tol_m']):
                return False                                    # something is there: seen
            if np.any(near < expect - p['vis_tol_m']):
                return False                                    # hidden behind a nearer object: no evidence
            n_miss += 1
        return n_miss == len(samples)

    # -- one scan
    def step(self, now, pts, sensor, yaw, ranges, a0, ainc, build_ok, gate, gain, match_kw):
        """Match against the confirmed map, then update the map. Returns (r, acc, (dx, dy), why):
        r = scan_match result dict (None: nothing to match against), acc = the FixGate accepted it, (dx, dy) = the offset to
        apply (gain / step limits), why = gate reason."""
        self.n_scans += 1
        sensor = np.asarray(sensor, dtype=float)
        segs, circ = self.confirmed_arrays()
        self.match_nseg = len(segs)          # feature indices in r['feat_idx'] refer to THIS confirmed set
        r, acc, applied, why = None, False, (0.0, 0.0), ''
        if len(segs) + len(circ):
            r = scan_match.match(pts, segs, circ, sensor=sensor, **match_kw)
            if r['ok']:
                acc, applied, why = gate.evaluate(now, r['delta'], gain)
        verified = bool(r is not None and r['ok'] and acc)
        shift = np.asarray(r['delta'], dtype=float) if verified else np.zeros(2)
        inconsistent = r is not None and r['n_in'] > 0 and not verified      # landmarks in view, but the pose does not agree
        # FULL verification = both directions constrained (eigenvalues of the match both above the pole limit). A fix along
        # one wall pair verifies only the lateral direction: the along-track drift is still unchecked, so the travel anchor
        # stays and confirmed features are not refined with that scan.
        full = verified and float(r['eig'][0]) >= float(match_kw.get('pole_min_eig', 1.5))
        if full:
            self.travel = 0.0
        self.last_verified = full
        build = bool(build_ok) and self.travel < self.p['build_max_travel_m'] and not inconsistent
        if build or full:
            self._update(np.asarray(pts, dtype=float) + shift, sensor + shift, yaw, ranges, a0, ainc, build, full)
        return r, acc, applied, why

    def _update(self, pts, sensor, yaw, ranges, a0, ainc, build, verified):
        p = self.p
        segs, circs = extract_features(pts, sensor, p)
        seen = set()
        created = set()
        for a, b in segs:
            f = self._find_seg(a, b)
            if f is not None:
                seen.add(id(f))
                if self.confirmed(f) and not verified:
                    continue
                if build or verified:
                    self._merge_seg(f, a, b)
                    f['n'] += 1
                    f['miss'] = 0
                    self._note_obs(f, sensor)
            elif build:
                f = dict(kind='s', a=a.copy(), b=b.copy(), n=1, obs=[sensor.copy()], miss=0, fixed=False)
                self.feats.append(f)
                created.add(id(f))
                self.n_built += 1
        for c, r in circs:
            f = self._find_circ(c, r)
            if f is not None:
                seen.add(id(f))
                if self.confirmed(f) and not verified:
                    continue
                self._merge_circ(f, c, r)
                f['n'] += 1
                f['miss'] = 0
                self._note_obs(f, sensor)
            elif build:
                f = dict(kind='c', c=c.copy(), r=float(r), n=1, obs=[sensor.copy()], miss=0, fixed=False)
                self.feats.append(f)
                created.add(id(f))
                self.n_built += 1
        # decay: expected in view but not returned
        keep = []
        ranges = np.asarray(ranges, dtype=float)
        for f in self.feats:
            if f.get('fixed') or id(f) in seen or id(f) in created:
                keep.append(f)
                continue
            conf = self.confirmed(f)
            if (conf and verified) or (not conf and build):
                if self._expected_unseen(f, sensor, yaw, ranges, a0, ainc):
                    f['miss'] += 1
                    if f['miss'] >= p['drop_misses']:
                        self.n_dropped += 1
                        continue
            keep.append(f)
        self.feats = keep
        if len(self.feats) > p['max_features']:               # cap: unconfirmed first, weakest first
            self.feats.sort(key=lambda f: (bool(f.get('fixed')), self.confirmed(f), f['n']))
            drop = len(self.feats) - p['max_features']
            self.n_dropped += drop
            self.feats = self.feats[drop:]
