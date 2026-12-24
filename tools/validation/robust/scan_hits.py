#!/usr/bin/env python3
"""What the sim LiDAR really sees on the competition field: python3 scan_hits.py RUN_DIR (needs scans.npz from comp_mission.py).
Every scan point (GT pose, lidar lidar_x ahead of base_link) is attached to the nearest feature of the world (static box, STOP pole, ramp rectangle outline,
uneven blocks) within 0.08 m. Only scans with |pitch|, |roll| < 1 deg. Prints per feature: scans with a hit, total hits, nearest / farthest range, so the landmark map can list only what is seen."""
import math, os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'sim'))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'sim2d'))
from scan2d import geometry as _geometry  # noqa: E402  (robot_geometry.yaml of this source tree)
_G = _geometry()
import competition_world as W


def seg_d(p, a, b):
    ab = np.array(b) - np.array(a)
    t = np.clip(((p - a) @ ab) / max(ab @ ab, 1e-12), 0, 1)
    return np.hypot(*(p - (np.array(a) + t[:, None] * ab)).T)


def main(d):
    z = np.load(os.path.join(d, 'scans.npz'))
    G = W.geometry()
    rp = G['ramp']
    feats = {}
    x0, y0, x1, y1 = G['box']
    feats['static_box'] = [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]
    sx, sy = G['sign']
    feats['stop_pole'] = [((sx, sy), (sx, sy))]
    for name, (a, b, c, e) in {'ramp_outline': (rp['x0'], rp['y0'], rp['x1'], rp['y1'])}.items():
        feats[name] = [((a, b), (c, b)), ((c, b), (c, e)), ((c, e), (a, e)), ((a, e), (a, b))]
    feats['uneven'] = [seg for blk in G['uneven'] for seg in [((blk[0], blk[1]), (blk[2], blk[1])), ((blk[2], blk[1]), (blk[2], blk[3])), ((blk[2], blk[3]), (blk[0], blk[3])), ((blk[0], blk[3]), (blk[0], blk[1]))]]
    import csv
    tr = list(csv.DictReader(open(os.path.join(d, 'trace.csv'))))
    tt = np.array([float(r['t']) for r in tr]); pit = np.array([abs(float(r['gt_pitch'])) for r in tr]); rol = np.array([abs(float(r['gt_roll'])) for r in tr])
    LEVEL = math.radians(1.0)
    stats = {k: dict(scans=0, hits=0, rmin=99, rmax=0, ex=[]) for k in feats}
    tot = 0
    for i in range(len(z['t'])):
        j = int(np.argmin(np.abs(tt - z['t'][i])))
        if pit[j] > LEVEL or rol[j] > LEVEL:
            continue                                  # scan plane not level (ramp, blocks): only level scans say what the plane hits
        x, y, yaw = z['pose'][i]
        r = z['ranges'][i]
        a = z['amin'] + z['ainc'] * np.arange(len(r))
        ok = np.isfinite(r) & (r > 0.15) & (r < 8)
        lx, ly = _G['lidar_x'] + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        P = np.stack([x + math.cos(yaw) * lx - math.sin(yaw) * ly, y + math.sin(yaw) * lx + math.cos(yaw) * ly], axis=1)
        rr = r[ok]
        tot += len(P)
        for k, segs in feats.items():
            dm = np.min([seg_d(P, np.array(s0), np.array(s1)) for s0, s1 in segs], axis=0)
            m = dm < (0.08 if k != 'stop_pole' else 0.06)
            if m.any():
                st = stats[k]; st['scans'] += 1; st['hits'] += int(m.sum()); st['rmin'] = min(st['rmin'], float(rr[m].min())); st['rmax'] = max(st['rmax'], float(rr[m].max()))
    print(f'{len(z["t"])} scans, {tot} valid points')
    for k, st in stats.items():
        print(f'{k:14s} scans with a hit {st["scans"]:3d}  hits {st["hits"]:4d}  range {st["rmin"]:.2f}..{st["rmax"]:.2f} m')


if __name__ == '__main__':
    main(sys.argv[1])
