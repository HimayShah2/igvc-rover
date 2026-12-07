#!/usr/bin/env python3
"""Evaluate the OpenCV sign detector (igvc_perception/sign_detect.py) on REAL road-sign photos, separately from the generated bank.

Data (NOT in the repo, never committed; images are only read): /home/himayspc/igvc-data/signs/  (or --root)
  gtsrb/**  GTSRB Final Test images (*.ppm crops) + GTSRB_Final_Test_GT.csv  (Filename;Width;Height;Roi.X1;Roi.Y1;Roi.X2;Roi.Y2;ClassId)
  gtsdb/**  FullIJCNN2013 scenes (*.ppm) + gt.txt  (file;x1;y1;x2;y2;class)
Class ids: 14 STOP, 0 / 1 / 2 = speed 20 / 30 / 50, 3..8 = other speed limits.

GTSRB crops: each crop is cut to its ROI, scaled to --size px and pasted on a sim background frame (sky + grass) at a plausible sign height, then
detected with the sim camera model. Files are split by file number: even = TUNE half, odd = REPORT half (numbers for the report come from the
REPORT half only; thresholds were not tuned on it).
GTSDB scenes: full frames, detector run at native size with the physical range / height gates opened (the dash camera is not our camera).

Usage: eval_datasets.py [--root DIR] [--size 80] [--max-crops N] [--max-scenes N]
"""
import argparse
import csv
import glob
import os
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'igvc_perception'))
from igvc_perception import sign_detect as sd   # noqa: E402

DEFAULT_ROOT = '/home/himayspc/igvc-data/signs'
FX, PITCH, CAMZ, W, H = 453.4, 0.08, 0.40, 640, 360
SPEED_OTHER = (3, 4, 5, 6, 7, 8)
NAMES = {14: 'STOP', 0: 'SPEED_20', 1: 'SPEED_30', 2: 'SPEED_50'}


def have_data(root=DEFAULT_ROOT):
    return bool(glob.glob(os.path.join(root, 'gtsrb', '**', 'GT-final_test.csv'), recursive=True)
                + glob.glob(os.path.join(root, 'gtsrb', '**', 'GTSRB_Final_Test_GT.csv'), recursive=True)) and \
        bool(glob.glob(os.path.join(root, 'gtsrb', '**', '*.ppm'), recursive=True))


def read_img(path):
    return cv2.imread(path, cv2.IMREAD_COLOR)


def load_gtsrb(root):
    csv_path = (glob.glob(os.path.join(root, 'gtsrb', '**', 'GT-final_test.csv'), recursive=True)
                + glob.glob(os.path.join(root, 'gtsrb', '**', 'GTSRB_Final_Test_GT.csv'), recursive=True))[0]
    base = os.path.dirname(csv_path)
    imgs = {os.path.basename(p): p for p in glob.glob(os.path.join(root, 'gtsrb', '**', '*.ppm'), recursive=True)}
    rows = []
    with open(csv_path, newline='') as f:
        for r in csv.DictReader(f, delimiter=';'):
            fn = r['Filename'].replace('.png', '.ppm')
            if fn in imgs:
                rows.append((fn, imgs[fn], int(r['Roi.X1']), int(r['Roi.Y1']), int(r['Roi.X2']), int(r['Roi.Y2']), int(r['ClassId'])))
    return rows


def predicted(dets):
    """('STOP' | 'S20' | 'S30' | 'S50' | 'SPEED' | None) of the best detection of a crop frame."""
    best = None
    for d in sorted(dets, key=lambda q: -q.score):
        if d.kind == 'STOP':
            return 'STOP'
        if d.kind == 'SPEED' and best is None:
            best = {'SPEED_LIMIT_20': 'S20', 'SPEED_LIMIT_30': 'S30', 'SPEED_LIMIT_50': 'S50'}.get(d.tag, 'SPEED')
    return best


def crop_frame(img, size, bgname='bg_1.jpg'):
    bg = cv2.imread(os.path.join(ROOT, 'tests', 'data', 'signs', bgname))
    s = cv2.resize(img, (size, size), interpolation=cv2.INTER_AREA if size < img.shape[1] else cv2.INTER_CUBIC)
    # centre row at 0.8 m height for a sign of 0.45 m at the distance this size means
    dist = 0.45 * FX / size
    row = H / 2.0 + FX * np.tan(np.arctan((CAMZ - 0.8) / dist) - PITCH)
    cy = int(max(size / 2 + 2, min(row, 300 - size / 2)))
    cx = 320
    bg[cy - size // 2:cy - size // 2 + size, cx - size // 2:cx - size // 2 + size] = s
    return bg


def eval_gtsrb(root, size=80, max_crops=None, cfg=None):
    cfg = cfg or sd.SignConfig()
    rows = load_gtsrb(root)
    out = {}
    for half, sel in (('tune', 0), ('report', 1)):
        sub = [r for r in rows if int(os.path.splitext(r[0])[0]) % 2 == sel]
        if max_crops:
            rng = np.random.RandomState(0)
            sub = [sub[i] for i in sorted(rng.choice(len(sub), min(max_crops, len(sub)), replace=False))]
        conf = {}
        for fn, path, x1, y1, x2, y2, cid in sub:
            im = read_img(path)
            if im is None:
                continue
            im = im[y1:y2 + 1, x1:x2 + 1]
            fr = crop_frame(im, size)
            d, _ = sd.detect_signs_and_lights(fr, cfg, FX, PITCH, CAMZ, 320, 242)
            p = predicted(d)
            truth = {14: 'STOP', 0: 'S20', 1: 'S30', 2: 'S50'}.get(cid, 'SPEED_OTHER' if cid in SPEED_OTHER else 'OTHER')
            conf.setdefault(truth, {}).setdefault(p, 0)
            conf[truth][p] += 1
        out[half] = conf
    return out


def report_gtsrb(res):
    for half in ('tune', 'report'):
        conf = res[half]
        print('== GTSRB crops, %s half%s' % (half, '  (numbers to quote)' if half == 'report' else ''))
        for truth in ('STOP', 'S20', 'S30', 'S50', 'SPEED_OTHER', 'OTHER'):
            row = conf.get(truth, {})
            n = sum(row.values())
            if not n:
                continue
            if truth in ('STOP', 'S20', 'S30', 'S50'):
                ok = row.get(truth, 0)
                generic = row.get('SPEED', 0) if truth != 'STOP' else 0
                print('  %-12s n=%5d  recall %5.1f %%  (generic SPEED_LIMIT %5.1f %%)  confusions %s' % (
                    truth, n, 100.0 * ok / n, 100.0 * generic / n, {k: v for k, v in row.items() if k not in (truth, 'SPEED', None)}))
            elif truth == 'SPEED_OTHER':
                bad = sum(v for k, v in row.items() if k in ('S20', 'S30', 'S50'))
                print('  %-12s n=%5d  called a speed sign %5.1f %%, mislabelled 20/30/50 %5.1f %%, called STOP %5.1f %%' % (
                    truth, n, 100.0 * sum(v for k, v in row.items() if k not in (None,)) / n, 100.0 * bad / n, 100.0 * row.get('STOP', 0) / n))
            else:
                print('  %-12s n=%5d  false STOP %5.1f %%, false speed %5.1f %%' % (
                    truth, n, 100.0 * row.get('STOP', 0) / n, 100.0 * sum(v for k, v in row.items() if k not in (None, 'STOP')) / n))
        # precision of each predicted class over ALL crops
        for p in ('STOP', 'S20', 'S30', 'S50'):
            tot = sum(r.get(p, 0) for r in conf.values())
            tp = conf.get(p, {}).get(p, 0)
            if tot:
                print('  precision %-5s %5.1f %%  (%d of %d predictions)' % (p, 100.0 * tp / tot, tp, tot))


def load_gtsdb(root):
    gt_path = glob.glob(os.path.join(root, 'gtsdb', '**', 'gt.txt'), recursive=True)
    if not gt_path:
        return {}
    base = os.path.dirname(gt_path[0])
    boxes = {}
    for line in open(gt_path[0]):
        p = line.strip().split(';')
        if len(p) == 6:
            boxes.setdefault(p[0].replace('.jpg', '.ppm'), []).append((int(p[1]), int(p[2]), int(p[3]), int(p[4]), int(p[5])))
    return {os.path.join(base, k): v for k, v in boxes.items()}


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    return inter / float((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter + 1e-9)


def eval_gtsdb(root, max_scenes=None):
    scenes = load_gtsdb(root)
    cfg = sd.SignConfig(sign_min_dist_m=0.0, sign_max_dist_m=1e6, sign_height_min_m=-1e6, sign_height_max_m=1e6,
                        light_max_dist_m=1e6, light_height_min_m=-1e6, light_height_max_m=1e6)
    files = sorted(scenes)
    if max_scenes:
        files = files[:max_scenes]
    stats = {'STOP': [0, 0], 'SPEED': [0, 0], 'digit': [0, 0]}
    fp = {'STOP': 0, 'SPEED': 0, 'LIGHT': 0}
    n_img = multi_n = multi_ok = 0
    times = []
    for f in files:
        im = read_img(f)
        if im is None:
            continue
        h, w = im.shape[:2]
        t = time.perf_counter()
        d, _ = sd.detect_signs_and_lights(im, cfg, 0.75 * w, 0.0, 1.0, h, int(0.7 * h))
        times.append((time.perf_counter() - t) * 1000)
        n_img += 1
        gts = [(x1, y1, x2, y2, c) for x1, y1, x2, y2, c in scenes[f] if c == 14 or c in (0, 1, 2) + SPEED_OTHER]
        used = set()
        hits = 0
        for g in gts:
            kind = 'STOP' if g[4] == 14 else 'SPEED'
            stats[kind][1] += 1
            best, bi = 0.0, None
            for i, q in enumerate(d):
                if i in used or q.kind != kind:
                    continue
                v = iou(g[:4], (q.cx - q.w / 2, q.cy - q.h / 2, q.cx + q.w / 2, q.cy + q.h / 2))
                if v > best:
                    best, bi = v, i
            if bi is not None and best >= 0.5:
                used.add(bi); stats[kind][0] += 1; hits += 1
                if g[4] in (0, 1, 2):
                    stats['digit'][1] += 1
                    stats['digit'][0] += int(d[bi].tag == 'SPEED_LIMIT_%d' % (20, 30, 50)[g[4]])
        for i, q in enumerate(d):
            if i not in used:
                fp[q.kind] += 1
        if len(gts) >= 2:
            multi_n += len(gts); multi_ok += hits
    return dict(stats=stats, fp=fp, images=n_img, multi=(multi_ok, multi_n), ms=float(np.mean(times)) if times else 0.0)


def report_gtsdb(r):
    print('== GTSDB full scenes (%d images, detector at native size, physical gates open)' % r['images'])
    for k in ('STOP', 'SPEED'):
        ok, n = r['stats'][k]
        print('  %-6s recall (IoU >= 0.5) %4d / %4d = %5.1f %%' % (k, ok, n, 100.0 * ok / max(1, n)))
    ok, n = r['stats']['digit']
    print('  digits right on detected 20/30/50 signs: %d / %d' % (ok, n))
    print('  false detections per image: %s' % {k: round(v / max(1, r['images']), 3) for k, v in r['fp'].items()})
    print('  signs in frames with >= 2 signs found: %d / %d' % r['multi'])
    print('  detector time: mean %.1f ms per frame' % r['ms'])


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', default=DEFAULT_ROOT)
    ap.add_argument('--size', type=int, default=80)
    ap.add_argument('--max-crops', type=int, default=None)
    ap.add_argument('--max-scenes', type=int, default=None)
    a = ap.parse_args()
    if not have_data(a.root):
        print('no GTSRB data under %s' % a.root)
    else:
        report_gtsrb(eval_gtsrb(a.root, a.size, a.max_crops))
    if load_gtsdb(a.root) if os.path.isdir(os.path.join(a.root, 'gtsdb')) else False:
        report_gtsdb(eval_gtsdb(a.root, a.max_scenes))
    else:
        print('no GTSDB data under %s' % a.root)
