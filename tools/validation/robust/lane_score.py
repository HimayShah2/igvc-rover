"""Score the lane estimator offline on a frame bank made by lane_framebank.py (no simulator needed).
Usage: lane_score.py <bank_dir> [--dump <dir>] [key=value estimator params ...]
Reports per course: detection rate, mean |lat| error, mean |hdg| error, and how often a reported confidence >= 0.5 is wrong
(wrong = lat error > 0.15 m or hdg error > 0.15 rad). The last number is the one that matters: a confident wrong answer steers the rover off the path.
"""
import json, math, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'src', 'igvc_perception', 'igvc_perception'))
import cv2, numpy as np
from lane_geometry import GroundProjector
from lane_estimator import LaneEstimator

LAT_TOL, HDG_TOL, CONF_USE = 0.15, 0.15, 0.5


def main():
    bank_dir = sys.argv[1]; dump = None; params = {}
    args = sys.argv[2:]
    while args:
        a = args.pop(0)
        if a == '--dump': dump = args.pop(0); os.makedirs(dump, exist_ok=True)
        elif '=' in a: k, v = a.split('='); params[k] = float(v)
    bank = json.load(open(os.path.join(bank_dir, 'bank.json')))
    est = LaneEstimator(GroundProjector(), **params)
    rows = {}
    for r in bank:
        if abs(r['lat']) > 0.8 or abs(r['hdg']) > 0.6:
            continue          # rover was displaced from the commanded pose (collision): ground truth is outside the lane, not a fair test
        img = cv2.imread(os.path.join(bank_dir, r['file']))
        o = est.estimate(img, r.get('scan') or None)
        used = o['conf'] >= CONF_USE
        el, eh = o['lat'] - r['lat'], o['hdg'] - r['hdg']
        bad = used and (abs(el) > LAT_TOL or abs(eh) > HDG_TOL)
        rows.setdefault(r['course'], []).append((used, abs(el), abs(eh), bad, r['file'], o['conf'], el, eh))
        if dump and (bad or not used):
            b = o['bev'].copy(); e = cv2.cvtColor(o['edge'], cv2.COLOR_GRAY2BGR)
            cv2.imwrite(os.path.join(dump, ('BAD_' if bad else 'MISS_') + r['file']), np.hstack([cv2.resize(img, (b.shape[1] * 2, b.shape[0] * 2)), cv2.resize(b, None, fx=2, fy=2), cv2.resize(e, None, fx=2, fy=2)]))
    tot_n = tot_used = tot_bad = 0
    print(f"{'course':20s} {'n':>3s} {'used':>5s} {'|lat|':>7s} {'|hdg|':>7s} {'confident-wrong':>16s}")
    for c, v in rows.items():
        n = len(v); used = [x for x in v if x[0]]
        ml = np.mean([x[1] for x in used]) if used else float('nan'); mh = np.mean([x[2] for x in used]) if used else float('nan')
        bad = sum(x[3] for x in v); tot_n += n; tot_used += len(used); tot_bad += bad
        print(f"{c:20s} {n:3d} {len(used):5d} {ml:7.3f} {mh:7.3f} {bad:10d}/{len(used)}")
    print(f"TOTAL: used {tot_used}/{tot_n}, confident-wrong {tot_bad}/{max(1, tot_used)}")


main()
