"""Ground-truth lane-tape check for the arena course (pure Python).

The arena lane is 1.76 m wide: tape centre lines at +-0.88 m from the lane centre line, tape 0.08-0.09 m wide. A footprint corner more
than INNER = 0.88 - 0.045 m from every lane centre line is ON or OVER a tape. Centre lines: the carpet / two-tape models at the start
(igvc_arena.sdf: carpet_straight_1, carpet_turn_left, twotape_straight_1) and every leg of tools/sim/gen_course_tape.py.

Only trace points whose base_link is within NEAR_M of a centre line are checked (off the taped course nothing is reported).
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'sim'))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'sim2d'))
from scan2d import geometry as _geometry  # noqa: E402  (robot_geometry.yaml of this source tree)
_G = _geometry()
from gen_course_tape import LEGS, leg_polyline, HALF_LANE  # noqa: E402

TAPE_HALF = 0.045
INNER = HALF_LANE - TAPE_HALF                     # 0.835 m: farther than this from every centre line = on the tape
NEAR_M = 1.2
HALF_L, HALF_W = _G['footprint_length'] / 2.0, _G['footprint_width'] / 2.0        # rover footprint (robot_geometry.yaml footprint_length / footprint_width)

START_LINES = [[(-0.2, 0.0), (6.2, 0.0)], [(6.0, 0.0), (12.5, 3.2)], [(12.4, 3.2), (15.6, 3.2)]]
CENTRE_LINES = START_LINES + [leg_polyline(leg) for leg in LEGS]


def _seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def centre_dist(px, py):
    """Distance from (px, py) to the nearest lane centre line."""
    best = 1e9
    for line in CENTRE_LINES:
        for (ax, ay), (bx, by) in zip(line, line[1:]):
            best = min(best, _seg_dist(px, py, ax, ay, bx, by))
    return best


def corners(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * dl - s * dw, y + s * dl + c * dw) for dl in (HALF_L, -HALF_L) for dw in (HALF_W, -HALF_W)]


def check_trace(trace):
    """trace: dicts with t, x, y, yaw (ground truth). Returns dict(max_over_m, over_s, first_over_t, worst=(t, x, y)).
    max_over_m > 0 = a footprint corner went that far onto / past the inner tape edge."""
    worst, over_s, first_t, prev_t = -1e9, 0.0, None, None
    worst_at = None
    for p in trace:
        if centre_dist(p['x'], p['y']) > NEAR_M:
            prev_t = p['t']
            continue
        over = max(centre_dist(cx, cy) for cx, cy in corners(p['x'], p['y'], p['yaw'])) - INNER
        if over > worst:
            worst, worst_at = over, (round(p['t'], 1), round(p['x'], 2), round(p['y'], 2))
        if over > 0.0:
            if first_t is None:
                first_t = p['t']
            if prev_t is not None:
                over_s += p['t'] - prev_t
        prev_t = p['t']
    return dict(max_over_m=round(worst, 3) if worst > -1e8 else None, over_s=round(over_s, 1), first_over_t=first_t, worst=worst_at)


def tape_windows(trace, min_s=0.3):
    """Time windows (t0, t1, max_over, x, y at the worst point) where a footprint corner is on / over the tape."""
    out, cur = [], None
    for p in trace:
        if centre_dist(p['x'], p['y']) > NEAR_M:
            over = -1.0
        else:
            over = max(centre_dist(cx, cy) for cx, cy in corners(p['x'], p['y'], p['yaw'])) - INNER
        if over > 0.0:
            if cur is None:
                cur = [p['t'], p['t'], over, p['x'], p['y']]
            cur[1] = p['t']
            if over > cur[2]:
                cur[2:] = [over, p['x'], p['y']]
        elif cur is not None:
            if cur[1] - cur[0] >= min_s:
                out.append(tuple(round(v, 2) for v in cur))
            cur = None
    if cur is not None and cur[1] - cur[0] >= min_s:
        out.append(tuple(round(v, 2) for v in cur))
    return out


if __name__ == '__main__':      # tape_check.py trace.csv  (s9_mission.py output: t, gt_x, gt_y, gt_yaw)
    import csv
    rows = list(csv.DictReader(open(sys.argv[1])))
    tr = [dict(t=float(r['t']), x=float(r['gt_x']), y=float(r['gt_y']), yaw=float(r['gt_yaw'])) for r in rows if r['gt_x']]
    print('summary', check_trace(tr))
    for w in tape_windows(tr):
        print('on/over tape: t %.1f-%.1f s, max %.2f m at (%.2f, %.2f)' % w)
