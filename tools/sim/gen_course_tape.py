#!/usr/bin/env python3
"""Generate the course tape models of src/igvc_simulation/worlds/igvc_arena.sdf (ASSUMED layout, not from the rulebook).

Every leg is a lane centre line (straights, circular arcs, S-curves of two arcs, a quarter ellipse). Along the direction of travel the
LEFT tape is yellow (0.98 0.85 0.05) and the RIGHT tape is white (0.98 0.98 0.98). No red and no blue tape: red is the payload detector
colour and blue is the arrow detector colour. One <model name="course_tape_<leg>"> per leg: static, visual-only boxes 0.09 m wide and
0.005 m thick, model z 0.004, tapes at +-0.88 m from the centre line (same construction as twotape_straight_1).

Arcs are cut into segments whose OUTER tape chord is at most 0.5 m. The models are written between the marker comments
<!-- COURSE_TAPE_BEGIN --> and <!-- COURSE_TAPE_END --> of the world file, so the script can be run again.

Usage: gen_course_tape.py [--world PATH] [--dry-run]
The importable names (LEGS, leg_polyline, tape_polylines, HALF_LANE) are used by tools/sim/preview_arena_map.py.
"""
import argparse
import math
import os

HALF_LANE = 0.88
TAPE_W, TAPE_T, TAPE_Z = 0.09, 0.005, 0.004
MAX_SEG = 0.5
YELLOW, WHITE = '0.98 0.85 0.05 1', '0.98 0.98 0.98 1'
BEGIN, END = '<!-- COURSE_TAPE_BEGIN -->', '<!-- COURSE_TAPE_END -->'
WORLD = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src', 'igvc_simulation', 'worlds', 'igvc_arena.sdf')


class Leg:
    """Centre line as a list of (x, y, heading). Heading 0 = +x (east), + = left (counter clockwise)."""

    def __init__(self, name, x, y, heading_deg):
        self.name, self.pts = name, [(x, y, math.radians(heading_deg))]

    @property
    def end(self):
        return self.pts[-1]

    def line_to(self, x, y):
        x0, y0, _ = self.end
        h = math.atan2(y - y0, x - x0)
        self.pts[-1] = (x0, y0, h)            # the start of a straight takes the straight's heading
        self.pts.append((x, y, h))
        return self

    def arc(self, cx, cy, sweep_deg):
        """Circular arc about (cx, cy) from the current point; sweep > 0 = counter clockwise (left turn)."""
        x0, y0, _ = self.end
        r = math.hypot(x0 - cx, y0 - cy)
        a0 = math.atan2(y0 - cy, x0 - cx)
        sw = math.radians(sweep_deg)
        sgn = 1.0 if sw > 0 else -1.0
        r_out = r + HALF_LANE                 # the outer tape is on the left of a right turn and on the right of a left turn
        n = max(1, math.ceil(abs(sw) * r_out / MAX_SEG - 1e-9))
        for k in range(1, n + 1):
            a = a0 + sw * k / n
            self.pts.append((cx + r * math.cos(a), cy + r * math.sin(a), a + sgn * math.pi / 2))
        # the first point carries the tangent of the arc too
        self.pts[-n - 1] = (x0, y0, a0 + sgn * math.pi / 2)
        return self

    def s_curve(self, x1, y1):
        """Two equal arcs (no straight between): heading unchanged at both ends, ends at (x1, y1). The heading is the current one."""
        x0, y0, h = self.end
        c, s = math.cos(h), math.sin(h)
        dx, dy = (x1 - x0) * c + (y1 - y0) * s, -(x1 - x0) * s + (y1 - y0) * c      # in the frame of the start heading
        th = 2.0 * math.atan2(abs(dy), dx)
        r = dx / (2.0 * math.sin(th))
        turn = -1.0 if dy < 0 else 1.0
        nx, ny = -s, c                                                               # left normal
        cx1, cy1 = x0 + turn * r * nx, y0 + turn * r * ny
        self.arc(cx1, cy1, turn * math.degrees(th))
        x2, y2, h2 = self.end
        c2x, c2y = x2 - turn * r * (-math.sin(h2)), y2 - turn * r * math.cos(h2)
        self.arc(c2x, c2y, -turn * math.degrees(th))
        return self

    def quarter_ellipse(self, x1, y1, step=0.4):
        """Smooth turn from the current heading (east) to a south heading at (x1, y1): a quarter ellipse about (x0, y1), cubic Bezier."""
        x0, y0, h = self.end
        assert abs(h) < 1e-6, 'quarter_ellipse starts heading east'
        a, b, k = x1 - x0, y0 - y1, 0.5522847498
        p = [(x0, y0), (x0 + k * a, y0), (x1, y1 + k * b), (x1, y1)]
        m = 60
        pts = []
        for i in range(m + 1):
            t = i / m
            u = 1 - t
            bx = u**3 * p[0][0] + 3 * u * u * t * p[1][0] + 3 * u * t * t * p[2][0] + t**3 * p[3][0]
            by = u**3 * p[0][1] + 3 * u * u * t * p[1][1] + 3 * u * t * t * p[2][1] + t**3 * p[3][1]
            dxt = 3 * u * u * (p[1][0] - p[0][0]) + 6 * u * t * (p[2][0] - p[1][0]) + 3 * t * t * (p[3][0] - p[2][0])
            dyt = 3 * u * u * (p[1][1] - p[0][1]) + 6 * u * t * (p[2][1] - p[1][1]) + 3 * t * t * (p[3][1] - p[2][1])
            pts.append((bx, by, math.atan2(dyt, dxt)))
        # resample by arc length so that the outer tape chord stays <= MAX_SEG (min radius b^2/a, checked by the caller)
        length = sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) for i in range(m))
        n = max(1, math.ceil(length / step))
        cum = [0.0]
        for i in range(m):
            cum.append(cum[-1] + math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]))
        self.pts[-1] = (x0, y0, 0.0)
        j = 0
        for q in range(1, n + 1):
            target = length * q / n
            while j < m - 1 and cum[j + 1] < target:
                j += 1
            f = (target - cum[j]) / max(cum[j + 1] - cum[j], 1e-12)
            xx = pts[j][0] + f * (pts[j + 1][0] - pts[j][0])
            yy = pts[j][1] + f * (pts[j + 1][1] - pts[j][1])
            hh = pts[j][2] + f * (pts[j + 1][2] - pts[j][2])
            self.pts.append((xx, yy, hh))
        self.pts[-1] = (x1, y1, -math.pi / 2)
        return self


def build_legs():
    legs = []

    l2 = Leg('L2', 15.5, 3.2, 0)
    l2.arc(15.5, 1.7, -180).line_to(13.4, 0.2).arc(13.4, -1.15, 180)
    legs.append(l2)

    l3 = Leg('L3', 13.4, -2.5, 0)
    l3.line_to(29.5, -2.55)
    legs.append(l3)

    l4 = Leg('L4', 29.5, -2.6, 0)
    l4.arc(29.5, -1.2, 180).line_to(22.4, 0.2).arc(22.4, 2.15, -180).line_to(26.0, 4.1)
    legs.append(l4)

    l5l = Leg('L5_left', 26.0, 4.1, 0)
    l5l.s_curve(28.4, 5.8).line_to(33.5, 5.8).quarter_ellipse(38.0, 1.6)
    legs.append(l5l)

    l5r = Leg('L5_right', 26.0, 4.1, 0)
    l5r.s_curve(28.0, 2.1).line_to(36.7929, 2.1).arc(36.7929, 2.1 - 1.7071, -45)     # R 1.707, ends (38.0, 1.6) heading south-east
    legs.append(l5r)

    l6 = Leg('L6', 38.0, 1.6, -90)
    l6.line_to(38.0, 1.2).arc(36.8, 1.2, -90).line_to(36.6, 0.0)
    legs.append(l6)

    l7 = Leg('L7', 35.0, -1.3, -90)
    l7.line_to(35.0, -3.7).arc(36.3, -3.7, 90).line_to(44.5, -5.0)
    legs.append(l7)

    l8 = Leg('L8', 44.5, -5.0, 0)
    l8.arc(44.5, -8.25, -180).line_to(-3.0, -11.5).arc(-3.0, -10.0, -90).line_to(-4.5, -1.5).arc(-3.0, -1.5, -90).line_to(-0.8, 0.0)
    legs.append(l8)
    return legs


LEGS = build_legs()


def leg_polyline(leg):
    return [(x, y) for x, y, _ in leg.pts]


def tape_polylines(leg):
    """(left, right) offset polylines (lists of (x, y)); left = +HALF_LANE along the left normal of the direction of travel."""
    left = [(x - HALF_LANE * math.sin(h), y + HALF_LANE * math.cos(h)) for x, y, h in leg.pts]
    right = [(x + HALF_LANE * math.sin(h), y - HALF_LANE * math.cos(h)) for x, y, h in leg.pts]
    return left, right


def model_sdf(leg):
    left, right = tape_polylines(leg)
    lines = [f'    <model name="course_tape_{leg.name}">', '      <static>true</static>', f'      <pose>0 0 {TAPE_Z} 0 0 0</pose>', '      <link name="l">']
    for side, poly, col in (('left_yellow', left, YELLOW), ('right_white', right, WHITE)):
        for i, (cx, cy, yaw, ln) in enumerate(_boxes_leg(leg, poly)):
            lines.append(f'        <visual name="{side}_{i:02d}"><pose>{cx:.4f} {cy:.4f} 0 0 0 {yaw:.5f}</pose><geometry><box><size>{ln:.4f} {TAPE_W} {TAPE_T}</size></box></geometry>'
                         f'<material><diffuse>{col}</diffuse></material></visual>')
    lines += ['      </link>', '    </model>']
    return '\n'.join(lines)


def _boxes_leg(leg, poly):
    """Merge runs of collinear segments (straights) into one box; arcs / curves keep their short segments."""
    segs = []
    for i in range(len(poly) - 1):
        x0, y0 = poly[i]; x1, y1 = poly[i + 1]
        ln = math.hypot(x1 - x0, y1 - y0)
        if ln < 1e-6:
            continue
        segs.append([x0, y0, x1, y1, math.atan2(y1 - y0, x1 - x0)])
    merged = []
    for sgm in segs:
        if merged and abs(math.remainder(sgm[4] - merged[-1][4], 2 * math.pi)) < 1e-6:
            merged[-1][2], merged[-1][3] = sgm[2], sgm[3]
        else:
            merged.append(sgm)
    out = []
    for x0, y0, x1, y1, yaw in merged:
        ln = math.hypot(x1 - x0, y1 - y0)
        short = ln < 0.9
        out.append(((x0 + x1) / 2, (y0 + y1) / 2, yaw, ln + (0.03 if short else 0.0)))
    return out


def generate():
    return '\n'.join(model_sdf(leg) for leg in LEGS)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--world', default=WORLD)
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()
    text = open(a.world).read()
    i, j = text.index(BEGIN), text.index(END)
    new = text[:i + len(BEGIN)] + '\n' + generate() + '\n    ' + text[j:]
    nvis = new.count('<visual name="left_yellow_') + new.count('<visual name="right_white_')
    if a.dry_run:
        print(f'{len(LEGS)} legs, {nvis} tape boxes (dry run, nothing written)')
        return
    open(a.world, 'w').write(new)
    print(f'wrote {len(LEGS)} legs, {nvis} tape boxes into {os.path.normpath(a.world)}')


if __name__ == '__main__':
    main()
