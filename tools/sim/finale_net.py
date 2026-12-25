#!/usr/bin/env python3
"""Road network of the grand finale maps (finale_maps.py): centre-line polylines of one width, and everything derived from them: junctions,
continuous lane lines, kerbs, asphalt strips, street extensions and the filler streets of a layout family. Pure geometry, no SDF, no ROS.

A road is a densified centre line (0.1 m). Two roads whose samples lie on each other and run the same way are ONE street (drawn once).
A junction is where the surface of one road covers the other; lane lines and kerbs stop there and resume behind it."""
import math

import numpy as np

STEP = 0.1
PAR = math.cos(math.radians(25.0))          # two directions within 25 deg count as parallel


def densify(seq, step=STEP):
    pts = [tuple(seq[0])]
    for a, b in zip(seq, seq[1:]):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        if d < 1e-9:
            continue
        n = max(1, int(math.ceil(d / step - 1e-6)))
        pts += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)]
    return pts


def tangents(a):
    """Unit direction of every sample of an (n, 2) array."""
    d = np.empty_like(a)
    d[1:-1] = a[2:] - a[:-2]
    d[0], d[-1] = a[1] - a[0], a[-1] - a[-2]
    n = np.hypot(d[:, 0], d[:, 1])
    n[n < 1e-9] = 1.0
    return d / n[:, None]


def offset(pts, d):
    """The polyline moved d m to the left."""
    a = np.asarray(pts, float)
    t = tangents(a)
    return a + d * np.stack([-t[:, 1], t[:, 0]], axis=1)


def simplify(run, tol=0.02):
    """A polyline as few straight segments [x0, y0, x1, y1] that keep within tol of it."""
    run = np.asarray(run, float)
    out, i = [], 0
    while i < len(run) - 1:
        j = i + 1
        while j + 1 < len(run):
            a, b = run[i], run[j + 1]
            d = math.hypot(*(b - a))
            m = run[i + 1:j + 1]
            if d < 1e-6 or np.any(np.abs((b[0] - a[0]) * (m[:, 1] - a[1]) - (b[1] - a[1]) * (m[:, 0] - a[0])) / d > tol):
                break
            j += 1
        if math.hypot(*(run[j] - run[i])) > 0.05:
            out.append([float(run[i][0]), float(run[i][1]), float(run[j][0]), float(run[j][1])])
        i = j
    return out


def lane_path(corners, r_left, r_right):
    """A driven line through `corners` with every corner rounded: (dense points, waypoint points)."""
    pts, wps = [tuple(corners[0])], []
    for i in range(1, len(corners) - 1):
        a, c, b = corners[i - 1], corners[i], corners[i + 1]
        u = np.subtract(c, a) / math.hypot(*np.subtract(c, a))
        v = np.subtract(b, c) / math.hypot(*np.subtract(b, c))
        cross = u[0] * v[1] - u[1] * v[0]
        turn = math.atan2(cross, float(np.dot(u, v)))
        if abs(turn) < 0.05:
            continue
        R = r_left if turn > 0 else r_right
        cut = R * math.tan(abs(turn) / 2)
        p0 = np.asarray(c) - u * cut
        side = 1.0 if turn > 0 else -1.0
        centre = p0 + side * R * np.array([-u[1], u[0]])
        a0 = math.atan2(p0[1] - centre[1], p0[0] - centre[0])
        n = max(2, int(R * abs(turn) / STEP))
        arc = [(centre[0] + R * math.cos(a0 + turn * k / n), centre[1] + R * math.sin(a0 + turn * k / n)) for k in range(n + 1)]
        seg = densify([pts[-1], tuple(p0)])
        for k in range(30, len(seg) - 15, 30):              # a waypoint every 3 m on the straights
            wps.append(seg[k])
        pts += seg[1:] + arc[1:]
        wps += [arc[0], arc[n // 2], arc[-1]]
    seg = densify([pts[-1], tuple(corners[-1])])
    for k in range(30, len(seg) - 15, 30):
        wps.append(seg[k])
    pts += seg[1:]
    wps.append(tuple(corners[-1]))
    return pts, wps


class Hash:
    """Samples of all roads in 4 m cells: (x, y, direction x, direction y, road index)."""
    CELL = 4.0

    def __init__(self, roads=()):
        self.cells = {}
        for k, r in enumerate(roads):
            self.add(r.a, k)

    def add(self, a, k):
        t = tangents(a)
        rows = np.column_stack([a, t, np.full(len(a), k)])
        for key in set(map(tuple, np.floor(a / self.CELL).astype(int))):
            sel = rows[(np.floor(a / self.CELL).astype(int) == key).all(axis=1)]
            self.cells.setdefault(key, []).append(sel)

    def near(self, p, r):
        """(rows, distances) of every sample within r of p."""
        n = int(r / self.CELL) + 1
        cx, cy = int(math.floor(p[0] / self.CELL)), int(math.floor(p[1] / self.CELL))
        got = [c for i in range(-n, n + 1) for j in range(-n, n + 1) for c in self.cells.get((cx + i, cy + j), ())]
        if not got:
            return np.empty((0, 5)), np.empty(0)
        rows = np.concatenate(got)
        d = np.hypot(rows[:, 0] - p[0], rows[:, 1] - p[1])
        return rows[d < r], d[d < r]


class Road:
    def __init__(self, pts, kind):
        self.a = np.asarray(densify([tuple(p) for p in pts]), float)
        self.kind = kind                    # 'route' | 'cross' | 'filler' | 'ring' | 'circle'
        self.core = (self.a[0].copy(), self.a[-1].copy())      # ends as asked for, before any extension

    @property
    def pts(self):
        return [tuple(p) for p in self.a]


class Network:
    def __init__(self, hw):
        self.hw = hw                        # half road width
        self.roads = []
        self.keep = []                      # (x0, y0, x1, y1): no extension and no filler street through here
        self.discs = []                     # (x, y, r): a roundabout; a street that reaches it ends on it
        self.ring = None                    # (x0, y0, x1, y1) of the perimeter road centre line

    def add(self, pts, kind):
        r = Road(pts, kind)
        self.roads.append(r)
        return r

    # -------------------------------------------------------------------------------------------- queries
    def in_keep(self, p):
        return any(r[0] <= p[0] <= r[2] and r[1] <= p[1] <= r[3] for r in self.keep)

    def parallel_near(self, h, p, t, own=None, reach=None):
        """A road that runs beside (not on) a street at p with direction t, closer than `reach` (default: closer than a pavement allows)."""
        rows, d = h.near(p, 2 * self.hw + 1.4 if reach is None else reach)
        if not len(d):
            return False
        par = np.abs(rows[:, 2] * t[0] + rows[:, 3] * t[1]) > PAR
        lat = np.abs((rows[:, 0] - p[0]) * -t[1] + (rows[:, 1] - p[1]) * t[0])
        ok = par & (lat > 0.35)
        if own is not None:
            ok &= rows[:, 4] != own
        return bool(ok.any())

    def crossing(self, h, p, t, own):
        rows, d = h.near(p, 0.2)
        if not len(d):
            return False
        return bool(((rows[:, 4] != own) & (np.abs(rows[:, 2] * t[0] + rows[:, 3] * t[1]) <= PAR)).any())

    # -------------------------------------------------------------------------------------------- growth
    def ring_road(self, bbox, margin, radius=4.0, wobble=0.0, rng=None):
        x0, y0, x1, y1 = bbox[0] - margin, bbox[1] - margin, bbox[2] + margin, bbox[3] + margin
        self.ring = (x0, y0, x1, y1)
        pts = []
        for cx, cy, a0 in ((x1 - radius, y0 + radius, -90), (x1 - radius, y1 - radius, 0), (x0 + radius, y1 - radius, 90), (x0 + radius, y0 + radius, 180)):
            pts += [(cx + radius * math.cos(math.radians(a0 + d)), cy + radius * math.sin(math.radians(a0 + d))) for d in range(0, 91, 10)]
        pts.append(pts[0])
        road = self.add(pts, 'ring')
        if wobble:                          # irregular outline, pushed OUTWARD only
            a = road.a
            c = np.array([(x0 + x1) / 2, (y0 + y1) / 2])
            u = np.arange(len(a)) / (len(a) - 1) * math.tau          # periodic: the loop closes
            ph = (rng or __import__('random')).uniform(0.0, 6.0)
            bump = 0.5 + 0.3 * np.sin(5 * u + ph) + 0.2 * np.sin(9 * u + 2 * ph)
            out = (a - c) / np.maximum(np.hypot(*(a - c).T)[:, None], 1e-6)
            road.a = a + out * (wobble * bump)[:, None]
            road.a[-1] = road.a[0]

    def _outside_ring(self, p):
        r = self.ring
        return not (r[0] < p[0] < r[2] and r[1] < p[1] < r[3])

    def ring_hit(self, p, t):
        """Where the ray from p along t meets the perimeter road."""
        k = 0.0
        ring = [r for r in self.roads if r.kind == 'ring'][0].a
        while k < 400.0:
            q = (p[0] + t[0] * k, p[1] + t[1] * k)
            if self._outside_ring(q):
                d = np.hypot(ring[:, 0] - q[0], ring[:, 1] - q[1])
                if d.min() < 0.12 or d.min() > 0.6 and k > 1.0:
                    return q
            k += 0.1
        return (p[0] + t[0] * k, p[1] + t[1] * k)

    def extend(self, road, end, h, free_first, limit=400.0, curve=0.0):
        """Carry one end of a street (end = 0 | -1) on until it meets the perimeter road or a roundabout, has run `limit` m, or must stop.
        curve: sideways bulge of the new stretch (old-town and park streets)."""
        own = self.roads.index(road)
        a = road.a
        j = min(len(a) - 1, 8)
        p = a[0] if end == 0 else a[-1]
        t = (a[0] - a[j]) if end == 0 else (a[-1] - a[-1 - j])
        t = t / math.hypot(*t)
        s, last_cross, q = 0.0, None, p
        reached = False
        ring = [i for i, r in enumerate(self.roads) if r.kind == 'ring']
        while s < limit:
            s += 0.25
            q = p + t * s
            if any(math.hypot(q[0] - x, q[1] - y) <= r for x, y, r in self.discs):
                reached = True
                break
            if s > free_first and (self.in_keep(q) or self.parallel_near(h, q, t, own)):
                s -= 0.25
                q = p + t * s
                break
            if ring:
                rows, d = h.near(q, 0.2)
                if len(d) and (rows[:, 4] == ring[0]).any():
                    reached = True
                    break
            if self.crossing(h, q, t, own):
                last_cross = s
            if ring and self._outside_ring(q):
                q = np.asarray(self.ring_hit(q - t * 0.3, t))
                reached = True
                break
        if not reached and last_cross is not None and s - last_cross > self.hw + 3.0:
            q = p + t * (last_cross + self.hw + 2.0)
        if math.hypot(*(q - p)) < 0.2:
            return
        seg = np.asarray(densify([tuple(p), tuple(q)]))[1:]
        length = math.hypot(*(q - p))
        if curve and length > 9.0:
            run = np.arange(1, len(seg) + 1) / len(seg)
            start = min(0.3, free_first / length)                  # the corner stays straight
            u = np.clip((run - start) / (1.0 - start), 0.0, 1.0)
            for amp in (curve, -curve):
                bent = seg + (amp * np.sin(math.pi * u) ** 2)[:, None] * np.array([-t[1], t[0]])
                if not any(self.in_keep(b) or self.parallel_near(h, b, t, own) or any(math.hypot(b[0] - x, b[1] - y) <= r + 1.0 for x, y, r in self.discs)
                           for b, v in zip(bent[::5], u[::5]) if v > 0):
                    seg = bent
                    break
        road.a = np.vstack([seg[::-1], a]) if end == 0 else np.vstack([a, seg])

    def fill(self, coords_step, h, rng, axis, lo, hi, span, curve=0.0, stub=0.0, block=7.5):
        """Filler streets parallel to one axis in every gap wider than 2 * coords_step. axis 0: streets x = const running from lo to hi in y.
        block: a filler street keeps hw + block m from a street beside it, so blocks are big enough for buildings.
        curve: sideways amplitude; stub: probability that a street with one junction stays as a dead end."""
        used = [span[0], span[1]]
        for r in self.roads:
            t = tangents(r.a)
            straight = np.abs(t[:, axis]) < 0.02          # samples running along the other axis
            vals, n = np.unique(np.round(r.a[straight][:, axis], 1), return_counts=True)
            used += [float(v) for v, c in zip(vals, n) if c > 40]
        used = sorted(used)
        todo = []
        for a, b in zip(used, used[1:]):
            n = int((b - a) / coords_step)
            todo += [a + (b - a) * (k + 1) / (n + 1) for k in range(n)]
        for c in todo:
            c += rng.uniform(-1.0, 1.0)
            line = np.arange(lo, hi + 1e-9, 0.25)
            pts = np.zeros((len(line), 2))
            pts[:, axis], pts[:, 1 - axis] = c, line
            t = np.zeros(2)
            t[1 - axis] = 1.0
            if curve:
                wave = curve * np.sin((line - lo) / (hi - lo) * math.tau * rng.choice((1.5, 2.0, 2.5)) + rng.uniform(0, 3))
                pts[:, axis] += wave * np.minimum(1.0, np.minimum(line - lo, hi - line) / 4.0)
            own = len(self.roads)
            ok = [not (self.in_keep(q) or any(math.hypot(q[0] - x, q[1] - y) <= r + 1.0 for x, y, r in self.discs)
                       or self.parallel_near(h, q, t, reach=self.hw + block)) for q in pts]
            run = []
            for i, q in enumerate(list(pts) + [None]):
                if q is not None and ok[i]:
                    run.append(i)
                    continue
                if len(run) > 4:
                    hits = [k for k in run if self.crossing(h, pts[k], t, own)]
                    groups = [k for n, k in enumerate(hits) if n == 0 or k - hits[n - 1] > 4]
                    if len(groups) >= 2:
                        self.add(pts[groups[0]:hits[-1] + 1], 'filler')
                        h.add(self.roads[-1].a, len(self.roads) - 1)
                    elif len(groups) == 1 and rng.random() < stub:
                        k = groups[0]
                        side = (run[0], k) if k - run[0] > run[-1] - k else (k, run[-1])
                        if side[1] - side[0] > 14:
                            seg = pts[max(side[0], k - 28):k + 1] if side[0] != k else pts[k:min(side[1], k + 28) + 1]
                            self.add(seg, 'filler')
                            h.add(self.roads[-1].a, len(self.roads) - 1)
                run = []

    def trim(self):
        """A street end that runs only a little past another street is cut back to the crossing: a clean corner or T, never a barrier
        inside a junction."""
        h = Hash(self.roads)
        span = int((self.hw + 1.6) / STEP)
        for k, r in enumerate(self.roads):
            if r.kind in ('ring', 'circle'):
                continue
            for end in (0, -1):
                a = r.a if end == 0 else r.a[::-1]
                t = tangents(a)
                best = None
                for i in range(min(span, len(a) - 2)):
                    rows, d = h.near(a[i], 0.12)
                    if len(d):
                        hit = (rows[:, 4] != k) & (np.abs(rows[:, 2] * t[i, 0] + rows[:, 3] * t[i, 1]) <= PAR)
                        if hit.any() and (best is None or d[hit].min() < best[0]):
                            best = (d[hit].min(), i)
                if best and best[1] > 0:
                    a = a[best[1]:]
                    r.a = a if end == 0 else a[::-1]
        h = Hash(self.roads)
        gone = []
        for k, r in enumerate(self.roads):          # a dead end stays well clear of every other street, never a barrier at its edge
            if r.kind in ('ring', 'circle'):
                continue
            for end in (0, -1):
                a = r.a if end == 0 else r.a[::-1]
                rows, d = h.near(a[0], 0.5)
                if ((rows[:, 4] != k).any() if len(d) else False) or any(math.hypot(a[0][0] - x, a[0][1] - y) <= c + 0.4 for x, y, c in self.discs):
                    continue
                core = r.core[0] if end == 0 else r.core[1]
                i = 0
                while i < len(a) - 1:
                    if r.kind == 'cross' and math.hypot(*(a[i] - core)) < 0.15:   # a requested junction leg is never cut
                        break
                    rows, d = h.near(a[i], 2 * self.hw + 0.8)
                    other = rows[:, 4] != k
                    if not (len(d) and other.any()) or d[other].min() < 0.12:      # clear of every street, or back on a crossing
                        break
                    i += 1
                if i >= len(a) - 10:                # nothing left that is a street of its own
                    gone.append(k)
                    break
                r.a = a[i:] if end == 0 else a[i:][::-1]
        self.roads = [r for k, r in enumerate(self.roads) if k not in gone]
        self.join()
        self.lengthen()

    def _run(self, h, k, end):
        """Length of the dead-end leg at one end of street k: from the barrier back to the edge of the first other street."""
        r = self.roads[k]
        a = r.a if end == 0 else r.a[::-1]
        run = 0.0
        for p in a:
            rows, _ = h.near(p, self.hw)
            if (rows[:, 4] != k).any() or any(math.hypot(p[0] - x, p[1] - y) <= c + 0.1 for x, y, c in self.discs):
                break
            run += STEP
        return run

    def _open_ends(self):
        out = []
        for point, heading in self.dead_ends():
            k, end = min(((k, e) for k, r in enumerate(self.roads) for e in (0, -1)), key=lambda ke: math.dist(self.roads[ke[0]].a[ke[1]], point))
            out.append((k, end, np.array(point), np.array((math.cos(heading), math.sin(heading)))))
        return out

    def join(self, along_max=14.0, lat_max=3.0):
        """Two dead ends that face each other, a little offset, become one street through a gentle S."""
        again = True
        while again:
            again = False
            ends = self._open_ends()
            for i, (k, e, p, t) in enumerate(ends):
                for m, f, q, u in ends[i + 1:]:
                    d = q - p
                    along, lat = float(d @ t), float(d @ np.array((-t[1], t[0])))
                    if m == k or float(t @ u) > -0.9 or not 0.3 < along <= along_max or abs(lat) > min(lat_max, along):
                        continue
                    n = max(int(along / STEP), 2)
                    x = np.arange(1, n) / n
                    bend = p + np.outer(x * along, t) + np.outer(lat * x * x * (3 - 2 * x), np.array((-t[1], t[0])))
                    if any(self.in_keep(b) for b in bend):
                        continue
                    first = self.roads[k].a if e != 0 else self.roads[k].a[::-1]
                    second = self.roads[m].a if f == 0 else self.roads[m].a[::-1]
                    self.roads[k].a = np.vstack([first, bend, second])
                    del self.roads[m]
                    again = True
                    break
                if again:
                    break

    def lengthen(self, want=4.5):
        """A dead end that barely leaves its junction is carried on to `want` m (or to the next street it then meets)."""
        h = Hash(self.roads)
        for k, end, p, t in self._open_ends():
            run = self._run(h, k, end)
            if run >= want - 0.4:
                continue
            new = []
            for n in range(1, int((want - run + 6.0) / STEP)):
                q = p + t * n * STEP
                rows, d = h.near(q, self.hw + 0.8)
                other = rows[:, 4] != k
                if self.in_keep(q):
                    break
                if len(d) and other.any():
                    if d[other].min() < 0.12:               # reached the other street: a junction, not a stub
                        new.append(q)
                        break
                    new.append(q)
                    continue
                new.append(q)
                if n * STEP >= want - run:
                    break
            if new:
                a = self.roads[k].a
                self.roads[k].a = np.vstack([new[::-1], a]) if end == 0 else np.vstack([a, new])
                h = Hash(self.roads)

    # -------------------------------------------------------------------------------------------- derived geometry
    def dead_ends(self):
        """(point, heading) of every street end that meets no other road: each gets an end-of-road barrier."""
        h = Hash(self.roads)
        out = []
        for k, r in enumerate(self.roads):
            if r.kind == 'ring':
                continue
            for p, q in ((r.a[0], r.a[min(8, len(r.a) - 1)]), (r.a[-1], r.a[max(len(r.a) - 9, 0)])):
                rows, d = h.near(p, 0.5)
                if ((rows[:, 4] != k).any() if len(d) else False) or any(math.hypot(p[0] - x, p[1] - y) <= c + 0.4 for x, y, c in self.discs):
                    continue
                out.append(((float(p[0]), float(p[1])), math.atan2(p[1] - q[1], p[0] - q[0])))
        return out

    def _masks(self, k, h):
        """Per sample of road k: (duplicate of an earlier road, in a junction box)."""
        r = self.roads[k]
        t = tangents(r.a)
        dup, box = np.zeros(len(r.a), bool), np.zeros(len(r.a), bool)
        for i, p in enumerate(r.a):
            rows, d = h.near(p, self.hw + 0.3)
            if not len(d):
                continue
            par = np.abs(rows[:, 2] * t[i, 0] + rows[:, 3] * t[i, 1]) > PAR
            dup[i] = bool(((rows[:, 4] < k) & par & (d < 0.35)).any())
            box[i] = bool(((rows[:, 4] != k) & ~par).any())
        return dup, box

    def lines(self):
        """Lane lines: per road {'left' | 'centre' | 'right': (points, kept)} and the masks."""
        h = Hash(self.roads)
        out = []
        for k, r in enumerate(self.roads):
            dup, box = self._masks(k, h)
            got = dict(dup=dup, box=box, kind=r.kind)
            for name, off in (('left', self.hw - 0.1), ('centre', 0.0), ('right', -(self.hw - 0.1))):
                pts = offset(r.a, off) if off else r.a
                keep = ~dup
                t = tangents(r.a)
                for i, q in enumerate(pts):
                    if not keep[i]:
                        continue
                    rows, d = h.near(q, self.hw - 0.15 if off else self.hw)
                    if not len(d):
                        continue
                    other = rows[:, 4] != k
                    if not off:
                        other &= np.abs(rows[:, 2] * t[i, 0] + rows[:, 3] * t[i, 1]) <= PAR
                    keep[i] = not other.any()
                    if off:                                   # a tight bend folds the inner line over itself
                        dist = np.hypot(r.a[:, 0] - q[0], r.a[:, 1] - q[1]).min()
                        keep[i] &= dist > abs(off) - 0.12
                got[name] = (pts, keep)
            out.append(got)
        return out

    def junctions(self):
        """Centres of the places where two roads meet at an angle."""
        h = Hash(self.roads)
        found = []
        for k, r in enumerate(self.roads):
            t = tangents(r.a)
            for i, p in enumerate(r.a):
                rows, d = h.near(p, 0.15)
                if len(d) and ((rows[:, 4] != k) & (np.abs(rows[:, 2] * t[i, 0] + rows[:, 3] * t[i, 1]) <= PAR)).any():
                    if all(math.hypot(p[0] - x, p[1] - y) > self.hw + 0.5 for x, y in found):
                        found.append((float(p[0]), float(p[1])))
        return found

    def kerbs(self, drops=(), drop_discs=()):
        """Kerb runs (lists of points) along both edges, open at junctions, drop rectangles and drop discs."""
        h = Hash(self.roads)
        junctions = np.asarray(self.junctions() or [(1e9, 1e9)])
        runs = []
        for k, r in enumerate(self.roads):
            dup, _ = self._masks(k, h)
            for off in (self.hw + 0.04, -(self.hw + 0.04)):
                pts = offset(r.a, off)
                run = []
                for i, q in enumerate(pts):
                    ok = not dup[i]
                    if ok:
                        rows, d = h.near(q, self.hw + 0.02)
                        ok = not (len(d) and (rows[:, 4] != k).any())
                    ok = ok and np.hypot(junctions[:, 0] - q[0], junctions[:, 1] - q[1]).min() > self.hw * 1.414 + 0.3
                    ok = ok and np.hypot(r.a[:, 0] - q[0], r.a[:, 1] - q[1]).min() > abs(off) - 0.08
                    ok = ok and not any(a <= q[0] <= c and b <= q[1] <= e for a, b, c, e in drops)
                    ok = ok and not any(math.hypot(q[0] - x, q[1] - y) < c for x, y, c in drop_discs)
                    if ok:
                        run.append(q)
                    if (not ok or i == len(pts) - 1) and run:
                        if len(run) > 5:
                            runs.append(np.asarray(run))
                        run = []
        return runs

    def samples(self):
        """Every centre-line sample of every road, (n, 2)."""
        return np.vstack([r.a for r in self.roads])
