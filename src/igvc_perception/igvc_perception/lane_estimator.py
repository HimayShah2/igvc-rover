"""Colour-agnostic lane estimator (pure numpy/cv2, no ROS).

Idea (inverse-perspective-mapping lane followers, e.g. IGVC teams): project the camera image onto the ground plane, find
straight boundary lines there, pick a left/right pair, and read the rover's lateral offset and heading from the pair.

Nothing here knows tape colours. A boundary is any strong CIELAB colour step on the ground (a tape has two edges 5-10 cm apart,
a carpet has one), so white-on-grass, dark-on-light, same-colour in/out or red-on-grey all work as long as the boundary
differs from its surroundings.

Output convention (matches /lane_offset): lat = rover offset from the lane centre, + = rover is LEFT of centre [m];
hdg = rover heading minus lane direction, + = rover points left of the lane [rad]; conf in [0, 1].
"""
import math

import numpy as np

try:
    import cv2
except ImportError:
    cv2 = None

DEFAULTS = dict(
    blur=5,                  # px, Gaussian kernel on the BEV
    edge_floor=45.0,         # minimum Lab gradient magnitude that counts as an edge
    edge_k=6.0,              # ... or median + k*MAD of the BEV gradient, whichever is larger
    hough_thresh=18, min_len_m=0.45, max_gap_m=0.16,
    max_dir=1.25,            # rad: ignore segments more than ~70 deg off the heading
    radial_tol=0.12,         # rad: segments pointing along the camera ray are 3D objects smeared by the projection
    cluster_dtheta=0.12, cluster_drho=0.10,
    min_width=0.9, max_width=3.6,       # m: plausible lane widths, kept wide on purpose (field unknown)
    pair_dtheta=0.30,
    inner_min=0.10,          # m: a boundary closer than this to the rover origin is not a boundary
    x_max=3.0,               # m: how far ahead the lane is read; offset and heading come from the NEAR field
    assumed_width=0.0,       # m: known lane width (0 = learn it from frames where both boundaries are visible)
    width_ttl=150,           # frames a learned width stays valid
    interior_sd=14.0,        # Lab robust std of the lane interior at which the uniformity score falls to 1/e
    full_len=1.2,            # m of boundary at which a side counts as fully seen
    obstacle_half=0.30,      # m: half width of the image strip hidden behind each LiDAR hit (3D objects smear radially in the BEV)
    width_tol=0.20,          # reject pairs whose width disagrees with the learned width by more than this fraction
    learn_conf=0.7,          # only confident, uniform pairs teach the lane width
    single_min_len=0.9,      # m: boundary length needed to trust a single visible boundary
)


def _wrap_half(a):
    """Wrap an undirected line angle into (-pi/2, pi/2]."""
    a = math.atan2(math.sin(a), math.cos(a))
    if a > math.pi / 2: a -= math.pi
    if a <= -math.pi / 2: a += math.pi
    return a


class LaneEstimator:
    def __init__(self, projector, **params):
        self.p = dict(DEFAULTS); self.p.update(params)
        self.proj = projector
        if not hasattr(projector, 'bev'):
            projector.make_bev(x_max=self.p['x_max'])
        self.width, self.width_age = float(self.p['assumed_width']), 10 ** 9
        k = np.ones((7, 7), np.uint8)
        self._valid = cv2.erode(projector.bev['valid'].astype(np.uint8), k).astype(bool)

    # ---- stage 1: edge map in the bird's-eye view --------------------------------------------------------------
    def obstacle_mask(self, pts):
        """BEV mask of everything a LiDAR hit can occlude or smear: a disc at the hit plus a strip running away from the camera."""
        b = self.proj.bev; res = b['res']; m = np.zeros(self._valid.shape, np.uint8)
        cx, cy = self.proj.cam[0], self.proj.cam[1]
        for x, y in pts:
            a = math.atan2(y - cy, x - cx); far = 6.0
            x2, y2 = cx + far * math.cos(a), cy + far * math.sin(a)
            p1 = (int(round((b['ys'][0] - y) / res)), int(round((b['xs'][0] - x) / res)))
            p2 = (int(round((b['ys'][0] - y2) / res)), int(round((b['xs'][0] - x2) / res)))
            cv2.line(m, p1, p2, 1, max(1, int(2 * self.p['obstacle_half'] / res)))
        return m > 0

    def edges(self, bgr, obstacles=None):
        bev = self.proj.to_bev(bgr)
        b = self.p['blur'] | 1
        lab = cv2.GaussianBlur(cv2.cvtColor(bev, cv2.COLOR_BGR2LAB), (b, b), 1.2).astype(np.float32)
        self._lab = lab
        g2 = np.zeros(lab.shape[:2], np.float32)
        for ch, wgt in zip(range(3), (1.0, 1.5, 1.5)):
            gx = cv2.Sobel(lab[:, :, ch], cv2.CV_32F, 1, 0, ksize=3); gy = cv2.Sobel(lab[:, :, ch], cv2.CV_32F, 0, 1, ksize=3)
            g2 += wgt * wgt * (gx * gx + gy * gy)
        g = np.sqrt(g2); g[~self._valid] = 0
        if obstacles is not None and len(obstacles):
            g[self.obstacle_mask(obstacles)] = 0
        vals = g[self._valid]
        med = float(np.median(vals)); mad = float(np.median(np.abs(vals - med))) + 1e-6
        thr = max(self.p['edge_floor'], med + self.p['edge_k'] * 1.4826 * mad)
        return bev, (g > thr).astype(np.uint8) * 255, thr

    # ---- stage 2: segments in ground coordinates ----------------------------------------------------------------
    def segments(self, edge_img):
        res = self.proj.bev['res']
        lines = cv2.HoughLinesP(edge_img, 1, math.pi / 180, self.p['hough_thresh'],
                                minLineLength=int(self.p['min_len_m'] / res), maxLineGap=int(self.p['max_gap_m'] / res))
        segs = []
        if lines is None:
            return segs
        cam_x, cam_y = self.proj.cam[0], self.proj.cam[1]
        for x1, y1, x2, y2 in lines[:, 0]:
            ax, ay = self.proj.bev_to_ground((x1, y1)); bx, by = self.proj.bev_to_ground((x2, y2))
            length = math.hypot(bx - ax, by - ay)
            th = _wrap_half(math.atan2(by - ay, bx - ax))
            if abs(th) > self.p['max_dir']:
                continue
            mx, my = (ax + bx) / 2.0, (ay + by) / 2.0
            ray = _wrap_half(math.atan2(my - cam_y, mx - cam_x))
            if abs(_wrap_half(th - ray)) < self.p['radial_tol']:
                continue
            segs.append((th, -mx * math.sin(th) + my * math.cos(th), length, mx, my))
        return segs

    # ---- stage 3: merge segments of the same line --------------------------------------------------------------------
    def cluster(self, segs):
        cl = []   # [theta, rho, total_len, [(xm, ym, len), ...]]
        for th, rho, ln, mx, my in sorted(segs, key=lambda s: -s[2]):
            for c in cl:
                if abs(c[0] - th) < self.p['cluster_dtheta'] and abs(c[1] - rho) < self.p['cluster_drho']:
                    w = c[2] + ln
                    c[0] = (c[0] * c[2] + th * ln) / w; c[1] = (c[1] * c[2] + rho * ln) / w; c[2] = w; c[3].append((mx, my, ln))
                    break
            else:
                cl.append([th, rho, ln, [(mx, my, ln)]])
        return cl

    @staticmethod
    def rho_at(c, th):
        """Offset of cluster c as a line of direction th (all its points share the one angle)."""
        w = sum(p[2] for p in c[3])
        return sum((-p[0] * math.sin(th) + p[1] * math.cos(th)) * p[2] for p in c[3]) / w

    def interior_uniformity(self, th, rho_l, rho_r, x_lo, x_hi):
        """1 when the strip between the two lines is one uniform surface, small when a tape or object lies across it."""
        b = self.proj.bev; res = b['res']; inset = 0.10
        if rho_l - rho_r < 2 * inset + 0.3:
            return 1.0
        pts = []
        for x, rho in ((x_lo, rho_l - inset), (x_hi, rho_l - inset), (x_hi, rho_r + inset), (x_lo, rho_r + inset)):
            y = (rho + x * math.sin(th)) / math.cos(th)
            pts.append(((b['ys'][0] - y) / res, (b['xs'][0] - x) / res))
        m = np.zeros(self._valid.shape, np.uint8)
        cv2.fillConvexPoly(m, np.round(np.array(pts)).astype(np.int32), 1)
        m = (m > 0) & self._valid
        if m.sum() < 400:
            return 1.0
        lab = self._lab[m]
        sd = 1.4826 * np.median(np.abs(lab - np.median(lab, axis=0)), axis=0)
        return float(math.exp(-(max(sd[0], 0.7 * (sd[1] + sd[2])) / self.p['interior_sd']) ** 2))

    # ---- stage 4: pick a left/right pair, convert to offset ------------------------------------------------------------
    def pair(self, cl):
        left = [c for c in cl if c[1] > self.p['inner_min']]
        right = [c for c in cl if c[1] < -self.p['inner_min']]
        best, best_s = None, 0.0
        for l in left:
            for r in right:
                dth = abs(l[0] - r[0]); width = l[1] - r[1]
                if dth > self.p['pair_dtheta'] or not (self.p['min_width'] <= width <= self.p['max_width']):
                    continue
                if self.width > 0 and (self.p['assumed_width'] > 0 or self.width_age <= self.p['width_ttl']) and abs(width - self.width) > self.p['width_tol'] * self.width:
                    continue
                th = (l[0] * l[2] + r[0] * r[2]) / (l[2] + r[2])
                rl, rr = self.rho_at(l, th), self.rho_at(r, th)
                xs = [p[0] for p in l[3] + r[3]]
                uni = self.interior_uniformity(th, rl, rr, max(min(xs), 0.8), min(max(xs), self.p['x_max']))
                sc = (min(l[2], r[2]) * math.exp(-(dth / 0.15) ** 2) + 0.25 * max(l[2], r[2])) * uni
                if sc > best_s:
                    best, best_s = (l, r, th, rl, rr, uni), sc
        return best, left, right

    def estimate(self, bgr, obstacles=None):
        """obstacles: optional LiDAR hits [(x, y), ...] in the base frame; the image behind them is ignored."""
        self.width_age += 1
        bev, edge, thr = self.edges(bgr, obstacles)
        cl = self.cluster(self.segments(edge))
        pr, left, right = self.pair(cl)
        out = dict(lat=0.0, hdg=0.0, conf=0.0, width=0.0, n_clusters=len(cl), edge_thr=thr, left=None, right=None, bev=bev, edge=edge)
        if pr is not None:
            l, r, th, rl, rr, uni = pr
            rho_c = (rl + rr) / 2.0
            cov = math.sqrt(min(1.0, l[2] / self.p['full_len']) * min(1.0, r[2] / self.p['full_len']))
            par = math.exp(-(abs(l[0] - r[0]) / 0.12) ** 2)
            out.update(lat=-rho_c, hdg=-th, width=rl - rr, conf=float(min(1.0, (0.15 + 0.85 * cov * par) * uni)), left=l, right=r, uni=uni)
            if self.p['assumed_width'] <= 0 and out['conf'] >= self.p['learn_conf'] and uni >= 0.8:
                self.width, self.width_age = (out['width'] if self.width_age > self.p['width_ttl'] else 0.9 * self.width + 0.1 * out['width']), 0
            return out
        w = self.width if (self.p['assumed_width'] > 0 or self.width_age <= self.p['width_ttl']) else 0.0
        # a single boundary must sit where a boundary of THIS lane can be (within one lane width, roughly aligned with the rover)
        plausible = [c for c in left + right if abs(c[0]) <= 0.5 and 0.1 < abs(c[1]) < max(w - 0.1, 0.1)]
        single = max(plausible, key=lambda c: c[2], default=None)
        if single is not None and single[2] >= self.p['single_min_len'] and w > 0:
            # one boundary visible (the other is occluded or outside the view): place the centre half a lane width away
            # confidence stays below the 0.5 use gate: a temporal check in the node may promote it
            side = 1.0 if single[1] > 0 else -1.0
            rho_c = single[1] - side * w / 2.0
            out.update(lat=-rho_c, hdg=-single[0], width=w, conf=float(0.35 + 0.1 * min(1.0, single[2] / 2.0)),
                       left=single if side > 0 else None, right=single if side < 0 else None)
        elif single is not None:
            out['conf'] = 0.3
        return out
