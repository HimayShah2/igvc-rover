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
    stripe=0,                # OFF by default (2026-12-04 Gazebo S1c U-bends: red clay 1.40 m off vs 0.42 m with it off). 1: first look for THIN stripes (tape of any colour) by local contrast; step edges are the fallback
    stripe_only=0,           # 1: never fall back to step edges (a wide patch / carpet edge is then not a boundary)
    stripe_max_w=0.20,       # m: structuring element of the stripe test; a band wider than this is a patch, not a line
    ridge_floor=24.0,        # minimum Lab (weighted) contrast of a stripe against the ground on both sides
    refine_band=0.08,        # m: edge pixels this close to a Hough line are used to refit it (stripe path)
    ridge_thin=1,            # 1: keep only the ridge line of each stripe (thin, but breaks up on slanted/far tape)
    ridge_k=7.0,             # ... or median + k*MAD of the stripe response, whichever is larger
    stripe_conf=0.4,         # a stripe reading with at least this confidence is taken without trying the step edges
    stripe_min_len_m=0.30,   # m: shortest stripe segment (a stripe is a clean line, so shorter pieces are trustworthy)
    refine=0,                # 1: refit stripe clusters on their pixels (off: hook at the view border tilts the fit)
    hough_thresh=18, min_len_m=0.45, max_gap_m=0.16,
    max_dir=1.25,            # rad: ignore segments more than ~70 deg off the heading
    radial_tol=0.12,         # rad: segments pointing along the camera ray are 3D objects smeared by the projection
    cluster_dtheta=0.12, cluster_drho=0.10,
    min_width=0.9, max_width=3.6,       # m: plausible lane widths, kept wide on purpose (field unknown)
    pair_dtheta=0.30,
    inner_min=0.10,          # m: a boundary closer than this to the rover origin is not a boundary
    x_max=3.0,               # m: how far ahead the lane is read; offset and heading come from the NEAR field
    assumed_width=0.0,       # m: known lane width (0 = learn it from frames where both boundaries are visible)
    width_ttl=150,           # frames CONTRADICTING a learned width (other-width pair, none of this width) before it is dropped
    interior_sd=14.0,        # Lab robust std of the lane interior at which the uniformity score falls to 1/e
    full_len=1.2,            # m of boundary at which a side counts as fully seen
    obstacle_half=0.30,      # m: half width of the image strip hidden behind each LiDAR hit (3D objects smear radially in the BEV)
    width_tol=0.20,          # reject pairs whose width disagrees with the learned width by more than this fraction
    learn_conf=0.7,          # only confident, uniform pairs teach the lane width
    width_n=25, width_min_n=3,   # lane width = median of the last width_n confident pairs, needs width_min_n of them
    single_min_len=0.9,      # m: boundary length needed to trust a single visible boundary
    curved=1,                # stage 5: re-read the boundaries as parabolas through current + remembered pixels
    fit_bands=(0.20, 0.10, 0.06),   # m: pixel-selection bands around the current boundary model, one per refit
    fit_min_px=40,           # pixels needed for a boundary fit
    fit_x_lo=-1.2,           # m: remembered pixels further behind than this are not used
    fit_sigma=1.4,           # m: weight exp(-(x/sigma)^2) -- the read-out is about the rover's own position
    fit_ridge=0.02,          # ridge weight on the curvature term
    fit_rms_max=0.10,        # m: a boundary fit worse than this is not a boundary (a tape's two edges alone give ~0.04)
    circle_iters=250, circle_band=0.06, circle_min_px=60, circle_min_span=0.5,
    circle_min_turn=0.6,     # rad: visible arc angle needed (1.2 m of a R 2.4 tape, 0.5 rad, read as R 0.8-1.2 m: a short piece does not fix the radius)   # RANSAC circle read-out of a lone tape arc (tight bends)
    circle_r_max=4.0,        # m: a larger arc is no tight bend (the parabola read-out handles it)
    curve_gate=0.45,         # m: a memory-backed read-out this far from a confident Hough pair is rejected and the memory dropped
    tight_k=0.35,            # 1/m: outer-boundary curvature from which only the outer boundary is used (R < 2.9 m)
    pair_rms_max=0.075,      # m: both fits must be at least this good to read heading from the PAIR. In a R 1.5 U-turn the inner tape (R 0.62) is no parabola:
                             #     its fit has rms 0.10-0.15 and a slope off by 0.3-0.5, and averaged with the outer one it gave heading +0.3 rad off (S1c uturns 2026-12-05)
    interp_x=0.6,            # m: the fit counts as interpolated at the rover only with pixels behind this x
    prior_min=30,            # remembered pixels needed to use the memory
    cur_max=300, store_max=80,   # pixel budgets per boundary per frame (fit / kept for the memory)
    kappa_max=0.8,           # 1/m: tightest plausible boundary curvature
    bent_c=0.06,             # 1/m: visible boundary piece with |c| above this (R < ~8 m) is curved
    prior_tol=0.08,          # m: remembered pixels further than this (median) from the current fit are stale: dropped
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
        self._width_contra = False
        self.width_obs = []            # recent confident pair widths; the lane width is their MEDIAN (one bad pair must not set it)
        k = np.ones((7, 7), np.uint8)
        self._valid = cv2.erode(projector.bev['valid'].astype(np.uint8), k).astype(bool)
        self._valid_stripe = cv2.erode(self._valid.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)   # the view border bends a stripe response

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

    def stripe_edges(self, obstacles=None):
        """Centre lines of THIN stripes (tape of any colour) from the Lab image of the last edges() call.
        Per Lab channel a white and a black top-hat with a structuring element wider than the tape keeps only what is narrower
        than `stripe_max_w` and brighter OR darker (or more/less red-green, blue-yellow) than BOTH sides: a wide carpet, a mat or a
        shadow has no response in its interior and its border is a one-sided step, which a top-hat does not pass. The response is
        thinned to its ridge across the stripe so the Hough lines run along the tape centre (no inner/outer edge pair to merge)."""
        res = self.proj.bev['res']
        k = max(5, int(round(self.p['stripe_max_w'] / res)) | 1)
        se = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
        r2 = np.zeros(self._lab.shape[:2], np.float32)
        for ch, wgt in zip(range(3), (1.0, 1.5, 1.5)):
            c = self._lab[:, :, ch].copy()
            th = cv2.morphologyEx(c, cv2.MORPH_TOPHAT, se); bh = cv2.morphologyEx(c, cv2.MORPH_BLACKHAT, se)
            r2 += wgt * wgt * np.maximum(th, bh) ** 2
        r = np.sqrt(r2)
        r[~self._valid_stripe] = 0
        if obstacles is not None and len(obstacles):
            r[self.obstacle_mask(obstacles)] = 0
        vals = r[self._valid_stripe]
        med = float(np.median(vals)); mad = float(np.median(np.abs(vals - med))) + 1e-6
        thr = max(self.p['ridge_floor'], med + self.p['ridge_k'] * 1.4826 * mad)
        keep = r > thr
        if self.p['ridge_thin']:
            keep &= r >= cv2.dilate(r, np.ones((1, 5), np.uint8))       # local maximum across a (near-vertical) stripe
        return keep.astype(np.uint8) * 255, thr

    # ---- stage 2: segments in ground coordinates ----------------------------------------------------------------
    def segments(self, edge_img, min_len_m=None):
        res = self.proj.bev['res']; min_len_m = self.p['min_len_m'] if min_len_m is None else min_len_m
        lines = cv2.HoughLinesP(edge_img, 1, math.pi / 180, self.p['hough_thresh'],
                                minLineLength=int(min_len_m / res), maxLineGap=int(self.p['max_gap_m'] / res))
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
                th = (l[0] * l[2] + r[0] * r[2]) / (l[2] + r[2])
                rl, rr = self.rho_at(l, th), self.rho_at(r, th)
                # the width test uses the width this pair would REPORT (rl - rr at the common heading), not the raw cluster offsets:
                # those differ by up to ~0.2 m and let a 1.23 m pair pass a 1.76 m lane check
                if self.width > 0 and (self.p['assumed_width'] > 0 or self.width_age <= self.p['width_ttl']) and abs((rl - rr) - self.width) > self.p['width_tol'] * self.width:
                    self._width_contra = True
                    continue
                xs = [p[0] for p in l[3] + r[3]]
                uni = self.interior_uniformity(th, rl, rr, max(min(xs), 0.8), min(max(xs), self.p['x_max']))
                sc = (min(l[2], r[2]) * math.exp(-(dth / 0.15) ** 2) + 0.25 * max(l[2], r[2])) * uni
                if sc > best_s:
                    best, best_s = (l, r, th, rl, rr, uni), sc
        return best, left, right

    # ---- stage 5: curved read-out with a boundary memory -----------------------------------------------------------------
    # The camera sees the ground only from ~0.85 m to x_max ahead, through a narrow near field. Offset and heading AT THE ROVER
    # read from straight Hough lines are biased on curves (~x_mid^2 * kappa / 2 and ~x_mid * kappa: 0.2 m / 0.5 rad at R = 3 m),
    # and a parabola fitted to the visible pixels only must be extrapolated back to x = 0, which is ill-conditioned. With a
    # `prior` -- boundary pixels from earlier frames, moved into the current base frame by the caller using odometry -- the
    # boundary is known beside and just behind the rover too, so a parabola through prior + current pixels is INTERPOLATED at x = 0.
    def _edge_points(self, edge):
        r, c = np.nonzero(edge)
        b = self.proj.bev
        return b['xs'][0] - r * b['res'], b['ys'][0] - c * b['res']

    def _wfit(self, x, y, ridge, flat=False):
        """Weighted parabola y = a + b x + c x^2, weights favouring the rover's neighbourhood (flat: uniform); ridge on c.
        -> (a, b, c, rms)"""
        w = np.ones_like(x) if flat else np.exp(-(x / self.p['fit_sigma']) ** 2)
        A = np.stack([np.ones_like(x), x, x * x], axis=1) * w[:, None]
        lam = ridge * float(w.sum())
        sol = np.linalg.solve(A.T @ A + np.diag([1e-9, 1e-9, lam]), A.T @ (y * w))
        a, b, c = (float(v) for v in sol)
        kmax = self.p['kappa_max'] / 2.0
        if abs(c) > kmax:
            c = math.copysign(kmax, c)
            A2 = A[:, :2]; a, b = (float(v) for v in np.linalg.lstsq(A2, (y - c * x * x) * w, rcond=None)[0])
        res = y - (a + b * x + c * x * x)
        return a, b, c, float(np.sqrt(np.average(res * res, weights=w)))

    def _fit_current(self, ex, ey, a, b, c):
        """Boundary pixels of THIS frame near the model y = a + b x + c x^2, refitted band by band (visible range only, where a
        parabola is well conditioned). -> (a, b, c, rms, sel mask) or None."""
        sel = None
        for band in self.p['fit_bands']:
            sel = np.abs(ey - (a + b * ex + c * ex * ex)) < band
            if sel.sum() < self.p['fit_min_px']:
                return None
            x, y = ex[sel], ey[sel]
            if float(x.max() - x.min()) > 0.8:
                a, b, c, rms = self._wfit(x, y, self.p['fit_ridge'], flat=True)
            else:
                sol = np.linalg.lstsq(np.stack([np.ones_like(x), x], axis=1), y, rcond=None)[0]
                a, b, c = float(sol[0]), float(sol[1]), 0.0
                rms = float(np.sqrt(np.mean((y - a - b * x) ** 2)))
        return a, b, c, rms, sel

    def fit_side(self, cur, prior, line):
        """One boundary. cur: (ex, ey) current edge pixels; prior: (N, 2) remembered base-frame points or None; line: (th, rho)
        from Hough or None. Returns dict(a, b, c, rms, interp, bent, n_cur, sel, prior_bad) or None.

        1. the boundary is fitted on the CURRENT pixels alone (model seed: the Hough line, else the memory);
        2. the memory is used only if it agrees with that fit where they overlap (a polluted memory is dropped, prior_bad);
        3. current + remembered pixels are fitted together; with remembered pixels beside the rover the read-out at x = 0 is
           an interpolation (interp=True), otherwise only a straight read-out of the visible piece is honest."""
        ex, ey = cur
        P = None
        if prior is not None and len(prior):
            P = prior[(prior[:, 0] > self.p['fit_x_lo']) & (prior[:, 0] < self.p['x_max'])]
            if len(P) < self.p['prior_min']:
                P = None
        if line is not None:
            seed = (line[1] / math.cos(line[0]), math.tan(line[0]), 0.0)
        elif P is not None:
            seed = self._wfit(P[:, 0], P[:, 1], self.p['fit_ridge'])[:3]
        else:
            return None
        fc = self._fit_current(ex, ey, *seed)
        if fc is None:
            return None
        a, b, c, rms, sel = fc
        xs_c, ys_c = ex[sel], ey[sel]
        bent = abs(c) > self.p['bent_c'] and float(xs_c.max() - xs_c.min()) > 0.8
        prior_bad = False
        if P is not None:
            # agreement where memory and view overlap, judged on the NEAR end of the view against a local line through the
            # current pixels there (a parabola over the whole view cannot follow an S-bend, a local line can)
            x0 = float(xs_c.min()); win = (xs_c < x0 + 0.6)
            ov = P[(P[:, 0] > x0) & (P[:, 0] < x0 + 0.6)]
            if win.sum() >= 15 and len(ov) >= 10:
                la, lb = np.polyfit(xs_c[win], ys_c[win], 1)[::-1]
                if float(np.median(np.abs(ov[:, 1] - (la + lb * ov[:, 0])))) > self.p['prior_tol']:
                    P, prior_bad = None, True
        interp = P is not None and int((P[:, 0] < self.p['interp_x']).sum()) >= self.p['prior_min'] // 2
        if interp:
            k = np.linspace(0, len(xs_c) - 1, min(len(xs_c), self.p['cur_max'])).astype(int)
            a, b, c, rms = self._wfit(np.concatenate([xs_c[k], P[:, 0]]), np.concatenate([ys_c[k], P[:, 1]]), self.p['fit_ridge'])
        else:
            sol = np.linalg.lstsq(np.stack([np.ones_like(xs_c), xs_c], axis=1), ys_c, rcond=None)[0]
            a, b, c = float(sol[0]), float(sol[1]), 0.0
        store = np.stack([xs_c, ys_c], axis=1)
        return dict(a=a, b=b, c=c, rms=rms, interp=interp, bent=bent, n_cur=int(sel.sum()), prior_bad=prior_bad,
                    sel=store[::max(1, len(store) // self.p['store_max'] + 1)])

    def estimate(self, bgr, obstacles=None, prior=None):
        """obstacles: optional LiDAR hits [(x, y), ...] in the base frame; the image behind them is ignored.
        prior: optional {'L': (N, 2), 'R': (N, 2)} boundary points from earlier frames in the CURRENT base frame (see stage 5).
        The result carries 'sel' = {'L': pts, 'R': pts}: current-frame boundary pixels the caller may keep as the next prior."""
        # the learned width ages only on frames that CONTRADICT it (a tape pair of another width and no pair of this width). A
        # frame without a lane is no evidence: aging on every frame let a 15 s dropout in a U-bend forget 1.75 m, and the
        # estimator then learned the 1.2 m gap between two serpentine rows as the lane (S1c uturns 2026-12-05)
        self._width_contra = False
        o = self._estimate(bgr, obstacles, prior)
        if self._width_contra and not o['pair']:
            self.width_age += 1
        return o

    def _estimate(self, bgr, obstacles, prior):
        bev, edge, thr = self.edges(bgr, obstacles)
        if not self.p['stripe']:
            return self._read(bev, edge, thr, prior)
        sedge, sthr = self.stripe_edges(obstacles)
        o = self._read(bev, sedge, sthr, prior, refine=bool(self.p['refine']), min_len_m=self.p['stripe_min_len_m'])
        o['mode'] = 'stripe'
        if self.p['stripe_only'] or (o['pair'] and o['conf'] >= self.p['stripe_conf']):
            return o
        o2 = self._read(bev, edge, thr, prior)
        o2['mode'] = 'step'
        return o2 if o2['conf'] > o['conf'] else o

    def refine(self, cl, edge):
        """Least-squares refit of each Hough cluster on the edge pixels that lie on it (a Hough line of a 1.5 m stripe wanders by a
        few hundredths of a radian, which moves its offset by several cm), then merge clusters that now coincide."""
        ex, ey = self._edge_points(edge)
        if not len(ex):
            return cl
        segs = []
        for th, rho, ln, pts in cl:
            sel = np.abs(-ex * math.sin(th) + ey * math.cos(th) - rho) < self.p['refine_band']
            if sel.sum() >= 12 and float(ex[sel].max() - ex[sel].min()) > 0.3:
                x, y = ex[sel], ey[sel]
                vx, vy, x0, y0 = (float(v) for v in cv2.fitLine(np.stack([x, y], 1).astype(np.float32), cv2.DIST_HUBER, 0, 0.01, 0.01).ravel())
                if abs(vx) < 1e-6:
                    segs.append((th, rho, ln, sum(q[0] * q[2] for q in pts) / ln, sum(q[1] * q[2] for q in pts) / ln))
                    continue
                if vx < 0: vx, vy = -vx, -vy
                b = vy / vx; a = y0 - b * x0
                th2 = math.atan(b)
                if abs(th2 - th) < 0.15:
                    xm = float(x.mean()); ym = a + b * xm
                    segs.append((th2, -xm * math.sin(th2) + ym * math.cos(th2), ln, xm, ym))
                    continue
            segs.append((th, rho, ln, sum(q[0] * q[2] for q in pts) / ln, sum(q[1] * q[2] for q in pts) / ln))
        return self.cluster(segs)

    def _read(self, bev, edge, thr, prior, refine=False, min_len_m=None):
        cl = self.cluster(self.segments(edge, min_len_m))
        if refine:
            cl = self.refine(cl, edge)
        pr, left, right = self.pair(cl)
        out = dict(lat=0.0, hdg=0.0, conf=0.0, width=0.0, kappa=0.0, n_clusters=len(cl), edge_thr=thr, left=None, right=None,
                   bev=bev, edge=edge, sel={}, pair=False)
        w = self.width if (self.p['assumed_width'] > 0 or self.width_age <= self.p['width_ttl']) else 0.0
        lines = {'L': None, 'R': None}
        if pr is not None:
            l, r, th, rl, rr, uni = pr
            rho_c = (rl + rr) / 2.0
            cov = math.sqrt(min(1.0, l[2] / self.p['full_len']) * min(1.0, r[2] / self.p['full_len']))
            par = math.exp(-(abs(l[0] - r[0]) / 0.12) ** 2)
            out.update(lat=-rho_c, hdg=-th, width=rl - rr, conf=float(min(1.0, (0.15 + 0.85 * cov * par) * uni)), left=l, right=r, uni=uni,
                       pair=True)
            lines = {'L': (th, rl), 'R': (th, rr)}
            if self.p['assumed_width'] <= 0 and out['conf'] >= self.p['learn_conf'] and uni >= 0.8:
                if self.width_age > self.p['width_ttl']:
                    self.width_obs = []
                self.width_obs = (self.width_obs + [out['width']])[-self.p['width_n']:]
                self.width_age = 0
                # a width is only claimed after a few agreeing pairs; until then no single-boundary read-out is made
                self.width = float(np.median(self.width_obs)) if len(self.width_obs) >= self.p['width_min_n'] else 0.0
                w = self.width
        else:
            # a single boundary must sit where a boundary of THIS lane can be (within one lane width, roughly aligned with the rover)
            plausible = [c for c in left + right if abs(c[0]) <= 0.5 and 0.1 < abs(c[1]) < max(w - 0.1, 0.1)]
            single = max(plausible, key=lambda c: c[2], default=None)
            if single is not None and single[2] >= self.p['single_min_len'] and w > 0:
                # one boundary visible (the other is occluded or outside the view): place the centre half a lane width away
                # confidence stays below the 0.5 use gate: a temporal check in the node may promote it
                side = 1.0 if single[1] > 0 else -1.0
                out.update(lat=-(single[1] - side * w / 2.0), hdg=-single[0], width=w, conf=float(0.35 + 0.1 * min(1.0, single[2] / 2.0)),
                           left=single if side > 0 else None, right=single if side < 0 else None)
                lines['L' if side > 0 else 'R'] = (single[0], single[1])
            elif single is not None:
                out['conf'] = 0.3
        if self.p['curved']:
            self._curved(out, edge, lines, prior or {}, w)
        return out

    def _circle_read(self, cur, w):
        """The lane in a tight bend, from ONE tape arc in the current frame. The tape is a circle of radius r (inner R_c - w/2, outer
        R_c + w/2); the rover at the origin lies INSIDE it (d < r) when the arc is the outer tape and outside it when it is the inner
        one. With the lane width w the centre line is the concentric circle of radius r -/+ w/2, so lateral offset, heading and
        curvature follow without any parabola (which cannot follow an arc that has turned 50-80 deg away from the rover's heading
        within the 2.4 m view) and without a memory. -> dict(lat, hdg, kappa, sel, n) or None."""
        ex, ey = cur
        if len(ex) < self.p['circle_min_px']:
            return None
        rng = np.random.default_rng(1)
        best, best_n, best_inl = None, 0, None
        for _ in range(self.p['circle_iters']):
            i = rng.integers(0, len(ex), 3)
            (x1, y1), (x2, y2), (x3, y3) = [(ex[k], ey[k]) for k in i]
            d = 2.0 * (x1 * (y2 - y3) + x2 * (y3 - y1) + x3 * (y1 - y2))
            if abs(d) < 1e-6:
                continue
            xc = ((x1 * x1 + y1 * y1) * (y2 - y3) + (x2 * x2 + y2 * y2) * (y3 - y1) + (x3 * x3 + y3 * y3) * (y1 - y2)) / d
            yc = ((x1 * x1 + y1 * y1) * (x3 - x2) + (x2 * x2 + y2 * y2) * (x1 - x3) + (x3 * x3 + y3 * y3) * (x2 - x1)) / d
            r = math.hypot(x1 - xc, y1 - yc)
            if not (0.4 <= r <= self.p['circle_r_max']):
                continue
            inl = np.abs(np.hypot(ex - xc, ey - yc) - r) < self.p['circle_band']
            n = int(inl.sum())
            if n > best_n:
                best, best_n, best_inl = (xc, yc, r), n, inl
        if best is None or best_n < self.p['circle_min_px']:
            return None
        x, y = ex[best_inl], ey[best_inl]
        A = np.stack([2 * x, 2 * y, np.ones_like(x)], axis=1)
        sol = np.linalg.lstsq(A, x * x + y * y, rcond=None)[0]
        xc, yc = float(sol[0]), float(sol[1]); r = math.sqrt(max(float(sol[2]) + xc * xc + yc * yc, 0.0))
        res = np.hypot(x - xc, y - yc) - r
        span = float(np.ptp(np.unwrap(np.arctan2(y - yc, x - xc)))) * r          # arc length of the visible piece
        if not (0.4 <= r <= self.p['circle_r_max']) or float(np.sqrt(np.mean(res * res))) > 0.045 or span < self.p['circle_min_span'] or span / r < self.p['circle_min_turn']:
            return None
        d = math.hypot(xc, yc)
        rc = r - w / 2.0 if d < r else r + w / 2.0
        if rc < 0.9 or abs(yc) < 0.05:
            return None
        left = yc > 0.0                                    # centre of the turn on the rover's left: a left turn
        lat = (rc - d) if left else -(rc - d)
        hdg = math.atan2(xc, yc) if left else -math.atan2(xc, -yc)
        if abs(lat) > 1.2 or abs(hdg) > 0.9:       # a rover that is in its lane does not point 50 deg off it: a wrong circle (two tapes, a neighbouring row)
            return None
        store = np.stack([x, y], axis=1)
        return dict(lat=lat, hdg=hdg, kappa=(1.0 if left else -1.0) / rc, n=best_n, rms=float(np.sqrt(np.mean(res * res))),
                    sel=store[::max(1, len(store) // self.p['store_max'] + 1)], side='L' if (yc > 0) == (d > r) else 'R')

    def _curved(self, out, edge, lines, prior, w):
        self._curved_core(out, edge, lines, prior, w)
        width = out['width'] if out['pair'] else w
        if out['conf'] < 0.35 and width > 0:
            c = self._circle_read(self._edge_points(edge), width)
            if c is not None:
                out.update(lat=c['lat'], hdg=c['hdg'], kappa=c['kappa'], conf=0.4, curved=True, circle=True, width=width)
                out['sel'] = {c['side']: c['sel']}

    def _curved_core(self, out, edge, lines, prior, w):
        cur = self._edge_points(edge)
        good = {sd: self.fit_side(cur, prior.get(sd), lines[sd]) for sd in ('L', 'R')}
        out['stale'] = [sd for sd, f in good.items() if f is not None and f['prior_bad']]
        good = {sd: f for sd, f in good.items() if f is not None and f['rms'] < self.p['fit_rms_max']}
        if out['conf'] >= 0.35:
            out['sel'] = {sd: f['sel'] for sd, f in good.items()}   # seeds the memory even before a read-out at the rover is possible
        fits = {sd: f for sd, f in good.items() if f['interp']}
        if len(fits) == 2:
            # a tight bend: the OUTER boundary (the one on the far side of the turn) has the larger radius, the inner one (R 0.62 m in a
            # R 1.5 U-turn) is no parabola and its slope is off by 0.5-0.8. Read the lane from the outer boundary alone.
            outer = 'R' if fits['L']['c'] + fits['R']['c'] > 0.0 else 'L'
            co = fits[outer]['c'] * (1.0 if outer == 'R' else -1.0)
            if 2.0 * co >= self.p['tight_k']:
                fits = {outer: fits[outer]}
            elif max(f['rms'] for f in fits.values()) > self.p['pair_rms_max']:
                best = min(fits, key=lambda sd: fits[sd]['rms'])      # one boundary fits badly: read the lane from the good one alone
                fits = {best: fits[best]}
        if not fits and any(f['bent'] for f in good.values()):
            out['conf'] = min(out['conf'], 0.45)          # visibly curved lane but nothing near the rover: the straight read-out is biased
        width = out['width'] if out['pair'] else w
        if 'L' in fits and 'R' in fits:
            fl, fr = fits['L'], fits['R']
            t = math.atan((fl['b'] + fr['b']) / 2.0); ct = math.cos(t)
            w2 = (fl['a'] - fr['a']) * ct
            ok_w = (abs(w2 - width) <= self.p['width_tol'] * width) if width > 0 else (self.p['min_width'] <= w2 <= self.p['max_width'])
            if ok_w and out['pair'] and out['conf'] >= 0.5 and abs(-(fl['a'] + fr['a']) / 2.0 * ct - out['lat']) > self.p['curve_gate']:
                out['stale'] = ['L', 'R']                  # the memory fit puts the lane far from a confident Hough pair: the memory is polluted
                out['sel'] = {}
                return
            if ok_w:
                out.update(lat=-(fl['a'] + fr['a']) / 2.0 * ct, hdg=-t, kappa=(fl['c'] + fr['c']) * ct ** 3, curved=True)
                if not out['pair'] and (fl['n_cur'] + fr['n_cur']) >= self.p['fit_min_px'] and width > 0:
                    out.update(conf=max(out['conf'], 0.6), pair=True)      # both boundaries, current + remembered, at the known width
                out['sel'] = {'L': fl['sel'], 'R': fr['sel']}
                return
            out['sel'] = {}
            fits = {}
        if len(fits) == 1 and width > 0:
            sd, f = next(iter(fits.items())); side = 1.0 if sd == 'L' else -1.0
            if lines[sd] is None and lines['L' if sd == 'R' else 'R'] is not None:
                return                                     # the frame saw the OTHER boundary: do not contradict it
            t = math.atan(f['b']); ct = math.cos(t)
            k = 2.0 * f['c'] * ct ** 3
            den = 1.0 + side * k * width / 2.0                # centre line is w/2 inside/outside the boundary: kappa_c = k / (1 + side k w/2)
            out.update(lat=-(f['a'] * ct - side * width / 2.0), hdg=-t, kappa=k / den if den > 0.3 else k, curved=True)
            if out['conf'] < 0.35 and f['n_cur'] >= self.p['fit_min_px']:
                out['conf'] = 0.4                           # seen through the memory only: below the use gate, the tracker may promote it
            out['sel'] = {sd: f['sel']}


class BoundaryMemory:
    """Boundary pixels of recent frames kept in the WORLD frame (moved with odometry), handed back to LaneEstimator.estimate
    as `prior` in the current base frame. Only the stretch from `keep_behind` m behind the rover to the view ahead is kept,
    so pose drift over that short distance is all that matters."""

    def __init__(self, keep_behind=1.5, max_pts=1500, jump=1.0):
        self.keep_behind, self.max_pts, self.jump = keep_behind, max_pts, jump
        self.pts = {'L': np.zeros((0, 2)), 'R': np.zeros((0, 2))}
        self.last = None

    @staticmethod
    def _to_base(P, pose):
        c, s = math.cos(pose[2]), math.sin(pose[2]); dx, dy = P[:, 0] - pose[0], P[:, 1] - pose[1]
        return np.stack([dx * c + dy * s, -dx * s + dy * c], axis=1)

    def clear(self, sides=('L', 'R')):
        for k in sides:
            self.pts[k] = np.zeros((0, 2))

    def prior(self, pose):
        if pose is None:
            return {}
        if self.last is not None and math.hypot(pose[0] - self.last[0], pose[1] - self.last[1]) > self.jump:
            self.clear()                                  # teleport / re-localisation: the remembered pixels are meaningless now
        return {k: self._to_base(v, pose) for k, v in self.pts.items() if len(v)}

    def add(self, sel, pose):
        if pose is None:
            return
        self.last = pose
        c, s = math.cos(pose[2]), math.sin(pose[2])
        for k in ('L', 'R'):
            P = self.pts[k]
            if k in sel and len(sel[k]):
                B = np.asarray(sel[k], dtype=float)
                W = np.stack([pose[0] + B[:, 0] * c - B[:, 1] * s, pose[1] + B[:, 0] * s + B[:, 1] * c], axis=1)
                P = np.concatenate([P, W])
            if len(P):
                Bp = self._to_base(P, pose)
                P = P[(Bp[:, 0] > -self.keep_behind) & (Bp[:, 0] < 4.0) & (np.abs(Bp[:, 1]) < 3.5)][-self.max_pts:]
            self.pts[k] = P
