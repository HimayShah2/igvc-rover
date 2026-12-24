"""Colour-agnostic payload detector (pure numpy/cv2, no ROS).

The payload is found by SHAPE and SIZE, never by its colour (lane tape can be red, the payload can be any colour).

Pipeline (CPU only, vectorised):
 1. Ground model. The image is cut into horizontal strips. In each strip the dominant colours that spread over the image width
    (grass, carpet, concrete, sky) form a palette. A pixel is "not ground" when it is far from every palette colour of its strip.
    A thin tape or a small object never reaches the share / width coverage a palette colour needs.
 2. Connected components of "not ground" (the predicted arm polygons are removed first).
 3. Each component is read as a STACK: payload on a pedestal. The lowest row is the foot on the ground (z = 0), which fixes the
    range X very well (the camera is high above the ground). The image row of the pedestal top (z = payload_base_z_m) at that
    range cuts the component in two: the payload part above, the pedestal part below. base_z <= 0.02 m: no pedestal, the whole
    component is the payload.
 4. Geometry tests on the payload part: metric width and height from the range, aspect ratio, fill (solidity), constant width
    from top to bottom (rejects the trapezoid of a long lane tape and the taper of a cone), a narrow pedestal (rejects barrels,
    cones and crates, which are wide at the foot), no truncation by the image border.
 5. Candidates are scored by closeness to the nominal payload size and shape, and returned sorted, best first.
    Colour is an optional weak prior (colour_hue_ranges + colour_weight), off by default.

LIMITS: the pedestal height payload_base_z_m is an assumption (sim: 0.33 m). A payload that is the same colour as the ground AND its
pedestal cannot be seen. A payload and its pedestal of one colour still work (the cut row comes from geometry, not from colour).
"""
import math
from dataclasses import dataclass, field

import numpy as np

try:
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None


@dataclass
class CameraModel:
    """Working-image camera (fx already scaled when the image is shrunk). Frame: base_link axes (x forward, y left, z up)."""
    fx: float
    img_w: int
    img_h: int
    pitch: float = 0.0           # rad, optical axis points this far BELOW horizontal
    cam_z: float = 0.40          # camera height above the ground, m
    cam_x: float = 0.24          # camera ahead of base_link, m
    cam_y: float = 0.0           # camera LEFT of base_link, m (robot_geometry.yaml camera_y; the URDF mounts it there)
    cam_yaw: float = 0.0         # camera yaw in base_link, rad (+ = turned left)
    arm_base_x: float = 0.0      # arm_base_link in base_link, m
    arm_base_z: float = 0.0


@dataclass
class PayloadParams:
    radius_m: float = 0.035
    height_m: float = 0.12
    base_z_m: float = 0.33                     # height of the surface the payload stands on (pedestal top)
    w_range_m: tuple = (0.03, 0.14)            # plausible payload width, metres
    h_range_m: tuple = (0.05, 0.25)            # plausible payload height, metres
    aspect_range: tuple = (0.7, 3.5)           # height / width of an upright payload (cylinders ~1.7, boxes 0.7 and up)
    ped_max_w_m: float = 0.18                  # widest allowed support under the payload
    x_range_m: tuple = (0.25, 6.0)             # forward range window
    min_area_px: float = 100.0                 # fg pixels of the payload part, working-image px^2
    min_part_px: int = 4                       # smallest payload part height, px
    ground_thr: float = 16.0                   # Lab distance (L weighted 0.7) that makes a pixel "not ground"
    palette_share: float = 0.04                # a palette colour covers at least this share of its strip ...
    palette_cover: float = 0.40                # ... and occurs in at least this share of the image columns
    min_score: float = 0.30
    hue_ranges: tuple = ()                     # OPTIONAL colour prior (OpenCV H 0..179 pairs); empty = none
    hue_min_sat: int = 90
    colour_weight: float = 0.0                 # 0 = colour ignored (default)
    tol_taper: tuple = (0.6, 1.7)              # allowed ratio of top-third to bottom-third width of the payload part
    min_fill: float = 0.70
    tape_width_m: float = 0.05                 # ASSUMED width of a ground marking (tape, painted line); 0 = no thin-line removal


def _ang_row(cam, v):
    return cam.pitch + math.atan((v - cam.img_h / 2.0) / cam.fx)


def foot_range(cam, v_row):
    """Forward distance (m, base_link axes, from the camera) of a ground point seen at image row v_row; None above the horizon."""
    ang = _ang_row(cam, v_row)
    if ang < 0.02:
        return None
    return cam.cam_z / math.tan(ang)


def row_at(cam, fwd_m, drop_m):
    """Image row of a point fwd_m ahead of the camera and drop_m below it."""
    return cam.img_h / 2.0 + cam.fx * math.tan(math.atan2(drop_m, fwd_m) - cam.pitch)


# ----------------------------------------------------------------------------------------------------------------------
# ground model
# ----------------------------------------------------------------------------------------------------------------------
# The rover's own body, the arm and objects on the deck can hide most of a strip, so the ground no longer reaches the share / column cover of the
# full strip. Its share is then counted over the visible pixels (never over less than MIN_VISIBLE of the strip). A colour that passes only because
# part is hidden must span HIDDEN_COVER of the visible columns: ground does, one pedestal or box in the visible gap does not.
MIN_VISIBLE = 0.35
HIDDEN_COVER = 0.6


def _strip_palette(lab_small, share, cover, valid=None):
    """Dominant colours of one strip (Lab, uint8 image): list of float32 [L, a, b] centres. A colour counts when it covers
    `share` of the strip and appears in `cover` of the columns.
    valid: bool mask of the pixels not hidden by the own body (None = all), see MIN_VISIBLE."""
    h, w = lab_small.shape[:2]
    n = h * w
    if n == 0:
        return []
    q = lab_small >> 4
    idx = ((q[..., 0].astype(np.int32) << 4) + q[..., 1]) * 16 + q[..., 2]
    flat = idx.ravel()
    n_vis, w_vis = n, w
    if valid is not None:
        flat = flat[valid.ravel()]
        n_vis = max(int(valid.sum()), int(MIN_VISIBLE * n))
        w_vis = max(int(valid.any(axis=0).sum()), int(MIN_VISIBLE * w))
    cnt = np.bincount(flat, minlength=4096)
    out = []
    for b in np.argsort(cnt)[::-1]:
        if cnt[b] < share * n_vis:
            break
        m = idx == b
        if valid is not None:
            m &= valid
        cols = m.any(axis=0).sum()
        if cnt[b] >= share * n and cols >= cover * w:        # passes on the full strip
            out.append(lab_small[m].mean(axis=0).astype(np.float32))
        elif valid is not None and cols >= max(cover, HIDDEN_COVER) * w_vis:
            out.append(lab_small[m].mean(axis=0).astype(np.float32))
    return out


def not_ground_mask(bgr, prm, rows=None, n_strips=6, hidden=None, cache=None):
    """Boolean mask (rows r0:r1 of the image) of pixels that do not look like ground/background. rows = (r0, r1) or None.
    hidden: full-image bool mask of pixels that show the rover itself (body, arm, objects on the deck); they do not count in the palettes.
    cache: a dict that keeps the Lab conversions of this image for another call."""
    h, w = bgr.shape[:2]
    r0, r1 = (0, h) if rows is None else rows
    k = max(1, w // 160)
    cache = {} if cache is None else cache
    if 'lab' not in cache:
        cache['lab'] = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
        cache['lab_f'] = cv2.GaussianBlur(cache['lab'], (3, 3), 0).astype(np.float32)
    lab = cache['lab']
    small = lab[::k, ::k]
    sh = small.shape[0]
    edges = np.linspace(0, h, n_strips + 1).astype(int)
    fg = np.zeros((r1 - r0, w), dtype=bool)
    sh_all = np.zeros((r1 - r0, w), dtype=np.uint8)
    lab_f = cache['lab_f']
    wl = np.float32(0.7)
    valid = None if hidden is None else ~hidden[::k, ::k]
    last_pal = []
    for i in range(n_strips):
        s0, s1 = edges[i], edges[i + 1]
        a0, a1 = max(s0, r0), min(s1, r1)
        if a1 <= a0:
            continue
        sr = slice(s0 // k, max(s0 // k + 1, -(-s1 // k)))
        pal = _strip_palette(small[sr], prm.palette_share, prm.palette_cover, None if valid is None else valid[sr])
        if valid is not None:
            pal = pal or last_pal            # too little of this strip is visible: keep the ground colours of the strip above
            last_pal = pal
        part = lab_f[a0:a1]
        if not pal:
            fg[a0 - r0:a1 - r0] = True
            continue
        dmin = None
        shadow = np.zeros(part.shape[:2], dtype=bool)
        for c in pal:
            d = (part - c)
            d2 = (d[..., 0] * wl) ** 2 + d[..., 1] ** 2 + d[..., 2] ** 2
            dmin = d2 if dmin is None else np.minimum(dmin, d2)
            # cast shadow: the same hue as a COLOURED ground colour, darker, chroma scaled down by the same factor. A black or grey
            # object has no such chroma (its t is ~0), a red object points the other way: neither is taken for shadow.
            ca, cb = float(c[1]) - 128.0, float(c[2]) - 128.0
            m2 = ca * ca + cb * cb
            if m2 >= 400.0:
                pa, pb = part[..., 1] - 128.0, part[..., 2] - 128.0
                t = (pa * ca + pb * cb) / m2
                resid2 = (pa - t * ca) ** 2 + (pb - t * cb) ** 2
                shadow |= (t > 0.45) & (t < 1.15) & (resid2 < 36.0) & (part[..., 0] < 0.85 * c[0]) & (part[..., 0] > 0.3 * c[0])
        fg[a0 - r0:a1 - r0] = dmin > prm.ground_thr ** 2
        sh_all[a0 - r0:a1 - r0] = shadow
    # the shadow rule can leave a 1-2 row gap where a ground-hued object meets a dark one (blend pixels): close vertical gaps of that size
    fg2 = fg & (sh_all == 0)
    return fg2 | cv2.morphologyEx(fg2.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 1), np.uint8)).astype(bool)


# A ground line that runs across the view is w_t * cam_z * fx / R^2 px thick at range R. A slanted line measures thicker down a column, and blur
# plus the mask's vertical close add a few pixels: hence the slant factor and the fixed margin (margin scales with fx: fx / TAPE_MARGIN_FX px).
TAPE_SLANT = 2.0
TAPE_MARGIN_FX = 150.0


def _ground_line_limit(cam, prm, rows):
    """For each global image row: the longest vertical run (px) ending there that a flat ground marking can make (0 above the horizon)."""
    lim = np.zeros(len(rows), dtype=np.float32)
    for i, v in enumerate(rows):
        R = foot_range(cam, v)
        if R is not None:
            lim[i] = TAPE_SLANT * max(v - row_at(cam, R + prm.tape_width_m, cam.cam_z), 0.0) + cam.fx / TAPE_MARGIN_FX
    return lim


def _drop_ground_lines(fg, cam, prm, y0):
    """Remove thin ground markings from the not-ground mask (whose first row is image row y0): a vertical run no taller than a taped line would
    look at that range is dropped. An upright payload or pedestal makes tall runs and stays. Without this a line behind two objects joins them to
    each other and to the image border, and the whole component is thrown away as cut off."""
    if prm.tape_width_m <= 0.0:
        return fg
    h, w = fg.shape
    d = np.diff(np.pad(fg.astype(np.int8), ((1, 1), (0, 0))), axis=0).T      # (w, h + 1): +1 = run start, -1 = first row after it
    col, start = np.nonzero(d == 1)
    _, end = np.nonzero(d == -1)                                             # same column-major order as the starts
    drop = (end - start) <= _ground_line_limit(cam, prm, np.arange(y0, y0 + h) + 1)[end - 1]
    mark = np.zeros((w, h + 1), dtype=np.int8)
    mark[col[drop], start[drop]] = 1
    mark[col[drop], end[drop]] = -1
    return fg & ~(np.cumsum(mark, axis=1)[:, :h] > 0).T


# ----------------------------------------------------------------------------------------------------------------------
# candidates
# ----------------------------------------------------------------------------------------------------------------------
def _gauss(ratio, sigma):
    return math.exp(-0.5 * (math.log(max(ratio, 1e-6)) / sigma) ** 2)


def _trim_shadow(cam, prm, comp, y, h):
    """Rows of the component down to the foot of the support stem. A cast shadow on the ground is joined to the foot and sweeps sideways and
    towards the camera, so the component's lowest row is lower than the foot (sun in front of the camera: 0.2 m too near at 1.2 m range).
    The stem is a vertical band of constant columns: the foot is the first row below the cut row where the central half of that band is no longer
    filled (the shadow leaves the band; a shadow beside the stem, as seen with the sun behind the camera, never does)."""
    if prm.base_z_m <= 0.02:
        return h
    X = foot_range(cam, y + h)
    if X is None or cam.cam_z - prm.base_z_m <= 0.0:
        return h
    n_part = int(round(row_at(cam, X, cam.cam_z - prm.base_z_m))) - y
    if n_part < prm.min_part_px or h - n_part < 9:
        return h
    ped = comp[n_part:h]
    k = max(3, ped.shape[0] // 4)
    lo = np.array([np.nonzero(r)[0][0] for r in ped[:k] if r.any()])
    hi = np.array([np.nonzero(r)[0][-1] for r in ped[:k] if r.any()])
    if lo.size < 3:
        return h
    c, half = 0.5 * (float(np.median(lo)) + float(np.median(hi))), 0.25 * (float(np.median(hi)) - float(np.median(lo)) + 1.0)
    a, b = int(round(c - half)), int(round(c + half)) + 1
    if b - a < 2:
        return h
    fill = ped[:, a:b].mean(axis=1)
    bad = np.nonzero(fill < 0.6)[0]
    bad = bad[bad >= k]
    return h if bad.size == 0 else n_part + int(bad[0])


def _split_by_width(cam, prm, comp, x, y, w, h):
    """Objects that touch in the image (their pedestals or shadows join) give one component. The payload parts above the pedestal tops stay apart:
    the columns filled on at least half of the payload rows form one run per object. More than one run of a payload-like width (>= 5 px) = split
    the component at the middle of each gap, by width, never by colour. Returns [(comp, x, y, w, h)] cropped to their own rows."""
    one = [(comp, x, y, w, h)]
    if prm.base_z_m <= 0.02 or w < 12:
        return one
    X = foot_range(cam, y + h)
    if X is None or cam.cam_z - prm.base_z_m <= 0.0:
        return one
    n_part = int(round(row_at(cam, X, cam.cam_z - prm.base_z_m))) - y
    if n_part < prm.min_part_px or n_part > h:
        return one
    strong = np.nonzero(comp[:n_part].sum(axis=0) >= 0.5 * n_part)[0]
    if strong.size < 2:
        return one
    runs = [r for r in np.split(strong, np.nonzero(np.diff(strong) > 2)[0] + 1) if len(r) >= 5]
    if len(runs) < 2:
        return one
    cuts = [0] + [int((runs[k][-1] + runs[k + 1][0]) // 2 + 1) for k in range(len(runs) - 1)] + [w]
    out = []
    for k in range(len(runs)):
        sub = comp[:, cuts[k]:cuts[k + 1]]
        rows = np.nonzero(sub.any(axis=1))[0]
        if rows.size == 0:
            continue
        r0, r1 = int(rows[0]), int(rows[-1])
        out.append((sub[r0:r1 + 1], x + cuts[k], y + r0, cuts[k + 1] - cuts[k], r1 - r0 + 1))
    return out or one


def _clipped_range(cam, prm, comp, h, x=None):
    """Forward range (m) of a payload whose support runs off the BOTTOM of the image (payload closer than the nearest visible ground: the
    foot row is the image edge, so the foot gives no range). The payload sits on top of the component: its width (known diameter) gives the depth.
    None when the top rows are not a clean payload-width band."""
    k = min(max(6, h // 8), 30)
    rows = comp[2:2 + k]
    if rows.shape[0] < 4:
        return None
    wd = rows.sum(axis=1)
    if float(np.median(wd)) < 6 or float(wd.max()) > 1.5 * float(np.median(wd)) + 2:
        return None
    depth_c = 2.0 * prm.radius_m * cam.fx / float(np.median(wd))
    if x is not None:          # a pinhole image stretches an upright object away from the centre column: sqrt(1 + (u/fx)^2) times wider
        u = x + float(np.nonzero(rows)[1].mean()) - cam.img_w / 2.0
        depth_c *= math.hypot(1.0, u / cam.fx)
    return max(depth_c - prm.radius_m, 0.0)


def _analyse(cam, prm, comp, x, y, w, h, img_w, img_h, clipped=False, clip_x_max=1.3):
    """Geometry of one component (bool mask over its bounding box). Returns a candidate dict or None.
    clipped: the component runs off the bottom of the image (see _clipped_range): range from the payload width, no shadow trim.
    clip_x_max: farthest range (m) accepted for a clipped component (1.3 at the image bottom; the whole range when the cut is the rover's own body)."""
    h_full = h
    X = None
    if clipped:
        X = _clipped_range(cam, prm, comp, h, x)
        if X is None or X > clip_x_max:
            return None
    else:
        h = _trim_shadow(cam, prm, comp, y, h)
        comp = comp[:h]
    v_foot = y + h
    if not clipped:
        X = foot_range(cam, v_foot)
    if X is None or not (prm.x_range_m[0] <= X <= prm.x_range_m[1]):
        return None
    if prm.base_z_m > 0.02:
        drop = cam.cam_z - prm.base_z_m
        if drop <= 0.0:
            return None
        v_cut = row_at(cam, X, drop)
    else:
        v_cut = float(v_foot)
    v_cut_i = int(round(v_cut))
    n_part = v_cut_i - y                                   # rows of the payload part
    if n_part < prm.min_part_px or v_cut_i > v_foot + 1:
        return None
    n_part = min(n_part, h)
    part = comp[:n_part]
    ped = comp[n_part:]
    # an object that touches the payload in the image (a gate post, a neighbouring object's shadow) widens the component on a few rows only:
    # keep the columns that are filled on at least half of the payload rows (+2 px each side)
    x_lo = 0
    strong = np.nonzero(part.sum(axis=0) >= 0.5 * n_part)[0]
    if strong.size >= 2:
        runs = np.split(strong, np.nonzero(np.diff(strong) > 2)[0] + 1)      # separate vertical objects (a gate post beside the payload) are separate runs
        run = max(runs, key=len)
        x_lo = max(0, int(run[0]) - 2)
        part = part[:, x_lo:int(run[-1]) + 3]
    widths = part.sum(axis=1)
    # --- depth along the optical axis at the pedestal top, metric size of the payload part
    t = (v_cut - img_h / 2.0) / cam.fx
    sp, cp = math.sin(cam.pitch), math.cos(cam.pitch)
    depth = X / max(cp - t * sp, 1e-3)
    depth_c = depth + prm.radius_m
    # width and centre from the middle rows of the part: the lowest rows can still show the pedestal top (cut row error of a pixel
    # or two), the top rows the edge of a rounded cap, and the stowed arm merges at close range
    a, b = int(0.25 * n_part), max(int(0.25 * n_part) + 1, int(0.8 * n_part))
    cols = np.nonzero(part[a:b].any(axis=0))[0]
    if cols.size == 0:
        return None
    w_px = max(1, int(round(float(np.median(widths[a:b])))))
    span = int(cols[-1] - cols[0] + 1)
    cx_px = x + x_lo + 0.5 * (cols[0] + cols[-1])
    w_m = w_px * depth_c / cam.fx
    h_m = n_part * depth_c / cam.fx
    if not (prm.w_range_m[0] <= w_m <= prm.w_range_m[1] and prm.h_range_m[0] <= h_m <= prm.h_range_m[1]):
        return None
    aspect = h_m / max(w_m, 1e-6)
    if not (prm.aspect_range[0] <= aspect <= prm.aspect_range[1]):
        return None
    area = float(part.sum())
    if area < prm.min_area_px:
        return None
    fill = area / float(span * n_part)
    if fill < prm.min_fill:
        return None
    # --- constant width: a lane tape (trapezoid) and a cone (taper) change width from top to bottom, an upright payload does not
    k3 = max(1, n_part // 3)
    top_w, bot_w = float(np.median(widths[:k3])), float(np.median(widths[-k3:]))
    taper = top_w / max(bot_w, 1.0)
    if not (prm.tol_taper[0] <= taper <= prm.tol_taper[1]):
        return None
    # --- the support under the payload: narrow, continuous down to the foot (a barrel, cone or crate is wide at its foot)
    n_ped = ped.shape[0]
    r_axis = prm.radius_m                                   # near side of the support -> axis of the payload
    if n_ped >= 3:
        pw = ped.sum(axis=1)
        ped_w_m = float(np.median(pw)) * X / cam.fx
        if ped_w_m > prm.ped_max_w_m:
            return None
        r_axis = 0.5 * ped_w_m if ped_w_m >= 0.5 * prm.radius_m else prm.radius_m
        if float(np.mean(pw > 0)) < 0.8:
            return None
    # --- score: closeness to the nominal payload
    w_nom, h_nom = 2.0 * prm.radius_m, prm.height_m
    s = (_gauss(w_m / w_nom, 0.45) * _gauss(h_m / h_nom, 0.45) * _gauss(aspect / (h_nom / w_nom), 0.6)) ** (1.0 / 3.0)
    s *= min(1.0, fill / 0.95) * (1.0 - 0.3 * abs(math.log(max(taper, 1e-3))))
    # --- position in arm_base_link (same convention as the HSV pipeline it replaces)
    u = cx_px - img_w / 2.0
    fwd = X + r_axis
    lat_c = -depth * u / cam.fx                              # left of the optical axis, in the camera's horizontal frame
    cy_, sy_ = math.cos(cam.cam_yaw), math.sin(cam.cam_yaw)
    px = cam.cam_x + cy_ * fwd - sy_ * lat_c - cam.arm_base_x  # camera mount (x, y, yaw) in base_link -> arm_base_link (on the centreline)
    lateral = cam.cam_y + sy_ * fwd + cy_ * lat_c
    pz = (prm.base_z_m - cam.arm_base_z) + 0.5 * prm.height_m
    row_m = X * X / (cam.cam_z * cam.fx)                     # range change for a one-row shift of the foot
    return {'score': float(s), 'box': (int(x), int(y), int(w), int(n_part)), 'payload_box': (int(cols[0] + x + x_lo), int(y), w_px, int(n_part)),
            'full_box': (int(x), int(y), int(w), int(h_full)), 'pos': (float(px), float(lateral), float(pz)),
            'w_m': float(w_m), 'h_m': float(h_m), 'depth_m': float(depth_c), 'row_m': float(row_m), 'foot_row': int(v_foot), 'area_px': area,
            'cx_px': float(cx_px), 'fill': float(fill), 'taper': float(taper)}


def _colour_prior(bgr, cand, prm):
    x, y, w, h = cand['payload_box']
    roi = bgr[max(0, y):y + h, max(0, x):x + w]
    if roi.size == 0:
        return 0.0
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    m = np.zeros(hsv.shape[:2], dtype=bool)
    hr = list(prm.hue_ranges)
    for i in range(0, len(hr) - 1, 2):
        m |= (hsv[..., 0] >= hr[i]) & (hsv[..., 0] <= hr[i + 1]) & (hsv[..., 1] >= prm.hue_min_sat)
    return float(m.mean())


def _comp_stats(lab, n):
    out = np.zeros((n, 5), dtype=np.int64)
    for i in range(1, n):
        ys, xs = np.nonzero(lab == i)
        if ys.size:
            out[i] = (xs.min(), ys.min(), xs.max() - xs.min() + 1, ys.max() - ys.min() + 1, ys.size)
    return out


def _merge_fragments(lab, stats, n, prm, max_gap=13):
    """Fragments of ONE object (a band in the ground colour, a dark band in the ground hue: the colour tests cut it in two) are grouped by geometry:
    one component right above another, a gap of at most max_gap rows, and their columns overlap by at least 60 % of the narrower one. The gap is
    filled. Thin components (< 5 rows) never join. Returns the number of labels (labels are kept, merged ones are relabelled)."""
    comps = [(i, *[int(v) for v in stats[i][:4]]) for i in range(1, n) if stats[i][3] >= 5 and stats[i][4] >= prm.min_part_px * 4]
    for a in comps:
        for b in comps:
            ia, xa, ya, wa, ha = a
            ib, xb, yb, wb, hb = b
            if ia == ib or yb < ya or (ib != ia and not (ya + ha - 2 <= yb <= ya + ha + max_gap)):
                continue
            ov = min(xa + wa, xb + wb) - max(xa, xb)
            if ov < 0.6 * min(wa, wb) or wb > 3 * wa:
                continue
            if not (lab == ia).any() or not (lab == ib).any():
                continue
            x0, x1 = max(xa, xb), min(xa + wa, xb + wb)
            gy0, gy1 = ya + ha, yb
            if gy1 > gy0:
                sub = lab[gy0:gy1, x0:x1]
                sub[sub == 0] = ia
            lab[lab == ib] = ia
    return n


def _payload_part_inside(cam, prm, comp, y, h, w, side_touch, margin=3):
    """A component that touches the left / right edge of the search window is normally cut off. A LONG thing joined to the pedestal low down
    (a lane tape or board edge running to the image border behind it) touches the edge too while the payload part itself, the rows above the
    pedestal top, is whole: True when the columns filled on at least half of those rows keep `margin` px from the touched edge(s)."""
    if prm.base_z_m <= 0.02:
        return False
    X = foot_range(cam, y + h)
    if X is None or cam.cam_z - prm.base_z_m <= 0.0:
        return False
    n_part = int(round(row_at(cam, X, cam.cam_z - prm.base_z_m))) - y
    if n_part < prm.min_part_px or n_part > h:
        return False
    strong = np.nonzero(comp[:n_part].sum(axis=0) >= 0.5 * n_part)[0]
    if strong.size < 2:
        return False
    return not ((side_touch[0] and strong[0] < margin) or (side_touch[1] and strong[-1] > w - 1 - margin))


SELF_TOUCH_PX = 3        # a component ends within this many rows above the own-body mask: it continues behind the body


def _touches_self(self_mask, comp, gx, gy):
    """True when at least half of the pixels in the lowest row of the component (bool mask, top-left at global gx, gy) have an own-body
    pixel within SELF_TOUCH_PX rows below them."""
    cols = np.nonzero(comp[-1])[0]
    if cols.size == 0:
        return False
    r = gy + comp.shape[0] - 1
    below = self_mask[r + 1:r + 1 + SELF_TOUCH_PX, gx + cols]
    return float(below.any(axis=0).mean()) >= 0.5


DECK_ROWS = 8            # an object on the deck stands a few cm from the lens: its columns are occupied at the image top AND at mid height
DECK_EDGE_PX = 4


def detect_payloads(bgr, cam, prm, roi=None, exclude_polys=None, self_polys=None, deck_polys=None):
    """3x3 opening first; when that finds nothing, again with 5x5. A lane tape line 3-5 px thick that touches a pedestal foot joins
    the object to the whole ground-line network in one component (S4b 2 objects, second box 1 m ahead: never seen); the larger opening cuts it."""
    out = _detect_payloads(bgr, cam, prm, roi, exclude_polys, 3, self_polys, deck_polys)
    return out or _detect_payloads(bgr, cam, prm, roi, exclude_polys, 5, self_polys, deck_polys)


def _detect_payloads(bgr, cam, prm, roi, exclude_polys, open_px, self_polys=None, deck_polys=None):
    """All payload-like objects in a BGR image, best first (list of dicts, see _analyse; boxes in working-image pixels).
    roi = (x0, y0, x1, y1): only that window is segmented (the ground model still uses the whole image); components that touch the
    window edge are cut off and ignored. exclude_polys: polygons (Nx2, working-image px) to ignore, e.g. the predicted arm.
    self_polys: polygons of the rover's own static body in the image (deck edge, rim walls; arm_view.body_self_polygons). Those pixels are
    removed too, and a component whose lowest rows end at such a polygon (<= SELF_TOUCH_PX above it) is cut off by the body, like one cut
    by the image bottom: range from the payload width, no foot range. None = no own-body input (behaviour unchanged).
    deck_polys: where payloads set down on the own deck may appear (projected, padded boxes). Only the columns inside them that the image shows
    occupied at its top are removed (the padded box a few cm from the lens is far wider than the object), and a candidate that borders those
    columns is cut off by it sideways and dropped."""
    h, w = bgr.shape[:2]
    x0, y0, x1, y1 = (0, 0, w, h) if roi is None else (max(0, roi[0]), max(0, roi[1]), min(w, roi[2]), min(h, roi[3]))
    if x1 - x0 < 8 or y1 - y0 < 8:
        return []
    def poly_mask(polys):
        m = np.zeros((h, w), dtype=np.uint8)
        for pl in polys:                     # one call per polygon: a single fillPoly leaves the overlaps of polygons unfilled
            cv2.fillPoly(m, [np.round(np.asarray(pl)).astype(np.int32)], 255)
        return m > 0

    ex = poly_mask(exclude_polys) if exclude_polys else None
    self_mask = poly_mask(self_polys) if self_polys else None
    deck = poly_mask(deck_polys) if deck_polys else None
    masks = [m for m in (ex, self_mask) if m is not None]
    hidden = np.logical_or.reduce(masks) if masks else None
    deck_cols = np.zeros(w, dtype=bool)
    lab_cache = {}
    if deck is not None:                     # only what the image really shows inside the padded box: columns occupied from the top down
        deck_cols = deck[:DECK_ROWS].any(axis=0)
        for r in (0, h // 2):
            deck_cols = deck_cols & not_ground_mask(bgr, prm, rows=(r, r + DECK_ROWS), hidden=hidden, cache=lab_cache).all(axis=0)
        if deck_cols.any():
            deck_cols = np.convolve(deck_cols, np.ones(2 * DECK_EDGE_PX + 1), 'same') > 0
            masks.append(deck & deck_cols)
            hidden = np.logical_or.reduce(masks)
    fg = not_ground_mask(bgr, prm, rows=(y0, y1), hidden=hidden, cache=lab_cache)[:, x0:x1]
    # a colour step between two ground colours (horizon, carpet edge) leaves a 1-2 px line of mixed colour: opening removes it
    if hidden is not None:
        fg &= ~hidden[y0:y1, x0:x1]
    fg = _drop_ground_lines(fg, cam, prm, y0)
    fg_u8 = cv2.morphologyEx(fg.astype(np.uint8) * 255, cv2.MORPH_OPEN, np.ones((open_px, open_px), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(fg_u8, connectivity=8)
    n = _merge_fragments(lab, stats, n, prm)
    stats = _comp_stats(lab, n)
    out = []
    big = 0.25 * w * h
    for i in range(1, n):
        x, y, bw, bh, area = [int(v) for v in stats[i]]
        if area < prm.min_area_px or area > big:
            continue
        # touching the image border or the search-window edge = cut off, not a whole object
        if y == 0:
            continue
        clipped = y + bh >= y1 - y0
        if clipped and y1 < h:
            continue                         # cut by the search window, not by the image: truly cut off
        comp = lab[y:y + bh, x:x + bw] == i
        body_cut = False
        if not clipped and self_mask is not None:
            body_cut = _touches_self(self_mask, comp, x + x0, y + y0)
            clipped = body_cut
        if (x == 0 or x + bw >= x1 - x0) and (clipped or not _payload_part_inside(cam, prm, comp, y, bh, bw, side_touch=(x == 0, x + bw >= x1 - x0))):
            continue
        for (sc, sx, sy, sw, sh) in ([(comp, x, y, bw, bh)] if clipped and not body_cut else _split_by_width(cam, prm, comp, x, y, bw, bh)):
            if body_cut:                     # a taller thing behind the support may be joined to it: each piece is judged by its own lowest row
                clipped = _touches_self(self_mask, sc, sx + x0, sy + y0)
            c = _analyse(cam, prm, sc, sx + x0, sy + y0, sw, sh, w, h, clipped=clipped, clip_x_max=(prm.x_range_m[1] if body_cut else 1.3))
            if c is None:
                continue
            bx, _, bw_, _ = c['payload_box']
            if deck_cols[max(0, bx - DECK_EDGE_PX):bx + bw_ + DECK_EDGE_PX].any():
                continue
            if prm.colour_weight > 0.0 and prm.hue_ranges:
                c['score'] *= (1.0 - prm.colour_weight) + prm.colour_weight * _colour_prior(bgr, c, prm)
            if c['score'] >= prm.min_score:
                out.append(c)
    out.sort(key=lambda d: -d['score'])
    return out
