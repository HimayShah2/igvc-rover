"""Shape-first OpenCV detectors for STOP signs, speed-limit signs and traffic lights (pure: numpy + cv2, no rclpy).

Every detector runs on every frame and returns a LIST, so a sign in view cannot hide a lamp and two signs of one type are both reported.
No DNN: about 1-2 ms per 640x360 frame on a desktop CPU (tests/test_sign_detect.py times it).

STOP         red region, convex hull close to an octagon (vertex count is a score term, not a hard gate: perspective, blur and
             occlusion move it), solid, with a non-red inner part (the letters). A lit lens inside a housing is never a STOP sign.
SPEED_LIMIT  red ring (hull circle, white centre, red along the rim, no red in the middle); digits by cv2.matchTemplate of the
             normalised inner glyph against 20 / 30 / 50 templates made in code. Best must beat second best by a margin,
             else the generic 'SPEED_LIMIT'.
LIGHT        a bright coloured lens inside a dark housing (vertical or horizontal). The colour comes from the hue; the lit slot
             (top red, middle amber, bottom green) is a cross-check for housings with 3 lenses.
Physical gates: pinhole range from the known real size, and the height of the centre above the ground (camera height + pitch).
"""
import math
from collections import Counter, deque
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class SignConfig:
    # shared red mask / gates
    sign_red_min_val: int = 30            # red mask V floor. The sim STOP face renders at V ~ 52 on some headings
    sign_min_px: int = 14                 # smallest sign width / height (px) that is looked at
    sign_min_dist_m: float = 0.3
    sign_max_dist_m: float = 8.0
    sign_height_min_m: float = 0.05       # height of the sign centre above the ground
    sign_height_max_m: float = 2.2
    sign_range_basis_m: float = 0.35      # size used for the PUBLISHED distance (the state machine gates on it), not for the gate
    # STOP
    stop_size_m: float = 0.45
    stop_min_score: float = 0.55
    stop_min_solidity: float = 0.85
    stop_min_red_fill: float = 0.45
    stop_min_white: float = 0.03
    # speed limit
    speed_size_m: float = 0.35
    ring_min_circularity: float = 0.82
    ring_max_red_fill: float = 0.60
    ring_min_white: float = 0.40
    speed_digit_min_px: int = 36
    speed_digit_min_corr: float = 0.35
    speed_digit_margin: float = 0.04
    # traffic light
    light_min_sat: int = 100
    light_min_val: int = 100
    light_lens_m: float = 0.15
    light_min_lens_px: int = 5
    light_max_dist_m: float = 12.0
    light_height_min_m: float = 0.15
    light_height_max_m: float = 2.5
    light_housing_dark_v: int = 110
    light_housing_dark_frac: float = 0.55
    light_slot_check: bool = True
    light_min_fill: float = 0.55          # share of the lens hull that is lit (a speckled outline of a dim sign face is not a lens)
    light_lens_min_v: int = 120           # median brightness of a lit lens (absolute)
    light_min_contrast: float = 2.0       # lens brightness / housing brightness
    light_max_cross: float = 2.8          # housing thickness across its axis, in lens diameters (a car body or wall is wider)
    # SIGNAL = vertical housing with 3 lamp slots, exactly one lit; the lit SLOT gives the state (top RED, middle AMBER, bottom GREEN).
    # lighting normalisation before detection (only when the frame needs it: under-exposed or washed out). The shape / slot tests decide.
    sign_normalise: bool = True
    norm_target_v: float = 230.0          # 99th percentile of V is lifted to this when it is below norm_min_v
    norm_min_v: float = 150.0
    norm_max_gain: float = 2.5
    norm_target_s: float = 170.0          # 95th percentile of S (pixels with V > 60) is lifted to this when it is below norm_min_s
    norm_min_s: float = 50.0
    norm_max_s_gain: float = 4.0
    norm_wb_ratio: float = 1.25           # gray-world white balance when mean R / mean B exceeds this (warm tungsten / sunset cast; an
                                          # outdoor frame with blue sky is ~0.85, the warm Gazebo world 1.48)
    light_require_3_slots: bool = True    # False = the old rule (1- / 2-lens and horizontal housings accepted, colour from hue)
    light_bright_v: int = 200             # a lens candidate also comes from brightness alone (washed-out daylight: lens saturation ~0)
    light_min_housing_lens: float = 3.0   # housing length >= this many lens diameters (a 2-lens housing is ~2.4-3.1)
    light_washed_min_dark_frac: float = 0.75   # a lens with no usable hue (found by brightness) needs this much dark housing around it
    light_other_max_ratio: float = 0.6    # the two unlit slots must be darker than this share of the lit lens brightness
    light_hue_veto_sat: int = 90          # the hue may veto the slot only when the lens is this saturated (median S)
    # consensus / drawing
    sign_stage1_scale: float = 0.5        # stage 1 (candidate boxes) runs on a copy of the frame at this scale
    sign_track_match_px: float = 60.0
    sign_track_expire: int = 3
    sign_annotate_rejects: bool = True
    # detector switches (camera_node params detect_speed_signs / detect_traffic_lights). False = that class is not searched at all.
    # Default True here keeps the simulator and the tests unchanged; the real rover turns them off in rover_params.yaml.
    detect_stop_sign: bool = True
    detect_speed_signs: bool = True
    detect_traffic_lights: bool = True


@dataclass
class Det:
    tag: str
    kind: str                 # STOP, SPEED, LIGHT
    cx: float
    cy: float
    w: float
    h: float
    score: float
    dist_m: float             # published range (basis size)
    lat_m: float
    true_dist_m: float = 0.0
    z_m: float = 0.0
    outline: object = None    # Nx2 int32 polygon / contour for drawing
    reason: str = ''          # for rejected candidates


# Min S=82 (lowered from 90) catches slightly washed-out indoor signs while avoiding S<=81 tunnel pole artifacts
RED1 = (np.array([0, 82, 30]), np.array([12, 255, 255]))
RED2 = (np.array([168, 82, 30]), np.array([180, 255, 255]))


def cam_height(row, depth_m, fx, pitch, cam_z, cy):
    """Height above the ground of the point seen in image `row` at forward distance `depth_m` (camera pitched nose-down by `pitch`)."""
    return cam_z - depth_m * math.tan(pitch + math.atan((row - cy) / fx))


def published_range(basis_m, px_h, cx_px, img_w, fx):
    dist = (basis_m * fx) / max(float(px_h), 1.0)
    norm_x = (cx_px - img_w / 2.0) / (img_w / 2.0)
    lat = -norm_x * dist * (img_w / (2.0 * fx))
    return round(dist, 3), round(lat, 3)


# ------------------------------------------------------------------------------------------------ digit templates
_TPL = None
_TW, _TH = 20, 28


def _glyph(binary):
    """Crop a binary (255 = ink) image to its ink box and resize to the template size; None when there is no ink."""
    ys, xs = np.nonzero(binary)
    if len(xs) < 8:
        return None
    g = binary[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
    return cv2.resize(g, (_TW, _TH), interpolation=cv2.INTER_AREA).astype(np.float32) / 255.0


def digit_templates():
    """{'20': [glyph, ...], '30': [...], '50': [...]} drawn with several Hershey fonts and stroke widths."""
    global _TPL
    if _TPL is not None:
        return _TPL
    fonts = (cv2.FONT_HERSHEY_SIMPLEX, cv2.FONT_HERSHEY_DUPLEX, cv2.FONT_HERSHEY_TRIPLEX, cv2.FONT_HERSHEY_COMPLEX, cv2.FONT_HERSHEY_SCRIPT_SIMPLEX)
    out = {}
    for label in ('20', '30', '50'):
        lst = []
        for f in fonts[:4]:
            for th in (3, 5, 7):
                img = np.zeros((120, 200), np.uint8)
                cv2.putText(img, label, (10, 95), f, 2.6, 255, th, cv2.LINE_AA)
                g = _glyph((img > 127).astype(np.uint8) * 255)
                if g is not None:
                    lst.append(g)
        out[label] = lst
    _TPL = out
    return out


def classify_digits(gray, cx, cy, radius, cfg):
    """('20'|'30'|'50'|None, best corr, margin) from the inside of a ring of `radius` px centred at (cx, cy)."""
    r = 0.62 * radius
    x0, y0, x1, y1 = int(round(cx - r)), int(round(cy - r)), int(round(cx + r)), int(round(cy + r))
    H, W = gray.shape[:2]
    x0, y0, x1, y1 = max(0, x0), max(0, y0), min(W, x1), min(H, y1)
    if x1 - x0 < 12 or y1 - y0 < 12:
        return None, 0.0, 0.0
    crop = gray[y0:y1, x0:x1]
    # the ring is white inside, digits dark: Otsu split on the crop (blur first, JPEG noise)
    crop = cv2.GaussianBlur(crop, (3, 3), 0)
    if float(crop.max()) - float(crop.min()) < 25:
        return None, 0.0, 0.0
    thr, _ = cv2.threshold(crop, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    _, ink = cv2.threshold(crop, thr, 255, cv2.THRESH_BINARY_INV)
    # a mast through the face: columns that are ink from top to bottom. Paint them out from their neighbours.
    colfrac = (ink > 0).mean(axis=0)
    pole = (colfrac >= 0.9)
    if pole.any() and pole.sum() <= 0.25 * ink.shape[1]:
        pm = np.zeros_like(ink)
        pm[:, pole] = 255
        pm = cv2.dilate(pm, np.ones((1, 3), np.uint8))
        crop = cv2.inpaint(crop, pm, 3, cv2.INPAINT_TELEA)
        _, ink = cv2.threshold(crop, thr, 255, cv2.THRESH_BINARY_INV)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(ink, connectivity=8)
    keep = np.zeros_like(ink)
    ch, cw = ink.shape
    area_min = max(4, int(0.004 * ch * cw))
    for i in range(1, n):
        x, y, w, h, a = stats[i]
        if a < area_min:
            continue
        if x <= 0 or y <= 0 or x + w >= cw or y + h >= ch:       # touches the crop border: ring remnant or pole
            continue
        keep[lab == i] = 255
    g = _glyph(keep)
    if g is None:
        return None, 0.0, 0.0
    pad = cv2.copyMakeBorder(g, 3, 3, 3, 3, cv2.BORDER_CONSTANT, value=0)
    scores = {}
    for label, tpls in digit_templates().items():
        best = -1.0
        for t in tpls:
            res = cv2.matchTemplate(pad, t, cv2.TM_CCOEFF_NORMED)
            best = max(best, float(res.max()))
        scores[label] = best
    order = sorted(scores.items(), key=lambda kv: -kv[1])
    (l1, s1), (_, s2) = order[0], order[1]
    if s1 < cfg.speed_digit_min_corr or (s1 - s2) < cfg.speed_digit_margin:
        return None, s1, s1 - s2
    return l1, s1, s1 - s2


# ------------------------------------------------------------------------------------------------ helpers
def _iou(a, b):
    ax0, ay0, aw, ah = a
    bx0, by0, bw, bh = b
    ix = max(0, min(ax0 + aw, bx0 + bw) - max(ax0, bx0))
    iy = max(0, min(ay0 + ah, by0 + bh) - max(ay0, by0))
    inter = ix * iy
    return inter / float(aw * ah + bw * bh - inter + 1e-9)


def _clip01(v):
    return 0.0 if v < 0.0 else (1.0 if v > 1.0 else v)


def red_mask(hsv, cfg, cut_row):
    lo1 = np.array([RED1[0][0], RED1[0][1], cfg.sign_red_min_val])
    lo2 = np.array([RED2[0][0], RED2[0][1], cfg.sign_red_min_val])
    m = cv2.inRange(hsv, lo1, RED1[1]) | cv2.inRange(hsv, lo2, RED2[1])
    if cut_row < m.shape[0]:
        m[cut_row:, :] = 0
    return m


# ------------------------------------------------------------------------------------------------ traffic lights
_LIGHT_HUES = {   # tag, (hue ranges)
    'TRAFFIC_LIGHT_RED': ((0, 12), (168, 180)),
    'TRAFFIC_LIGHT_AMBER': ((14, 32),),
    'TRAFFIC_LIGHT_GREEN': ((35, 88),),
}
_EXPECT_SLOT = {'TRAFFIC_LIGHT_RED': 0, 'TRAFFIC_LIGHT_AMBER': 1, 'TRAFFIC_LIGHT_GREEN': 2}


def _dark_run(dark, x, y, direction, band, limit, min_frac=0.6, max_gap=2):
    """Length (px) of the housing from (x, y) in `direction`: rows (or columns) whose dark share across a band of +-band px (so a thin mast
    through the housing does not count) stays >= min_frac; gaps of up to max_gap rows are bridged."""
    H, W = dark.shape
    if direction in ('up', 'down'):
        x0, x1 = max(0, x - band), min(W, x + band + 1)
        if direction == 'up':
            seg = dark[max(0, y - limit):max(0, y), x0:x1][::-1]
        else:
            seg = dark[min(H, y + 1):min(H, y + 1 + limit), x0:x1]
    else:
        y0, y1 = max(0, y - band), min(H, y + band + 1)
        if direction == 'left':
            seg = dark[y0:y1, max(0, x - limit):max(0, x)][:, ::-1].T
        else:
            seg = dark[y0:y1, min(W, x + 1):min(W, x + 1 + limit)].T
    if seg.size == 0:
        return 0
    ok = seg.mean(axis=1) >= min_frac
    last = gap = 0
    for i, v in enumerate(ok, 1):
        if v:
            last, gap = i, 0
        else:
            gap += 1
            if gap > max_gap:
                break
    return last


_LENS_CORE_SPEC = {
    'TRAFFIC_LIGHT_RED': (((0, 16), (162, 180)), 65, 110, 85),
    'TRAFFIC_LIGHT_AMBER': (((10, 42),), 65, 110, 80),
    'TRAFFIC_LIGHT_GREEN': (((38, 98),), 60, 100, 75),
}


def _false_light_reason(hsv, x, y, w, h, tag, saturated=True):
    """Reject STOP-sign parts misread as lamps (blurred letters, white O/P collars, red face surround). saturated=False (a washed-out lens
    found by brightness): the hue-based solid-lens test is skipped, and the red-surround test runs whatever the slot says."""
    H, W = hsv.shape[:2]
    if w < 4 or h < 4:
        return None
    hp = hsv[y:y + h, x:x + w]
    ih, iw = hp.shape[:2]
    if iw < 4 or ih < 4:
        return None

    # Core solid-lens check + wide low-saturation text check (ignores compact central glare spots)
    yy_i, xx_i = np.ogrid[0:ih, 0:iw]
    ell = (((xx_i - iw / 2.0) / max(iw * 0.36, 1.0)) ** 2 + ((yy_i - ih / 2.0) / max(ih * 0.36, 1.0)) ** 2) <= 1.0
    if saturated and int(ell.sum()) >= 12 and tag in _LENS_CORE_SPEC:
        hue_ranges, min_s, min_v, text_max_s = _LENS_CORE_SPEC[tag]
        ih_v, is_v, iv_v = hp[:, :, 0][ell], hp[:, :, 1][ell], hp[:, :, 2][ell]
        hue_ok = np.zeros_like(ih_v, dtype=bool)
        for lo, hi in hue_ranges:
            hue_ok |= (ih_v >= lo) & (ih_v <= hi)
        is_lc = (hue_ok & (is_v >= min_s) & (iv_v >= min_v)) | (iv_v >= 235)
        if float(np.mean(is_lc)) < 0.72:
            return 'not solid lens'
        if min(iw, ih) >= 24:
            tx = (hp[:, :, 1] < text_max_s) & (hp[:, :, 2] < 235) & (hp[:, :, 2] > 75) & ell
            if float(np.mean(tx[ell])) > 0.12:
                ty, tx_c = np.nonzero(tx)
                if (tx_c.max() - tx_c.min() + 1) >= 0.45 * iw or (ty.max() - ty.min() + 1) >= 0.45 * ih:
                    return 'text inside'

    # 4-sided white-collar check: catches O/P red letter counters enclosed by white strokes on >= 3 sides
    lens_v = float(np.percentile(hp[:, :, 2], 75))
    c_pad = max(3, min(8, int(round(0.22 * min(w, h)))))
    white_thr_v = max(110.0, 0.65 * lens_v)
    strips = (
        hsv[max(0, y - c_pad):y, x:x + w],
        hsv[y + h:min(H, y + h + c_pad), x:x + w],
        hsv[y:y + h, max(0, x - c_pad):x],
        hsv[y:y + h, x + w:min(W, x + w + c_pad)],
    )
    white_sides = sum(1 for st in strips if st.size > 0 and float(np.mean((st[:, :, 1] < 100) & (st[:, :, 2] > white_thr_v))) > 0.25)
    if white_sides >= 3:
        return 'white collar'

    # Red-surround check: rejects a red blob sitting inside a larger red STOP sign face
    if tag == 'TRAFFIC_LIGHT_RED' or not saturated:
        pad_x = max(10, int(round(0.95 * w)))
        pad_y = max(10, int(round(0.95 * h)))
        sx0, sy0 = max(0, x - pad_x), max(0, y - pad_y)
        sx1, sy1 = min(W, x + w + pad_x), min(H, y + h + pad_y)
        sp = hsv[sy0:sy1, sx0:sx1]
        sm = np.ones(sp.shape[:2], dtype=bool)
        sm[max(0, y - 2 - sy0):min(sp.shape[0], y + h + 2 - sy0),
           max(0, x - 2 - sx0):min(sp.shape[1], x + w + 2 - sx0)] = False
        if int(sm.sum()) >= 24:
            sh, ss, sv = sp[:, :, 0][sm], sp[:, :, 1][sm], sp[:, :, 2][sm]
            if float(np.mean(((sh <= 15) | (sh >= 160)) & (ss >= 55) & (sv >= 30))) > 0.22:
                return 'red surround'

    return None


_SLOT_TAG = ('TRAFFIC_LIGHT_RED', 'TRAFFIC_LIGHT_AMBER', 'TRAFFIC_LIGHT_GREEN')


def _hue_family(h):
    """Signal colour family of an OpenCV hue (0..180)."""
    h = float(h)
    if h <= 12 or h >= 165:
        return 'TRAFFIC_LIGHT_RED'
    if h <= 34:
        return 'TRAFFIC_LIGHT_AMBER'
    if h <= 95:
        return 'TRAFFIC_LIGHT_GREEN'
    return None


def _disc_v(vch, cx, cy, r):
    H, W = vch.shape
    x0, x1, y0, y1 = int(max(0, cx - r)), int(min(W, cx + r + 1)), int(max(0, cy - r)), int(min(H, cy + r + 1))
    if x1 <= x0 or y1 <= y0:
        return None
    return float(np.median(vch[y0:y1, x0:x1]))


def _outer_contours(m):
    """Outer boundaries of EVERY blob, also of a blob that sits inside a hole of another one (a lens inside a dark housing that is itself
    inside bright sky / grass of the same mask: RETR_EXTERNAL dropped it)."""
    cnts, hier = cv2.findContours(m, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    if hier is None:
        return []
    return [c for c, hh in zip(cnts, hier[0]) if hh[3] < 0]


def lens_candidate_masks(hsv, cfg):
    """(name, mask) pairs of lit-lens candidates: one per signal hue family (S >= light_min_sat) and one from brightness alone (V >=
    light_bright_v, any saturation). The state of a signal is NOT taken from these names: the lit slot of the housing decides."""
    out = []
    for tag, ranges in _LIGHT_HUES.items():
        m = None
        for lo, hi in ranges:
            mm = cv2.inRange(hsv, np.array([lo, cfg.light_min_sat, cfg.light_min_val]), np.array([hi, 255, 255]))
            m = mm if m is None else (m | mm)
        out.append((tag, m))
    out.append(('BRIGHT', cv2.inRange(hsv[:, :, 2], int(cfg.light_bright_v), 255)))
    return out


def detect_lights(hsv, cfg, fx, pitch, cam_z, light_cut_row, rejects, ox=0, oy=0, full_h=None, full_w=None, post=True, scene_v=None):
    """Traffic SIGNALS in `hsv`: a bright, filled lens much brighter than a dark housing around it. With light_require_3_slots (default) the
    housing must be VERTICAL and 3 lens diameters long (3 slots); the lit slot gives the tag (top RED, middle AMBER, bottom GREEN); the two
    other slots must be dark (exactly one lit); the hue only vetoes a strong contradiction (saturated lens of another colour). So a red STOP
    face can never be a RED signal (no 3-slot housing), and a washed-out lamp is still read by its position.
    `hsv` may be a crop of a bigger frame whose top-left corner is (ox, oy) there: every returned position is in FULL-frame pixels
    (full_h / full_w = the size of that frame); light_cut_row is a full-frame row. post=False skips the pair veto (the caller does it over all crops)."""
    H, W = hsv.shape[:2]
    Hf, Wf = (full_h or H), (full_w or W)
    cy0 = Hf / 2.0
    upper = hsv[:max(1, light_cut_row - oy), :]
    local_rej = []
    out = []
    vch_all = hsv[:, :, 2]
    for mname, m in lens_candidate_masks(upper, cfg):
        if cv2.countNonZero(m) < 8:
            continue
        if mname != 'BRIGHT':                         # closing the brightness mask would join a lens to a bright sky over a thin housing rim
            m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        cnts = _outer_contours(m)
        for cnt in cnts:
            cnt0 = cnt
            cnt = cv2.convexHull(cnt)               # a glare core or a partly hidden lens leaves a C shape: judge the hull
            area = cv2.contourArea(cnt)
            x, y, w, h = cv2.boundingRect(cnt)
            d = float(max(w, h))
            if d < cfg.light_min_lens_px or area < 12:
                continue
            asp = w / float(h)
            peri = cv2.arcLength(cnt, True)
            circ = 4 * math.pi * area / (peri * peri + 1e-5)
            cx, cy = x + w / 2.0, y + h / 2.0
            tag = mname if mname != 'BRIGHT' else 'TRAFFIC_LIGHT_?'

            def rej(reason):
                if 12 <= d <= 60:
                    local_rej.append(Det(tag, 'LIGHT', cx, cy, w, h, 0.0, 0, 0, outline=cnt, reason=reason))
            if not (0.55 <= asp <= 1.8) or circ < 0.6:
                rej('lens shape')
                continue
            if d >= 24:        # letters or a mast inside the blob = a sign face, not a lens (a glare core is one compact spot)
                fm = np.zeros((h, w), np.uint8)
                cv2.drawContours(fm, [cnt0 - np.array([[x, y]])], -1, 1, -1)
                holes = (fm > 0) & (m[y:y + h, x:x + w] == 0)
                if holes.sum() >= 0.05 * fm.sum():
                    hy, hx = np.nonzero(holes)
                    if (hx.max() - hx.min() + 1) >= 0.5 * w or (hy.max() - hy.min() + 1) >= 0.5 * h:
                        rej('text inside')
                        continue
            hm_ = np.zeros((h, w), np.uint8)
            cv2.fillConvexPoly(hm_, (cnt - np.array([[x, y]])).astype(np.int32), 1)
            lit = (m[y:y + h, x:x + w] > 0) & (hm_ > 0)
            if lit.sum() < cfg.light_min_fill * max(1.0, float(hm_.sum())):
                rej('lens not filled')
                continue
            vch = hsv[y:y + h, x:x + w, 2]
            lens_v = float(np.median(vch[lit]))
            ry0, ry1, rx0, rx1 = max(0, y - int(0.3 * d)), min(H, y + h + int(0.3 * d)), max(0, x - int(0.3 * d)), min(W, x + w + int(0.3 * d))
            around = hsv[ry0:ry1, rx0:rx1, 2].astype(np.float32)
            inner_mask = np.zeros(around.shape, bool)
            inner_mask[y - ry0:y - ry0 + h, x - rx0:x - rx0 + w] = hm_ > 0
            house_v = float(np.percentile(around[~inner_mask], 30)) if (~inner_mask).any() else 255.0
            if lens_v < cfg.light_lens_min_v or lens_v < cfg.light_min_contrast * max(house_v, 20.0):
                rej('lens not brighter than its surroundings')
                continue
            true_d = cfg.light_lens_m * fx / max(float(h), 1.0)
            z = cam_height(cy + oy, true_d, fx, pitch, cam_z, cy0)
            if not (0.2 <= true_d <= cfg.light_max_dist_m) or not (cfg.light_height_min_m <= z <= cfg.light_height_max_m):
                rej('size/height gate')
                continue
            # housing: darker than half the lens brightness (adaptive: a bright scene lifts the housing too) and than light_housing_dark_v
            dv = housing_dark_v(cfg, scene_v)
            if house_v > 0.7 * dv:                    # a bright scene lifts the housing too (over-exposure, +brightness): adapt to it
                dv = max(dv, min(150.0, 1.5 * house_v, 0.6 * lens_v))
            dark = vch_all < dv
            hx0, hx1 = int(max(0, cx - 0.8 * d)), int(min(W, cx + 0.8 * d + 1))
            hy0, hy1 = int(max(0, cy - 0.8 * d)), int(min(H, cy + 0.8 * d + 1))
            box = dark[hy0:hy1, hx0:hx1]
            lens = np.zeros(box.shape, np.uint8)
            cv2.circle(lens, (int(cx - hx0), int(cy - hy0)), int(round(0.56 * d)), 1, -1)
            outside = lens == 0
            frac = float(box[outside].mean()) if outside.any() else 0.0
            if frac < cfg.light_housing_dark_frac:
                rej('no housing')
                continue
            icx, icy = int(cx), int(cy)
            lim = int(4.5 * d)
            half = int(round(0.5 * d))
            band = int(round(0.7 * d))
            up = _dark_run(dark, icx, icy - half, 'up', band, lim)
            dn = _dark_run(dark, icx, icy + half, 'down', band, lim)
            lf = _dark_run(dark, icx - half, icy, 'left', band, lim)
            rt = _dark_run(dark, icx + half, icy, 'right', band, lim)
            vert = (up + dn) >= (lf + rt)
            a, b = (up, dn) if vert else (lf, rt)
            total = a + b + d
            cross = (lf + rt + d) if vert else (up + dn + d)
            if cross > cfg.light_max_cross * d:
                rej('housing too wide')
                continue
            # lens hue (only when the lens is saturated enough to say anything)
            hue_fam = None
            lens_s = float(np.median(hsv[y:y + h, x:x + w, 1][lit]))
            if lens_s >= cfg.light_hue_veto_sat:
                hh = hsv[y:y + h, x:x + w, 0][lit].astype(np.float32)
                ang = hh * (2 * math.pi / 180.0)
                hmean = (math.degrees(math.atan2(float(np.sin(ang).mean()), float(np.cos(ang).mean()))) % 360.0) / 2.0
                hue_fam = _hue_family(hmean)
            slot = -1
            if total >= (cfg.light_min_housing_lens if cfg.light_require_3_slots else 2.6) * d:   # a housing with 3 lenses: where is the lit one
                f = (a + 0.5 * d) / total
                slot = 0 if f < 0.34 else (1 if f < 0.67 else 2)
            if cfg.light_require_3_slots:
                if not vert or slot < 0:
                    rej('no vertical 3-lamp housing')
                    continue
                if lens_s < cfg.light_hue_veto_sat and (frac < cfg.light_washed_min_dark_frac or min(lf, rt) < 1
                                                        or (slot == 0 and up < 1) or (slot == 2 and dn < 1)):
                    rej('washed-out lens not inside a dark housing')     # sky / wall seen beside or under a housing is not a lens
                    continue
                tag = _SLOT_TAG[slot]
                if hue_fam is not None and hue_fam != tag:
                    rej('slot/colour mismatch')
                    continue
                # exactly one lit: the centres of the two other slots are dark
                top = cy - a - 0.5 * d                # top edge of the housing along its axis
                pitch_px = total / 3.0
                others = []
                for k in range(3):
                    if k == slot:
                        continue
                    v_k = _disc_v(vch_all, cx, top + (k + 0.5) * pitch_px, max(1.0, 0.3 * d))
                    if v_k is not None:
                        others.append(v_k)
                if any(v_k > cfg.light_other_max_ratio * lens_v for v_k in others):
                    rej('more than one lamp lit')
                    continue
            else:
                if tag == 'TRAFFIC_LIGHT_?':
                    if hue_fam is None:
                        rej('no colour')
                        continue
                    tag = hue_fam
                if slot >= 0 and cfg.light_slot_check and slot != _EXPECT_SLOT[tag]:
                    rej('slot/colour mismatch')
                    continue
            why = _false_light_reason(hsv, x, y, w, h, tag, saturated=lens_s >= cfg.light_hue_veto_sat)
            if why:
                rej(why)
                continue
            score = _clip01(0.5 * _clip01((frac - 0.4) / 0.4) + 0.5 * _clip01((circ - 0.5) / 0.4))
            dist, lat = published_range(cfg.light_lens_m, h, cx + ox, Wf, fx)
            out.append(Det(tag, 'LIGHT', cx, cy, w, h, score, dist, lat, true_d, z, cnt))
    out = _nms(out)                               # the hue mask and the brightness mask find the same lens: one detection
    _shift(out, ox, oy)
    _shift(local_rej, ox, oy)
    rejects.extend(local_rej)
    if not post:
        return out
    return lamp_pair_veto(out, rejects)


def in_signal_housing(vfull, cx, cy, d, cfg, red_sub=None, v_sub=None, scene_v=None):
    """True when a red blob (lit or unlit lens) of size d at (cx, cy) (full-frame px) sits in a narrow dark VERTICAL housing: dark on both sides, and dark
    above or below for at least one more slot. That is the geometry of a signal lamp slot, not of a sign board on a pole (a dark
    background as wide as a tunnel fails the width test)."""
    dark = vfull < housing_dark_v(cfg, scene_v)
    icx, icy, half = int(cx), int(cy), int(round(0.5 * d))
    lim, band = int(3.5 * d), max(1, int(round(0.7 * d)))
    gap = max(2, int(round(1.2 * d)))           # vertically the run may jump over one lit lens of the same housing
    up = _dark_run(dark, icx, icy - half, 'up', band, lim, max_gap=gap)
    dn = _dark_run(dark, icx, icy + half, 'down', band, lim, max_gap=gap)
    lf = _dark_run(dark, icx - half, icy, 'left', band, lim)
    rt = _dark_run(dark, icx + half, icy, 'right', band, lim)
    # narrow on both sides, and the dark housing goes on for at least one more slot above or below (a square backing board does not)
    return lf >= 1 and rt >= 1 and (lf + rt + d) <= cfg.light_max_cross * d and (up + dn + d) >= 2.6 * d


def housing_dark_v(cfg, scene_v=None):
    """V below which a pixel counts as signal housing. In a dim scene (dusk, under-exposed: the sky itself below 110) the fixed
    light_housing_dark_v made the whole background 'housing' and every lamp 'housing too wide' (Gazebo dim run 2026-12-23): the threshold
    then follows the scene, 0.55 x the median V of the upper image, never below 30."""
    dv = float(cfg.light_housing_dark_v)
    if scene_v is not None:
        dv = min(dv, max(30.0, 0.55 * float(scene_v)))
    return dv


def scene_value(bgr, light_cut_row):
    """Median V (max channel) of the image above the lamp cut row (subsampled)."""
    up = bgr[:max(1, int(light_cut_row)):4, ::4]
    return float(np.median(up.max(axis=2))) if up.size else 255.0


def _shift(dets, ox, oy):
    if ox or oy:
        for d in dets:
            d.cx += ox
            d.cy += oy
            if d.outline is not None:
                d.outline = np.asarray(d.outline, np.int32).reshape(-1, 2) + np.array([ox, oy], np.int32)


def lamp_pair_veto(out, rejects):
    """A traffic light shows ONE lit lens: two similar lit lenses side by side (brake lights, a pair of lamps) are not a signal state."""
    keep = []
    for a_ in out:
        pair = any(b_ is not a_ and math.hypot(a_.cx - b_.cx, a_.cy - b_.cy) <= 3.5 * max(a_.w, a_.h, b_.w, b_.h)
                   and 0.6 <= (b_.h / a_.h) <= 1.6 for b_ in out)
        if pair:
            a_.reason = 'second lit lens (pair)'
            rejects.append(a_)
        else:
            keep.append(a_)
    return _nms(keep)


def _nms(dets):
    dets = sorted(dets, key=lambda d: -d.score)
    kept = []
    for d in dets:
        box = (d.cx - d.w / 2.0, d.cy - d.h / 2.0, d.w, d.h)
        if any(_iou(box, (k.cx - k.w / 2.0, k.cy - k.h / 2.0, k.w, k.h)) > 0.3 for k in kept):
            continue
        kept.append(d)
    return kept


# ------------------------------------------------------------------------------------------------ red signs
def detect_red_signs(bgr, hsv, gray, cfg, fx, pitch, cam_z, red_cut_row, lamps, rejects, ox=0, oy=0, full_h=None, full_w=None, vfull=None, scene_v=None):
    """STOP and speed-limit signs in `hsv` / `gray` (a crop with top-left corner (ox, oy) of a bigger frame, or the whole frame). Positions of the
    result are FULL-frame pixels; red_cut_row and `lamps` are in full-frame pixels too. vfull = V channel of the full frame (the housing test
    looks past the crop); None = the crop is the full frame."""
    vfull = hsv[:, :, 2] if vfull is None else vfull
    H, W = hsv.shape[:2]
    Hf, Wf = (full_h or H), (full_w or W)
    cy0 = Hf / 2.0
    local_rej = []
    cut_row = red_cut_row - oy
    mask = red_mask(hsv, cfg, cut_row)
    if cv2.countNonZero(mask) < 40:
        return []
    tight = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    bridge = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (29, 7)))
    # a thin ring (3-4 px at 3 m) breaks into arcs under blur / JPEG: a dilated copy joins the arcs into one blob for the ring test
    wide = cv2.dilate(mask, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9)))
    cnts = [(c, True) for c in cv2.findContours(tight, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]] + \
        [(c, True) for c in cv2.findContours(bridge, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]] + \
        [(c, False) for c in cv2.findContours(wide, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]]      # (contour, may be a STOP sign)
    low_sat = (hsv[:, :, 1] < 110) & (hsv[:, :, 2] >= 25)         # non-red, non-black: letters, white face, grey face
    out = []
    for cnt, stop_ok in cnts:
        x, y, w, h = cv2.boundingRect(cnt)
        if w < cfg.sign_min_px or h < cfg.sign_min_px:
            continue
        area_c = cv2.contourArea(cnt)
        if cv2.countNonZero(mask[y:y + h, x:x + w]) < max(30, 0.04 * w * h):
            continue
        clipped = (y + h >= cut_row - 2)
        asp = w / float(h)
        cxb, cyb = x + w / 2.0, y + h / 2.0
        big_ = max(w, h)

        def rej(reason):
            if max(w, h) >= 20 and len(rejects) < 24:
                local_rej.append(Det('RED', 'STOP', cxb, cyb, w, h, 0.0, 0, 0, outline=cv2.convexHull(cnt), reason=reason))
        if not (0.7 <= asp <= (1.8 if clipped else 1.35)):
            rej('aspect')
            continue
        if any(x <= l.cx - ox <= x + w and y <= l.cy - oy <= y + h and big_ < 4.5 * max(l.w, l.h) for l in lamps):
            rej('lit lens in housing')
            continue
        # an unlit lens of a signal housing (dark red disc above a lit AMBER / GREEN lamp) is part of the SIGNAL, never a STOP sign
        if any(abs(cxb + ox - l.cx) <= 1.0 * max(l.w, l.h) and abs(cyb + oy - l.cy) <= 3.5 * max(l.w, l.h) and big_ < 2.0 * max(l.w, l.h)
               for l in lamps):
            rej('part of a signal housing')
            continue
        if in_signal_housing(vfull, cxb + ox, cyb + oy, float(big_), cfg, mask[y:y + h, x:x + w], hsv[y:y + h, x:x + w, 2], scene_v):
            rej('lens in a signal housing')            # a lit red lamp (missed by the lamp detector) is never a STOP sign
            continue
        hull = cv2.convexHull(cnt)
        hull_area = cv2.contourArea(hull)
        if hull_area < 1:
            continue
        solidity = area_c / hull_area
        hm = np.zeros((h, w), np.uint8)
        cv2.fillConvexPoly(hm, (hull - np.array([[x, y]])).astype(np.int32), 1)
        red_in = float(cv2.countNonZero(mask[y:y + h, x:x + w] & hm)) / hull_area
        hperi = cv2.arcLength(hull, True)
        circ = 4 * math.pi * hull_area / (hperi * hperi + 1e-5)
        (ccx, ccy), R = cv2.minEnclosingCircle(hull)
        big = max(w, h)
        # --- range and height from the real size
        # ---------- ring (speed limit)
        ring = None
        if circ >= cfg.ring_min_circularity and 0.10 <= red_in <= cfg.ring_max_red_fill and 0.75 <= asp <= 1.3:
            lx, ly = int(ccx - x), int(ccy - y)
            disc = np.zeros((h, w), np.uint8)
            cv2.circle(disc, (lx, ly), max(1, int(0.55 * R)), 1, -1)
            nd = float(disc.sum()) + 1e-9
            sub_red = mask[y:y + h, x:x + w]
            sub_low = low_sat[y:y + h, x:x + w]
            centre_red = float(cv2.countNonZero(sub_red & disc)) / nd
            centre_white = float((sub_low & (disc > 0)).sum()) / nd
            ann = np.zeros((h, w), np.uint8)
            cv2.circle(ann, (lx, ly), max(1, int(0.88 * R)), 1, max(1, int(0.2 * R)))
            na = float(ann.sum()) + 1e-9
            rim = float(cv2.countNonZero(sub_red & ann)) / na
            if centre_red < 0.12 and centre_white >= cfg.ring_min_white and rim >= 0.35:
                sc = 0.35 * _clip01((circ - 0.7) / 0.25) + 0.30 * _clip01(centre_white / 0.7) + 0.35 * _clip01(rim / 0.6)
                ring = (sc, ccx, ccy, R)
        # ---------- octagon (STOP)
        stop = None
        if stop_ok and red_in >= cfg.stop_min_red_fill and solidity >= cfg.stop_min_solidity and circ >= 0.80:    # triangles / squares are not octagons
            # letters = non-red, non-black pixels INSIDE the filled red outline (not in the hull: a disc's hull may include background)
            cm = np.zeros((h, w), np.uint8)
            cv2.drawContours(cm, [cnt - np.array([[x, y]])], -1, 1, -1)
            er_r = max(1, int(0.08 * min(w, h)))                      # anti-aliased rim pixels are low saturation too: keep the inside only
            cm = cv2.erode(cm, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * er_r + 1, 2 * er_r + 1)))
            inner = (low_sat[y:y + h, x:x + w] & (cm > 0))
            lowin = float(inner.sum()) / max(1.0, float(cm.sum()))
            n = len(cv2.approxPolyDP(hull, 0.02 * hperi, True))
            # evidence that this is a sign and not a round lamp with a glare core: the non-red inside is spread out (letters wide, a mast
            # through the face tall), not one compact core in the middle
            letters = False
            if inner.any() and lowin >= cfg.stop_min_white:
                iy, ix = np.nonzero(inner)
                bw_, bh_ = ix.max() - ix.min() + 1, iy.max() - iy.min() + 1
                letters = not (bw_ < 0.5 * w and bh_ < 0.5 * h)
            if letters:
                vert = _clip01(1.0 - abs(n - 8) / 3.0)
                cterm = _clip01(1.0 - abs(circ - 0.93) / 0.12)
                small = big < 40
                sc = (0.12 if small else 0.30) * vert + (0.38 if small else 0.20) * cterm + 0.15 * _clip01((solidity - 0.8) / 0.15) \
                    + 0.20 * _clip01(lowin / 0.10) + 0.15 * _clip01((red_in - 0.4) / 0.3)
                stop = (sc, n)
        # ---------- decide
        cand = None
        if ring is not None and (stop is None or ring[0] + 0.15 >= stop[0]):       # a white centre with a red rim is a ring even when a thick rim also scores as an octagon
            if ring[0] >= 0.55:
                cand = 'SPEED'
        elif stop is not None and stop[0] >= cfg.stop_min_score:
            cand = 'STOP'
        if cand == 'SPEED' and not cfg.detect_speed_signs:
            continue                                  # speed-limit signs switched off: no range, no digit templates, no detection
        if cand == 'STOP' and not cfg.detect_stop_sign:
            continue
        if cand is None:
            rej('shape')
            continue
        size = cfg.speed_size_m if cand == 'SPEED' else cfg.stop_size_m
        true_d = size * fx / float(big)
        z = cam_height(cyb + oy, true_d, fx, pitch, cam_z, cy0)
        if not (cfg.sign_min_dist_m <= true_d <= cfg.sign_max_dist_m) or not (cfg.sign_height_min_m <= z <= cfg.sign_height_max_m):
            rej('size/height gate')
            continue
        dist, lat = published_range(cfg.sign_range_basis_m, h, cxb + ox, Wf, fx)
        if cand == 'STOP':
            out.append(Det('STOP_SIGN', 'STOP', cxb, cyb, w, h, stop[0], dist, lat, true_d, z, hull))
        else:
            tag = 'SPEED_LIMIT'
            sc, rcx, rcy, R = ring
            if 2 * R >= cfg.speed_digit_min_px:
                lab, _, _ = classify_digits(gray, rcx, rcy, R, cfg)
                if lab:
                    tag = 'SPEED_LIMIT_' + lab
            out.append(Det(tag, 'SPEED', cxb, cyb, w, h, ring[0], dist, lat, true_d, z, hull))
    out = _nms(out)
    _shift(out, ox, oy)
    _shift(local_rej, ox, oy)
    rejects.extend(local_rej)
    return out


def _cross_class_suppress(allx, rejects):
    """A smaller detection of ANOTHER class whose centre lies inside a bigger detection is a part of it (a letter blob of a STOP sign read as a
    lens, a digit blob read as a ring): drop it."""
    keep = []
    for d in allx:
        inside = any(o is not d and o.kind != d.kind and o.w * o.h > 1.5 * d.w * d.h
                     and abs(d.cx - o.cx) <= o.w / 2.0 and abs(d.cy - o.cy) <= o.h / 2.0 for o in allx)
        if inside:
            d.reason = 'part of a bigger sign'
            rejects.append(d)
        else:
            keep.append(d)
    return keep


def _merge_boxes(boxes):
    """Union of boxes (x0, y0, x1, y1) that overlap or touch."""
    boxes = [list(b) for b in boxes]
    changed = True
    while changed:
        changed = False
        out = []
        for b in boxes:
            for o in out:
                if b[0] <= o[2] and o[0] <= b[2] and b[1] <= o[3] and o[1] <= b[3]:
                    o[0], o[1], o[2], o[3] = min(o[0], b[0]), min(o[1], b[1]), max(o[2], b[2]), max(o[3], b[3])
                    changed = True
                    break
            else:
                out.append(b)
        boxes = out
    return [tuple(b) for b in boxes]


def normalise_frame(bgr, cfg, info=None):
    """Brightness and saturation stretch for the detectors (broad daylight left a STOP sign at median S ~0; a dark exposure leaves a lit lens
    at V ~115). A frame that already spans V and S is returned as it is (no cost beyond two percentiles on a 1/16 sample)."""
    if not cfg.sign_normalise:
        return bgr
    sub = bgr[::4, ::4]
    means = sub.reshape(-1, 3).mean(axis=0) + 1.0
    wb = None
    if float(means[2] / means[0]) > cfg.norm_wb_ratio:
        wb = np.clip(means.mean() / means, 0.6, 1.8).astype(np.float32)
        sub = np.clip(sub.astype(np.float32) * wb, 0, 255).astype(np.uint8)
    v = sub.max(axis=2)
    p99 = float(np.percentile(v, 99))
    g = 1.0
    if p99 < cfg.norm_min_v:
        g = min(cfg.norm_max_gain, cfg.norm_target_v / max(p99, 1.0))
    hsv_s = cv2.cvtColor(sub, cv2.COLOR_BGR2HSV)
    sv = hsv_s[:, :, 1][hsv_s[:, :, 2] > 60]
    p95 = float(np.percentile(sv, 95)) if sv.size else 255.0
    k = 1.0
    if p95 < cfg.norm_min_s:
        k = min(cfg.norm_max_s_gain, cfg.norm_target_s / max(p95, 1.0))
    if info is not None:
        info.update(norm_gain=round(g, 2), norm_sat=round(k, 2), norm_wb=wb is not None)
    if g == 1.0 and k == 1.0 and wb is None:
        return bgr
    out = bgr.astype(np.float32) * (g * (wb if wb is not None else 1.0))
    if k != 1.0:
        out = np.clip(out, 0, 255).astype(np.uint8)
        hsv = cv2.cvtColor(out, cv2.COLOR_BGR2HSV).astype(np.float32)
        hsv[:, :, 1] = np.clip(hsv[:, :, 1] * k, 0, 255)
        return cv2.cvtColor(hsv.astype(np.uint8), cv2.COLOR_HSV2BGR)
    return np.clip(out, 0, 255).astype(np.uint8)


def stage1_boxes(bgr, cfg, red_cut_row, light_cut_row, search=None):
    """Stage 1, cheap, on a reduced copy of the frame: coloured blobs that can be a sign (red) or a lit lens (red / amber / green).
    Returns (red boxes, lamp boxes) in FULL-frame pixels as (x0, y0, x1, y1) with the margin stage 2 needs already added.
    Only the image band where signs / lamps can be is looked at (rows above the ground cut). `search` = optional list of full-frame boxes
    (grown boxes of last frame's detections): only these rows / columns are searched."""
    Hf, Wf = bgr.shape[:2]
    sc = float(cfg.sign_stage1_scale)
    small = cv2.resize(bgr, None, fx=sc, fy=sc, interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    inv = 1.0 / sc
    k = max(3, int(round(5 * sc)) | 1)
    reds, lamps = [], []
    # red signs: the same red mask as stage 2, joined (a thin ring breaks into arcs)
    rm = red_mask(hsv, cfg, int(red_cut_row * sc))
    rm = cv2.dilate(rm, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
    for c in cv2.findContours(rm, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        x, y, w, h = cv2.boundingRect(c)
        if min(w, h) * inv < cfg.sign_min_px * 0.8 or not (0.35 <= w / float(h) <= 2.9):
            continue
        m = int(0.3 * max(w, h) * inv + 6)
        reds.append((max(0, int(x * inv) - m), max(0, int(y * inv) - m), min(Wf, int((x + w) * inv) + m), min(red_cut_row, int((y + h) * inv) + m)))
    # lamps: bright saturated lens colours above the ground cut
    cut = max(1, int(light_cut_row * sc))
    up = hsv[:cut]
    if cfg.detect_traffic_lights:                     # lights off: no lamp masks, no lamp boxes
        # every candidate mask on its own: OR-ing the brightness mask with the hue masks joined a lens to a bright sky behind a thin housing rim
        for mname, lm in lens_candidate_masks(up, cfg):
            if cv2.countNonZero(lm) < 2:
                continue
            if mname != 'BRIGHT':
                lm = cv2.dilate(lm, np.ones((3, 3), np.uint8))
            for c in _outer_contours(lm):
                x, y, w, h = cv2.boundingRect(c)
                d = max(w, h) * inv
                if d < cfg.light_min_lens_px or d > 140 or not (0.4 <= w / float(h) <= 2.5):      # a lens is small; big green / red areas are ground, sky, walls
                    continue
                if cv2.contourArea(c) < 0.45 * w * h:                                              # a lens is a filled disc, not a ragged region
                    continue
                m = int(4.5 * d)                          # the housing reaches up to ~4 lens diameters along its axis
                lamps.append((max(0, int(x * inv) - m), max(0, int(y * inv) - m), min(Wf, int((x + w) * inv) + m), min(light_cut_row, int((y + h) * inv) + m)))
    if search:
        def inside(b):
            return any(b[0] < s[2] and s[0] < b[2] and b[1] < s[3] and s[1] < b[3] for s in search)
        reds, lamps = [b for b in reds if inside(b)], [b for b in lamps if inside(b)]
    return _merge_boxes(reds), _merge_boxes(lamps)


def detect_signs_and_lights(bgr, cfg, fx, pitch, cam_z, red_cut_row, light_cut_row, gray=None, hsv=None, info=None, search=None, hints=None):
    """(detections, rejected candidates). Stage 1 finds coloured candidate boxes on a half-size copy; stage 2 (shape tests, digit templates, lit slot)
    runs only inside those boxes, cropped at full resolution. Lamps are found first and veto the red-sign candidates around them.
    hints = [(kind, (x0, y0, x1, y1)), ...]: boxes of last frame's detections (grown); stage 2 looks inside them even when stage 1 finds nothing there.
    info (dict, optional) receives: 'red_boxes', 'lamp_boxes', 'stage2_px', 'frame_px'."""
    Hf, Wf = bgr.shape[:2]
    # lamps always see the normalised frame; red signs only when the frame is washed out (saturation stretched): a brightness-only
    # stretch cost speed-sign recall on real photos (GTSDB 47 -> 31 of 121, 2026-12-23)
    nfo = {}
    bgr_n = normalise_frame(bgr, cfg, nfo)
    if info is not None:
        info.update(nfo)
    bgr_r = bgr_n if (nfo.get('norm_sat', 1.0) > 1.0 or nfo.get('norm_wb')) else bgr
    reds, _ = stage1_boxes(bgr_r, cfg, red_cut_row, light_cut_row, search) if bgr_r is not bgr_n else (None, None)
    reds_n, lamps_b = stage1_boxes(bgr_n, cfg, red_cut_row, light_cut_row, search)
    reds = reds_n if reds is None else reds
    bgr_l, bgr = bgr_n, bgr_r
    if hints:
        reds = _merge_boxes(reds + [b for k, b in hints if k != 'LIGHT'])
        if cfg.detect_traffic_lights:
            lamps_b = _merge_boxes(lamps_b + [(b[0], b[1], b[2], min(b[3], light_cut_row)) for k, b in hints if k == 'LIGHT'])
    rejects, lamps = [], []
    vfull = bgr_r.max(axis=2)                     # HSV V of the full frame (housing test of red candidates)
    scene_l, scene_r = scene_value(bgr_l, light_cut_row), scene_value(bgr_r, light_cut_row)
    px = 0
    for x0, y0, x1, y1 in lamps_b:
        if x1 - x0 < 4 or y1 - y0 < 4:
            continue
        px += (x1 - x0) * (y1 - y0)
        crop = cv2.cvtColor(bgr_l[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
        lamps += detect_lights(crop, cfg, fx, pitch, cam_z, light_cut_row, rejects, ox=x0, oy=y0, full_h=Hf, full_w=Wf, post=False, scene_v=scene_l)
    lamps = lamp_pair_veto(_nms(lamps), rejects)
    signs = []
    for x0, y0, x1, y1 in reds:
        if x1 - x0 < 4 or y1 - y0 < 4:
            continue
        px += (x1 - x0) * (y1 - y0)
        cb = bgr[y0:y1, x0:x1]
        signs += detect_red_signs(cb, cv2.cvtColor(cb, cv2.COLOR_BGR2HSV), cv2.cvtColor(cb, cv2.COLOR_BGR2GRAY), cfg, fx, pitch, cam_z,
                                  red_cut_row, lamps, rejects, ox=x0, oy=y0, full_h=Hf, full_w=Wf, vfull=vfull, scene_v=scene_r)
    signs = _nms(signs)
    keep = _cross_class_suppress(lamps + signs, rejects)
    if info is not None:
        info.update(red_boxes=reds, lamp_boxes=lamps_b, stage2_px=px, frame_px=Hf * Wf)
    return keep, rejects


def detect_signs_and_lights_full(bgr, cfg, fx, pitch, cam_z, red_cut_row, light_cut_row, gray=None, hsv=None):
    """Whole-frame path (the stage-2 code on the full image). Kept for timing comparison and tests; the node uses detect_signs_and_lights."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV) if hsv is None else hsv
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if gray is None else gray
    rejects = []
    lights = detect_lights(hsv, cfg, fx, pitch, cam_z, light_cut_row, rejects)
    signs = detect_red_signs(bgr, hsv, gray, cfg, fx, pitch, cam_z, red_cut_row, lights, rejects)
    allx = lights + signs
    # a smaller detection of ANOTHER class whose centre lies inside a bigger detection is a part of it (a letter blob of a STOP sign
    # read as a lens, a digit blob read as a ring): drop it
    keep = []
    for d in allx:
        inside = any(o is not d and o.kind != d.kind and o.w * o.h > 1.5 * d.w * d.h
                     and abs(d.cx - o.cx) <= o.w / 2.0 and abs(d.cy - o.cy) <= o.h / 2.0 for o in allx)
        if inside:
            d.reason = 'part of a bigger sign'
            rejects.append(d)
        else:
            keep.append(d)
    return keep, rejects


# ------------------------------------------------------------------------------------------------ parking 'P'
def parking_letter(board_gray):
    """True when a blue board crop carries a white 'P': the biggest light blob of the board's inner 80 % is taller than wide
    (h / w 1.1 .. 2.6), covers 4..45 % of the board and has a counter hole (an arrow has no hole and is wider than tall)."""
    H, W = board_gray.shape[:2]
    if H < 12 or W < 12:
        return False
    c = board_gray[int(0.1 * H):int(0.9 * H), int(0.1 * W):int(0.9 * W)]
    c = cv2.GaussianBlur(c, (3, 3), 0)
    if float(c.max()) - float(c.min()) < 30:
        return False
    _, wb = cv2.threshold(c, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    cnts, hier = cv2.findContours(wb, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    if hier is None:
        return False
    outer = [(cv2.contourArea(k), i) for i, k in enumerate(cnts) if hier[0][i][3] < 0]
    if not outer:
        return False
    a, i = max(outer)
    x, y, w, h = cv2.boundingRect(cnts[i])
    holes = [j for j in range(len(cnts)) if hier[0][j][3] == i and cv2.contourArea(cnts[j]) >= 0.02 * a]
    frac = a / float(c.shape[0] * c.shape[1])
    return bool(holes) and 1.1 <= h / max(w, 1) <= 2.6 and 0.04 <= frac <= 0.45 and x > 0 and y > 0


# ------------------------------------------------------------------------------------------------ QR candidate boxes
def qr_candidate_boxes(gray, scale=0.75, min_px=20, max_boxes=6, grad_thr=60):
    """Stage 1 for QR codes: blocks of dense black/white edges (a QR code is the densest texture of the scene) on a reduced copy.
    Returns up to max_boxes boxes (x0, y0, x1, y1) in full-frame pixels, with a margin, biggest first."""
    H, W = gray.shape[:2]
    small = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    gx = cv2.Sobel(small, cv2.CV_16S, 1, 0, ksize=3)
    gy = cv2.Sobel(small, cv2.CV_16S, 0, 1, ksize=3)
    edge = ((np.abs(gx) + np.abs(gy)) > grad_thr).astype(np.float32)
    k = max(5, int(round(11 * scale)) | 1)
    dens = cv2.boxFilter(edge, -1, (k, k))                          # share of edge pixels around each pixel: a thin line stays low, a QR is dense
    blob = (dens > 0.30).astype(np.uint8) * 255
    blob = cv2.morphologyEx(blob, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    edge = (edge * 255).astype(np.uint8)
    inv = 1.0 / scale
    boxes = []
    for c in cv2.findContours(blob, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        x, y, w, h = cv2.boundingRect(c)
        if min(w, h) * inv < min_px or not (0.4 <= w / float(h) <= 2.5):
            continue
        if cv2.countNonZero(edge[y:y + h, x:x + w]) < 0.25 * w * h:       # a solid blob of edge pixels, not a thin outline
            continue
        m = int(0.15 * max(w, h) * inv + 8)
        boxes.append((max(0, int(x * inv) - m), max(0, int(y * inv) - m), min(W, int((x + w) * inv) + m), min(H, int((y + h) * inv) + m)))
    boxes.sort(key=lambda b: -(b[2] - b[0]) * (b[3] - b[1]))
    return boxes[:max_boxes]


# ------------------------------------------------------------------------------------------------ consensus per sign
class SignTracker:
    """Per-sign consensus. A track = one tag at one image position. It is confirmed after `required` consecutive frames, so two STOP signs
    are two tracks and a lamp cannot block a sign. Digit flicker (SPEED_LIMIT vs SPEED_LIMIT_30) is voted over the last frames."""

    def __init__(self, required=None, match_px=60.0, expire=3):
        self.required = required or {}
        self.match_px, self.expire = match_px, expire
        self.tracks = []

    def need(self, tag):
        if tag in self.required:
            return self.required[tag]
        return 3 if 'ARROW' in tag else 2

    @staticmethod
    def family(tag):
        return 'SPEED' if tag.startswith('SPEED_LIMIT') else tag

    def update(self, dets, match_px=None):
        """dets: list of Det. Returns the confirmed Det list of this frame (tag = voted tag)."""
        mp = self.match_px if match_px is None else match_px
        for t in self.tracks:
            t['seen'] = False
        out = []
        for d in dets:
            fam = self.family(d.tag)
            best, bd = None, 1e18
            for t in self.tracks:
                if t['fam'] != fam or t['seen']:
                    continue
                dist = math.hypot(t['cx'] - d.cx, t['cy'] - d.cy)
                lim = max(mp, 0.6 * max(d.w, d.h)) if not getattr(d, 'anywhere', False) else 1e18
                if dist <= lim and dist < bd:
                    best, bd = t, dist
            if best is None:
                best = {'fam': fam, 'streak': 0, 'miss': 0, 'votes': deque(maxlen=5), 'seen': False}
                self.tracks.append(best)
            best.update(cx=d.cx, cy=d.cy, seen=True, miss=0)
            best['streak'] += 1
            best['votes'].append(d.tag)
            tag = self._voted(best['votes'])
            if best['streak'] >= self.need(tag):
                d.tag = tag
                out.append(d)
        for t in list(self.tracks):
            if not t['seen']:
                t['streak'] = 0
                t['miss'] += 1
                if t['miss'] > self.expire:
                    self.tracks.remove(t)
        return out

    @staticmethod
    def _voted(votes):
        specific = [v for v in votes if v != 'SPEED_LIMIT']
        pool = specific if (specific and votes[-1].startswith('SPEED_LIMIT')) else list(votes)
        return Counter(pool).most_common(1)[0][0]


# ------------------------------------------------------------------------------------------------ drawing
_COL = {'STOP': (0, 0, 255), 'SPEED': (0, 165, 255), 'LIGHT': (255, 0, 255)}
_LCOL = {'TRAFFIC_LIGHT_RED': (0, 0, 255), 'TRAFFIC_LIGHT_AMBER': (0, 255, 255), 'TRAFFIC_LIGHT_GREEN': (0, 255, 0)}


def draw(annotated, dets, rejects, cfg):
    if annotated is None:
        return
    if cfg.sign_annotate_rejects:
        for r in rejects[:12]:
            x, y = int(r.cx - r.w / 2), int(r.cy - r.h / 2)
            cv2.rectangle(annotated, (x, y), (x + int(r.w), y + int(r.h)), (150, 150, 150), 1)
            cv2.putText(annotated, f'x {r.reason}', (x, max(y - 3, 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (150, 150, 150), 1)
    for d in dets:
        col = _LCOL.get(d.tag, _COL.get(d.kind, (255, 255, 255)))
        if d.outline is not None:
            cv2.polylines(annotated, [np.asarray(d.outline, np.int32).reshape(-1, 1, 2)], True, col, 2)
        label = d.tag.replace('TRAFFIC_LIGHT_', 'LIGHT ').replace('_SIGN', '').replace('SPEED_LIMIT', 'SPEED')
        cv2.putText(annotated, f'{label} {d.score:.2f} {d.true_dist_m:.1f}m', (int(d.cx - d.w / 2), max(int(d.cy - d.h / 2) - 5, 12)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)
