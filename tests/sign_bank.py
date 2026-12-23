"""Deterministic bank of generated sign / lamp frames for the OpenCV sign detector (tests/test_sign_detect.py, CLI report below).

Objects (STOP signs, speed-limit signs 20/30/50 in several fonts and ring widths, traffic lights with different housings) and negatives
(cones, crates, payload, tape, clothing blobs, lamps without housing, brake-light pairs) are drawn with OpenCV onto REAL sim background
frames (tests/data/signs/bg_*.jpg). Variation: distance (sign 15-255 px), rotation +-15 deg, yaw tilt +-30 deg, brightness / contrast /
white balance / saturation / gamma, blur, noise, JPEG, pole through the face, partial occlusion up to 20 %, several signs per frame,
signs + lamp together. Everything comes from numpy RandomState(seed): a seed always gives the same frame.
Seeds < 1000 are the TRAIN split (thresholds were tuned on these), seeds >= 1000 the TEST split.

CLI:  python3 tests/sign_bank.py [--split train|test] [--n 300]     prints recall / false-positive tables.
"""
import argparse
import math
import os
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, 'src', 'igvc_perception'))
from igvc_perception import sign_detect as sd   # noqa: E402

W, H = 640, 360
FX, PITCH, CAMZ = 453.4, 0.08, 0.40
RED_CUT, LIGHT_CUT = 320, 242          # ground_row(1.0 m) and ground_row(1.82 m) of the sim camera
TEX = os.path.join(ROOT, 'src', 'igvc_simulation', 'textures')
BGS = sorted(f for f in os.listdir(os.path.join(HERE, 'data', 'signs')) if f.startswith('bg_'))
FONTS = (cv2.FONT_HERSHEY_SIMPLEX, cv2.FONT_HERSHEY_DUPLEX, cv2.FONT_HERSHEY_TRIPLEX, cv2.FONT_HERSHEY_COMPLEX, cv2.FONT_HERSHEY_PLAIN,
         cv2.FONT_HERSHEY_SIMPLEX | cv2.FONT_ITALIC, cv2.FONT_HERSHEY_COMPLEX_SMALL)
_bg_cache = {}


def bg_frame(name):
    if name not in _bg_cache:
        _bg_cache[name] = cv2.imread(os.path.join(HERE, 'data', 'signs', name))
    return _bg_cache[name].copy()


def hsv2bgr(h, s, v):
    return tuple(int(c) for c in cv2.cvtColor(np.uint8([[[h, s, v]]]), cv2.COLOR_HSV2BGR)[0, 0])


def red_colour(rng, dark_ok=True, dark=(50, 75)):
    h = int(rng.choice([rng.randint(0, 9), rng.randint(172, 180)]))
    v = int(rng.randint(*dark)) if (dark_ok and rng.rand() < 0.35) else int(rng.randint(110, 250))
    return hsv2bgr(h % 180, int(rng.randint(190, 256)), v), v


# ---------------------------------------------------------------------------------------------------- sprites (S x S canvas)
S = 256


def _canvas():
    return np.zeros((S, S, 3), np.uint8), np.zeros((S, S), np.uint8)


def stop_sprite(rng):
    img, a = _canvas()
    if rng.rand() < 0.3 and os.path.exists(os.path.join(TEX, 'sign_stop.png')):          # the sim texture (square, white margin)
        t = cv2.resize(cv2.imread(os.path.join(TEX, 'sign_stop.png')), (S, S), interpolation=cv2.INTER_AREA)
        k = rng.uniform(0.25, 1.0)
        img[:] = np.clip(t.astype(np.float32) * k, 0, 255).astype(np.uint8)
        a[:] = 255
        oct_mask = np.zeros((S, S), np.uint8)
        pts = np.array([[S / 2 + 118 * math.cos(math.radians(22.5 + 45 * i)), S / 2 + 118 * math.sin(math.radians(22.5 + 45 * i))] for i in range(8)])
        cv2.fillConvexPoly(oct_mask, pts.astype(np.int32), 255)
        return img, a, oct_mask
    col, v = red_colour(rng)
    R = 124
    pts = np.array([[S / 2 + R * math.cos(math.radians(22.5 + 45 * i)), S / 2 + R * math.sin(math.radians(22.5 + 45 * i))] for i in range(8)], np.int32)
    if rng.rand() < 0.4:                                                                    # grey / white backing plate (sim style)
        gv = int(rng.randint(70, 230))
        img[:] = (gv, gv, gv)
        a[:] = 255
    cv2.fillConvexPoly(img, pts, col)
    cv2.fillConvexPoly(a, pts, 255)
    oct_mask = np.zeros((S, S), np.uint8)
    cv2.fillConvexPoly(oct_mask, pts, 255)
    if rng.rand() < 0.5:                                                                    # white border line
        inner = (pts - S // 2) * 0.88 + S // 2
        cv2.polylines(img, [inner.astype(np.int32)], True, (235, 235, 235) if v > 100 else (70, 70, 80), int(rng.randint(3, 8)))
    font = FONTS[rng.randint(0, 4)]
    letters = (235, 235, 235) if v > 100 else (int(rng.randint(48, 70)),) * 3
    sc = 3.2 if font != cv2.FONT_HERSHEY_COMPLEX else 2.6
    (tw, th), _ = cv2.getTextSize('STOP', font, sc, 8)
    sc *= 0.66 * S / tw
    th_ = int(rng.randint(5, 10))
    (tw, th), _ = cv2.getTextSize('STOP', font, sc, th_)
    cv2.putText(img, 'STOP', (int(S / 2 - tw / 2), int(S / 2 + th / 2)), font, sc, letters, th_, cv2.LINE_AA)
    return img, a, oct_mask


def speed_sprite(label, rng):
    img, a = _canvas()
    use_tex = rng.rand() < 0.35 and os.path.exists(os.path.join(TEX, 'sign_speed_%s.png' % label))
    if use_tex:
        t = cv2.resize(cv2.imread(os.path.join(TEX, 'sign_speed_%s.png' % label)), (S, S), interpolation=cv2.INTER_AREA)
        k = rng.uniform(0.3, 1.0)
        img[:] = np.clip(t.astype(np.float32) * k, 0, 255).astype(np.uint8)
        a[:] = 255
        m = np.zeros((S, S), np.uint8)
        cv2.circle(m, (S // 2, S // 2), 122, 255, -1)
        return img, a, m
    col, v = red_colour(rng, dark=(70, 96))      # the sim speed ring renders at V 82-87
    R = 122
    plate = rng.rand() < 0.5
    if plate:
        g = int(rng.randint(80, 240))
        img[:] = (g, g, g)
        a[:] = 255
    cv2.circle(img, (S // 2, S // 2), R, (240, 240, 240) if v > 100 else (int(rng.randint(60, 90)),) * 3, -1)
    cv2.circle(a, (S // 2, S // 2), R, 255, -1)
    thick = int(R * rng.uniform(0.07, 0.16))
    cv2.circle(img, (S // 2, S // 2), R - thick // 2, col, thick)
    font = FONTS[rng.randint(0, len(FONTS))]
    sc = 5.0
    th_ = int(rng.randint(5, 12)) if font not in (cv2.FONT_HERSHEY_PLAIN,) else int(rng.randint(3, 6))
    (tw, th), _ = cv2.getTextSize(label, font, sc, th_)
    sc *= 0.58 * S / tw
    (tw, th), _ = cv2.getTextSize(label, font, sc, th_)
    ink = (int(rng.randint(10, 50)),) * 3
    cv2.putText(img, label, (int(S / 2 - tw / 2), int(S / 2 + th / 2)), font, sc, ink, th_, cv2.LINE_AA)
    m = np.zeros((S, S), np.uint8)
    cv2.circle(m, (S // 2, S // 2), R, 255, -1)
    return img, a, m


LENS = {'red': (0, 255, 255), 'amber': (22, 255, 255), 'green': (62, 220, 255)}   # HSV of a lit lens


def light_sprite(state, rng):
    """Housing drawn in a S x S canvas; lens diameter L = S / 4.4. Returns (img, alpha, lit-lens mask)."""
    img, a = _canvas()
    L = int(S / 4.4)
    kind = rng.choice(['v3', 'v3', 'v3', 'h3', 'v1', 'v2'])
    n = {'v3': 3, 'h3': 3, 'v1': 1, 'v2': 2}[kind]
    slot_of = {'red': 0, 'amber': 1, 'green': 2}[state]
    if n == 2:
        slot = 0 if state == 'red' else 1
    elif n == 1:
        slot = 0
    else:
        slot = slot_of
    hv = int(rng.randint(8, 60))
    hcol = (hv, hv, hv + int(rng.randint(0, 6)))
    pitch_ = L * rng.uniform(1.0, 1.15)
    along = n * pitch_ + 0.35 * L
    cross = L * rng.uniform(1.45, 1.8)
    cx0 = cy0 = S // 2
    horiz = kind == 'h3'
    x0, x1 = (cx0 - along / 2, cx0 + along / 2) if horiz else (cx0 - cross / 2, cx0 + cross / 2)
    y0, y1 = (cy0 - cross / 2, cy0 + cross / 2) if horiz else (cy0 - along / 2, cy0 + along / 2)
    rr = rng.rand() < 0.4
    if rr:
        cv2.rectangle(img, (int(x0), int(y0)), (int(x1), int(y1)), hcol, -1)
    else:
        cv2.rectangle(img, (int(x0), int(y0)), (int(x1), int(y1)), hcol, -1)
        cv2.rectangle(img, (int(x0) + 2, int(y0) + 2), (int(x1) - 2, int(y1) - 2), tuple(c + 8 for c in hcol), 2)
    cv2.rectangle(a, (int(x0), int(y0)), (int(x1), int(y1)), 255, -1)
    lit = np.zeros((S, S), np.uint8)
    lens_d = L * rng.uniform(0.85, 1.0)
    for i in range(n):
        off = (-along / 2 + 0.175 * L + (i + 0.5) * pitch_)
        c = (int(cx0 + off), cy0) if horiz else (cx0, int(cy0 + off))
        if i == slot:
            hh, ss, vv = LENS[state]
            colr = hsv2bgr(hh, int(rng.randint(170, 256)) if state != 'green' else int(rng.randint(150, 256)), int(rng.randint(200, 256)))
            cv2.circle(img, c, int(lens_d / 2), colr, -1)
            cv2.circle(img, c, int(lens_d / 5), (235, 245, 245), -1) if rng.rand() < 0.5 else None
            cv2.circle(lit, c, int(lens_d / 2), 255, -1)
        else:
            hh, ss, vv = [LENS['red'], LENS['amber'], LENS['green']][i % 3]
            cv2.circle(img, c, int(lens_d / 2), hsv2bgr(hh, 200, int(rng.randint(12, 55))), -1)
    global LAST_LIGHT_KIND
    LAST_LIGHT_KIND = kind
    return img, a, lit


LAST_LIGHT_KIND = 'v3'    # housing kind of the last light_sprite: only 'v3' (vertical, 3 lamps) is a traffic SIGNAL (Block 1, 2026-12-23)


# ---------------------------------------------------------------------------------------------------- negatives
def neg_sprite(kind, rng):
    img, a = _canvas()
    m = np.zeros((S, S), np.uint8)
    if kind == 'cone':
        col = hsv2bgr(int(rng.choice([rng.randint(0, 8), rng.randint(8, 20)])), 230, int(rng.randint(120, 250)))
        pts = np.array([[S // 2, 10], [S // 2 + 70, S - 20], [S // 2 - 70, S - 20]], np.int32)
        cv2.fillConvexPoly(img, pts, col)
        cv2.fillConvexPoly(a, pts, 255)
        cv2.rectangle(img, (S // 2 - 60, 150), (S // 2 + 60, 185), (240, 240, 240), -1)
        cv2.rectangle(img, (S // 2 - 85, S - 22), (S // 2 + 85, S - 5), col, -1)
        cv2.rectangle(a, (S // 2 - 85, S - 22), (S // 2 + 85, S - 5), 255, -1)
    elif kind in ('crate_red', 'crate_orange'):
        hh = rng.randint(0, 8) if kind == 'crate_red' else rng.randint(9, 20)
        col = hsv2bgr(int(hh), int(rng.randint(180, 256)), int(rng.randint(90, 240)))
        w_, h_ = int(S * rng.uniform(0.7, 1.0)), int(S * rng.uniform(0.6, 0.95))
        x0, y0 = (S - w_) // 2, (S - h_) // 2
        cv2.rectangle(img, (x0, y0), (x0 + w_, y0 + h_), col, -1)
        cv2.rectangle(a, (x0, y0), (x0 + w_, y0 + h_), 255, -1)
        dk = tuple(int(c * 0.6) for c in col)
        cv2.rectangle(img, (x0, y0), (x0 + w_, y0 + h_), dk, 8)
        for yy in range(y0 + 40, y0 + h_, 40):
            cv2.line(img, (x0, yy), (x0 + w_, yy), dk, 4)
    elif kind == 'payload':
        col, _ = red_colour(rng, dark_ok=False)
        w_, h_ = int(S * 0.58), S - 20
        x0 = (S - w_) // 2
        for i in range(w_):
            k = 0.65 + 0.35 * math.cos((i / w_ - 0.5) * math.pi)
            cv2.line(img, (x0 + i, 10), (x0 + i, 10 + h_), tuple(int(c * k) for c in col), 1)
        a[10:10 + h_, x0:x0 + w_] = 255
    elif kind == 'tape':
        col = (30, 200, 230) if rng.rand() < 0.5 else (230, 230, 225)
        cv2.rectangle(img, (0, S // 2 - 14), (S, S // 2 + 14), col, -1)
        cv2.rectangle(a, (0, S // 2 - 14), (S, S // 2 + 14), 255, -1)
    elif kind == 'clothing':
        col, _ = red_colour(rng)
        pts = []
        for i in range(14):
            ang = 2 * math.pi * i / 14
            rr = S * 0.45 * rng.uniform(0.55, 1.0)
            pts.append([S / 2 + rr * math.cos(ang) * 1.1, S / 2 + rr * math.sin(ang)])
        pts = np.array(pts, np.int32)
        cv2.fillPoly(img, [pts], col)
        cv2.fillPoly(a, [pts], 255)
        for _ in range(4):
            p0 = pts[rng.randint(0, 14)]
            cv2.line(img, tuple(int(q) for q in p0), (S // 2, S // 2), tuple(int(c * 0.65) for c in col), 5)
    elif kind in ('lamp_red', 'lamp_green', 'lamp_amber'):
        st = kind.split('_')[1]
        hh, ss, vv = LENS[st]
        cv2.circle(img, (S // 2, S // 2), 90, hsv2bgr(hh, int(rng.randint(170, 256)), int(rng.randint(200, 256))), -1)
        cv2.circle(a, (S // 2, S // 2), 90, 255, -1)
    elif kind == 'brake_pair':
        hv = int(rng.randint(10, 50))
        bar = rng.rand() < 0.6
        L = 70
        if bar:
            cv2.rectangle(img, (10, S // 2 - int(L * 0.8)), (S - 10, S // 2 + int(L * 0.8)), (hv, hv, hv), -1)
            cv2.rectangle(a, (10, S // 2 - int(L * 0.8)), (S - 10, S // 2 + int(L * 0.8)), 255, -1)
        for cx_ in (S // 2 - 80, S // 2 + 80):
            cv2.circle(img, (cx_, S // 2), L // 2, hsv2bgr(2, 240, 240), -1)
            cv2.circle(a, (cx_, S // 2), L // 2, 255, -1)
    elif kind == 'rear_car':           # dark body with two red lamps (wide dark housing)
        cv2.rectangle(img, (5, 30), (S - 5, 225), (28, 28, 30), -1)
        cv2.rectangle(a, (5, 30), (S - 5, 225), 255, -1)
        for cx_ in (40, S - 40):
            cv2.circle(img, (cx_, 128), 22, hsv2bgr(3, 240, 235), -1)
    m = a.copy()
    return img, a, m


NEG_KINDS = ('cone', 'crate_red', 'crate_orange', 'payload', 'tape', 'clothing', 'lamp_red', 'lamp_green', 'lamp_amber', 'brake_pair', 'rear_car')


# ---------------------------------------------------------------------------------------------------- compositing
def place(frame, sprite, size_px, centre, yaw, rot, rng, gain=1.0, pole=False, occl=0.0):
    img, a, focus = sprite
    img = img.astype(np.float32)
    if pole:
        pv = float(rng.randint(60, 130))
        x = int(S * rng.uniform(0.44, 0.56)); wd = int(S * rng.uniform(0.04, 0.08))
        img[:, x:x + wd] = pv
        a = a.copy(); a[:, x:x + wd] = 255
    if occl > 0:                                  # an object in front covers a strip along one side of the object (area share = occl)
        a = a.copy()
        ys, xs = np.nonzero(focus)
        if len(xs):
            x0, x1, y0, y1 = xs.min(), xs.max() + 1, ys.min(), ys.max() + 1
            side = rng.randint(0, 4)
            fr = occl * rng.uniform(0.8, 1.2)
            if side == 0:
                a[:, x0:x0 + int((x1 - x0) * fr)] = 0
            elif side == 1:
                a[:, x1 - int((x1 - x0) * fr):x1] = 0
            elif side == 2:
                a[y0:y0 + int((y1 - y0) * fr), :] = 0
            else:
                a[y1 - int((y1 - y0) * fr):y1, :] = 0
    img = np.clip(img * gain, 0, 255).astype(np.uint8)
    c = math.cos(yaw)
    kt = 0.12 * math.sin(yaw)
    half = size_px / 2.0
    quad = np.array([[-half * c, -half * (1 + kt)], [half * c, -half * (1 - kt)], [half * c, half * (1 - kt)], [-half * c, half * (1 + kt)]], np.float32)
    cr, sr = math.cos(rot), math.sin(rot)
    quad = quad @ np.array([[cr, sr], [-sr, cr]], np.float32) + np.array(centre, np.float32)
    src = np.array([[0, 0], [S, 0], [S, S], [0, S]], np.float32)
    M = cv2.getPerspectiveTransform(src, quad)
    wi = cv2.warpPerspective(img, M, (W, H), flags=cv2.INTER_AREA if size_px < S else cv2.INTER_LINEAR)
    wa = cv2.warpPerspective(a, M, (W, H), flags=cv2.INTER_LINEAR).astype(np.float32)[:, :, None] / 255.0
    wf = cv2.warpPerspective(focus, M, (W, H), flags=cv2.INTER_LINEAR)
    frame[:] = (frame.astype(np.float32) * (1 - wa) + wi.astype(np.float32) * wa).astype(np.uint8)
    ys, xs = np.nonzero(wf > 100)
    if len(xs) < 4:
        return None
    return (xs.min(), ys.min(), xs.max() - xs.min() + 1, ys.max() - ys.min() + 1)


def row_for(z, D):
    return H / 2.0 + FX * math.tan(math.atan((CAMZ - z) / D) - PITCH)


def degrade(frame, rng):
    f = frame.astype(np.float32)
    gains = rng.uniform(0.87, 1.13, 3)                                  # white balance of a cheap webcam
    f *= gains
    f = (f - 128) * rng.uniform(0.8, 1.25) + 128 + rng.uniform(-20, 20)
    f = np.clip(f, 0, 255)
    gray = f.mean(axis=2, keepdims=True)
    f = np.clip(gray + (f - gray) * rng.uniform(0.7, 1.2), 0, 255)       # saturation
    f = 255.0 * (f / 255.0) ** rng.uniform(0.85, 1.2)                    # gamma
    out = f.astype(np.uint8)
    sig = rng.uniform(0, 1.5) if rng.rand() < 0.6 else 0
    if sig > 0.3:
        out = cv2.GaussianBlur(out, (0, 0), sig)
    sd_ = rng.uniform(0, 6)
    if sd_ > 0.5:
        out = np.clip(out.astype(np.float32) + rng.randn(*out.shape).astype(np.float32) * sd_, 0, 255).astype(np.uint8)
    q = int(rng.randint(40, 96))
    ok, enc = cv2.imencode('.jpg', out, [cv2.IMWRITE_JPEG_QUALITY, q])
    return cv2.imdecode(enc, cv2.IMREAD_COLOR)


REAL = {'STOP': 0.45, 'SPEED': 0.35, 'LIGHT': 0.15}


def _try_place(frame, boxes, rng, sprite, kind, real_m, D, yaw, z_range, canvas_factor=1.0, pole=False, occl=0.0, rot_max=15.0):
    for _ in range(12):
        size_px = real_m * FX / D * canvas_factor
        cx = rng.uniform(0.12, 0.88) * W
        z = rng.uniform(*z_range)
        cy = row_for(z, D)
        half = size_px / 2.0
        if cy - half < 2 or cx - half < 2 or cx + half > W - 2:
            continue
        if kind != 'LIGHT' and cy + half > RED_CUT - 3 and kind != 'NEG':
            continue
        if cy + half > H - 2:
            continue
        rot = math.radians(rng.uniform(-rot_max, rot_max))
        gain = rng.uniform(0.8, 1.2)
        trial = frame.copy()
        bb = place(trial, sprite, size_px, (cx, cy), yaw, rot, rng, gain=gain, pole=pole, occl=occl)
        if bb is None:
            continue
        pad = 6
        if any(not (bb[0] + bb[2] + pad < o[0] or o[0] + o[2] + pad < bb[0] or bb[1] + bb[3] + pad < o[1] or o[1] + o[3] + pad < bb[1]) for o in boxes):
            continue
        frame[:] = trial
        boxes.append(bb)
        return bb, z
    return None, 0


def make_frame(seed, scenario=None):
    """Returns (frame, gt) with gt = list of dict(kind, tag, bbox, dist, px, group). scenario: stop, speed, light, multi_stop, multi_speed,
    mixed, neg (chosen from the seed when None)."""
    rng = np.random.RandomState(seed)
    scen = scenario or ['stop', 'speed', 'light', 'multi_stop', 'multi_speed', 'mixed', 'neg', 'neg_mixed'][seed % 8]
    frame = bg_frame(BGS[rng.randint(0, len(BGS))])
    gt, boxes = [], []
    non_signals = []

    def add(kind, tag, D, sprite, yaw, z_range, canvas_factor=1.0, pole=False, occl=0.0):
        real = REAL[kind] * rng.uniform(0.9, 1.1)
        bb, z = _try_place(frame, boxes, rng, sprite, kind, real, D, yaw, z_range, canvas_factor, pole, occl)
        if bb is not None:
            gt.append(dict(kind=kind, tag=tag, bbox=bb, dist=D, group='near' if D <= 3.0 else 'far', px=max(bb[2], bb[3]), yaw=math.degrees(yaw)))

    def D_of(lo, hi):
        return float(math.exp(rng.uniform(math.log(lo), math.log(hi))))

    def stop():
        add('STOP', 'STOP_SIGN', D_of(0.8, 8.0), stop_sprite(rng), math.radians(rng.uniform(-30, 30)), (0.2, 1.1), 1.0, rng.rand() < 0.4, rng.choice([0, 0, 0.1, 0.2]))

    def speed():
        lab = ['20', '30', '50'][rng.randint(0, 3)]
        add('SPEED', 'SPEED_LIMIT_' + lab, D_of(0.8, 6.0), speed_sprite(lab, rng), math.radians(rng.uniform(-30, 30)), (0.3, 1.2), 1.0, rng.rand() < 0.5, rng.choice([0, 0, 0.1, 0.2]))

    def light():
        st = ['red', 'amber', 'green'][rng.randint(0, 3)]
        D, sp = D_of(1.2, 9.0), light_sprite(st, rng)
        if LAST_LIGHT_KIND == 'v3':
            add('LIGHT', 'TRAFFIC_LIGHT_' + st.upper(), D, sp, math.radians(rng.uniform(-30, 30)), (0.45, 1.3), 4.4, False, rng.choice([0, 0, 0.1, 0.2]))
        else:      # 1- / 2-lens or horizontal housing: NOT a signal by the Block 1 definition; same random draws as add(), so other frames do not change
            real = REAL['LIGHT'] * rng.uniform(0.9, 1.1)
            yaw, occl = math.radians(rng.uniform(-30, 30)), rng.choice([0, 0, 0.1, 0.2])
            bb, _ = _try_place(frame, boxes, rng, sp, 'LIGHT', real, D, yaw, (0.45, 1.3), 4.4, False, occl)
            if bb is not None:
                non_signals.append(dict(kind='NONSIGNAL', tag=LAST_LIGHT_KIND, bbox=bb))

    if scen == 'stop':
        stop()
    elif scen == 'speed':
        speed()
    elif scen == 'light':
        light()
    elif scen == 'multi_stop':
        for _ in range(rng.randint(2, 4)):
            stop()
    elif scen == 'multi_speed':
        for _ in range(rng.randint(2, 4)):
            speed()
    elif scen == 'mixed':
        light()
        (stop if rng.rand() < 0.5 else speed)()
        if rng.rand() < 0.5:
            (stop if rng.rand() < 0.5 else speed)()
    if scen in ('neg', 'neg_mixed'):
        if scen == 'neg_mixed':
            stop() if rng.rand() < 0.5 else light()
        for _ in range(rng.randint(1, 4)):
            k = NEG_KINDS[rng.randint(0, len(NEG_KINDS))]
            D = D_of(0.8, 7.0)
            real = rng.uniform(0.07, 0.5)
            sp = neg_sprite(k, rng)
            _try_place(frame, boxes, rng, sp, 'NEG', real, D, math.radians(rng.uniform(-25, 25)), (0.0, 1.2), 1.0 if k != 'brake_pair' else 1.4, rot_max=10)
    make_frame.non_signals = non_signals
    return degrade(frame, rng), gt, scen


# ---------------------------------------------------------------------------------------------------- scoring
def match(dets, gt):
    """Returns (tp list of (gt, det), missed gt list, false dets list). A det matches a gt when its centre is inside 0.6 x gt size of the gt centre."""
    used, tps, miss = set(), [], []
    for g in gt:
        gx, gy = g['bbox'][0] + g['bbox'][2] / 2.0, g['bbox'][1] + g['bbox'][3] / 2.0
        lim = 0.6 * max(g['bbox'][2], g['bbox'][3]) + 4
        best, bd = None, 1e9
        for i, d in enumerate(dets):
            if i in used:
                continue
            dd = math.hypot(d.cx - gx, d.cy - gy)
            if dd <= lim and dd < bd and d.kind == g['kind']:
                best, bd = i, dd
        if best is None:
            miss.append(g)
        else:
            used.add(best)
            tps.append((g, dets[best]))
    false = [d for i, d in enumerate(dets) if i not in used]
    return tps, miss, false


def run_split(seeds, cfg=None, verbose=False):
    cfg = cfg or sd.SignConfig()
    stats = {}
    fp = {'STOP': 0, 'SPEED': 0, 'LIGHT': 0}
    neg_frames = neg_bad = 0
    digit = {'ok': 0, 'generic': 0, 'wrong': 0}
    wrong = []
    times = []
    fails = []
    for sd_ in seeds:
        frame, gt, scen = make_frame(sd_)
        t = time.perf_counter()
        dets, _ = sd.detect_signs_and_lights(frame, cfg, FX, PITCH, CAMZ, RED_CUT, LIGHT_CUT)
        times.append((time.perf_counter() - t) * 1000.0)
        tps, miss, false = match(dets, gt)
        for g, d in tps:
            k = (g['kind'], g['group'])
            s = stats.setdefault(k, [0, 0]); s[0] += 1; s[1] += 1
            if g['kind'] == 'LIGHT' and d.tag != g['tag']:
                s[0] -= 1; fails.append((sd_, 'wrong colour', g['tag'], d.tag))
            if g['kind'] == 'SPEED' and g['px'] >= 60:
                if d.tag == g['tag']:
                    digit['ok'] += 1
                elif d.tag == 'SPEED_LIMIT':
                    digit['generic'] += 1
                else:
                    digit['wrong'] += 1; wrong.append((sd_, g['tag'], d.tag, g['px']))
        for g in miss:
            k = (g['kind'], g['group'])
            s = stats.setdefault(k, [0, 0]); s[1] += 1
            fails.append((sd_, 'miss', g['tag'], round(g['dist'], 2), g['px'], round(g['yaw'])))
        for d in false:
            fp[d.kind] += 1
            fails.append((sd_, 'false', d.tag, round(d.cx), round(d.cy), round(d.w)))
        if scen == 'neg':
            neg_frames += 1
            neg_bad += 1 if dets else 0
    return dict(recall={k: (v[0], v[1]) for k, v in stats.items()}, false=fp, neg_frames=neg_frames, neg_frames_with_det=neg_bad, digit=digit,
                wrong_digits=wrong, ms_mean=float(np.mean(times)), ms_max=float(np.max(times)), fails=fails)


def report(res, name):
    print('== %s' % name)
    for k in sorted(res['recall']):
        ok, n = res['recall'][k]
        print('  recall %-6s %-4s %4d / %4d = %5.1f %%' % (k[0], k[1], ok, n, 100.0 * ok / max(1, n)))
    print('  false detections (all frames): ', res['false'])
    print('  negative-only frames with any detection: %d / %d' % (res['neg_frames_with_det'], res['neg_frames']))
    print('  digits (speed signs >= 60 px): ', res['digit'], ' wrong:', res['wrong_digits'][:6])
    print('  detector time per frame: mean %.1f ms, max %.1f ms' % (res['ms_mean'], res['ms_max']))


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--split', default='test')
    ap.add_argument('--n', type=int, default=300)
    ap.add_argument('--fails', type=int, default=25)
    a = ap.parse_args()
    base = 0 if a.split == 'train' else 1000
    r = run_split(range(base, base + a.n))
    report(r, a.split)
    for f in r['fails'][:a.fails]:
        print('   ', f)
