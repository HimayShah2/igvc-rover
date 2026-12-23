"""Deterministic sign / signal scenes under lighting variants (Block 1, 2026-12-23) for tests/test_sign_signal_lighting.py.

Scenes are drawn with the sprites of tests/sign_bank.py on real sim background frames: STOP sign, traffic signal (vertical 3-lamp housing)
RED / AMBER / GREEN, and the confusion objects (orange cone, orange board, green foliage). Lighting variants act on the WHOLE frame:
brightness, darkness, low contrast, gamma, warm / cool white balance, a shadow band over half of each object, low saturation and a
washed-out broad-daylight look (saturation x0.15, brighter, flatter)."""
import math

import cv2
import numpy as np

import sign_bank as B

VARIANTS = ('base', 'bright', 'dark', 'low_contrast', 'gamma_0.6', 'gamma_1.6', 'warm', 'cool', 'shadow', 'low_sat', 'washed')


def _sat(f, k):
    g = f.mean(axis=2, keepdims=True)
    return g + (f - g) * k


def light_variant(frame, name, boxes=()):
    f = frame.astype(np.float32)
    if name == 'bright':
        f = f * 1.25 + 45
    elif name == 'dark':
        f = f * 0.45
    elif name == 'low_contrast':
        f = (f - 128) * 0.5 + 128
    elif name.startswith('gamma_'):
        f = 255.0 * (np.clip(f, 0, 255) / 255.0) ** float(name.split('_')[1])
    elif name == 'warm':
        f = f * np.array([0.75, 0.95, 1.18], np.float32)          # BGR gains: tungsten-like
    elif name == 'cool':
        f = f * np.array([1.2, 1.02, 0.8], np.float32)            # shade / overcast
    elif name == 'shadow':
        for x, y, w, h in boxes:                                   # a shadow band over the left half of every object (and beyond)
            x0, x1 = max(0, int(x - 0.3 * w)), int(x + 0.5 * w)
            f[max(0, int(y - h)):int(y + 2 * h), x0:x1] *= 0.45
    elif name == 'low_sat':
        f = _sat(f, 0.35)
    elif name == 'washed':
        f = _sat(f, 0.15) * 0.85 + 60
    out = np.clip(f, 0, 255).astype(np.uint8)
    ok, enc = cv2.imencode('.jpg', out, [cv2.IMWRITE_JPEG_QUALITY, 85])
    return cv2.imdecode(enc, cv2.IMREAD_COLOR)


def _v3_light(state, seed=0):
    """light_sprite with a vertical 3-lamp housing (the only kind that is a signal)."""
    s = seed
    while True:
        rng = np.random.RandomState(s)
        sp = B.light_sprite(state, rng)
        if B.LAST_LIGHT_KIND == 'v3':
            return sp, rng
        s += 1000


def _put(frame, sprite, real_m, D, cx, z, canvas=1.0, rng=None, pole=False):
    size = real_m * B.FX / D * canvas
    cy = B.row_for(z, D)
    return B.place(frame, sprite, size, (cx, cy), 0.0, 0.0, rng or np.random.RandomState(0), pole=pole)


def _foliage(frame, rng, n=14, y_max=230):
    """Green foliage blobs with bright highlights in the sign band (a GREEN lamp is not a green background)."""
    for _ in range(n):
        c = (int(rng.randint(0, B.W)), int(rng.randint(10, y_max)))
        ax = (int(rng.randint(15, 60)), int(rng.randint(10, 40)))
        col = B.hsv2bgr(int(rng.randint(40, 80)), int(rng.randint(120, 230)), int(rng.randint(60, 200)))
        cv2.ellipse(frame, c, ax, float(rng.randint(0, 180)), 0, 360, col, -1)
        if rng.rand() < 0.6:
            cv2.circle(frame, (c[0] + int(rng.randint(-8, 8)), c[1] + int(rng.randint(-6, 6))), int(rng.randint(3, 7)),
                       B.hsv2bgr(int(rng.randint(45, 70)), int(rng.randint(150, 255)), 255), -1)


def scene(kind, seed=0):
    """(frame, expected tags, object boxes). kind: stop, red, amber, green, stop_and_red, red_alone, amber_and_orange, orange_only,
    green_on_foliage, foliage_only."""
    rng = np.random.RandomState(seed)
    frame = B.bg_frame(B.BGS[seed % len(B.BGS)])
    boxes, exp = [], []
    D_sign, D_light = (1.6, 2.4)[seed % 2], (2.0, 3.0)[seed % 2]
    if kind in ('foliage_only', 'green_on_foliage'):
        _foliage(frame, rng)
    if kind in ('stop', 'stop_and_red'):
        boxes.append(_put(frame, B.stop_sprite(rng), 0.45, D_sign, 190 + 20 * seed, 0.75, rng=rng, pole=True))
        exp.append('STOP_SIGN')
    for st in ('red', 'amber', 'green'):
        if kind in (st, st + '_alone', 'stop_and_' + st, st + '_and_orange', st + '_on_foliage'):
            sp, lr = _v3_light(st, seed)
            boxes.append(_put(frame, sp, 0.15, D_light, 450 - 15 * seed, 0.55, canvas=4.4, rng=lr))
            exp.append('TRAFFIC_LIGHT_' + st.upper())
    if kind in ('amber_and_orange', 'orange_only'):
        for k, x in (('cone', 120), ('crate_orange', 300)):
            boxes.append(_put(frame, B.neg_sprite(k, rng), 0.35, 2.0, x, 0.6 if k == 'crate_orange' else 0.2, rng=rng))
    return frame, sorted(exp), [b for b in boxes if b is not None]


def detect(frame, cfg=None):
    from igvc_perception import sign_detect as sd
    d, _ = sd.detect_signs_and_lights(frame, cfg or sd.SignConfig(), B.FX, B.PITCH, B.CAMZ, B.RED_CUT, B.LIGHT_CUT)
    return sorted(x.tag for x in d)


if __name__ == '__main__':
    import sys
    kinds = sys.argv[1:] or ['stop', 'red', 'amber', 'green', 'stop_and_red', 'amber_and_orange', 'orange_only', 'green_on_foliage', 'foliage_only']
    for k in kinds:
        for v in VARIANTS:
            res = []
            for seed in (0, 1, 2, 3):
                f, exp, bx = scene(k, seed)
                got = detect(light_variant(f, v, bx))
                res.append('ok' if got == exp else f'{got}')
            print(f'{k:18s} {v:13s}', ' '.join(r if r == 'ok' else 'X' for r in res), [r for r in res if r != 'ok'][:2])


def matrix(kinds, variants=VARIANTS, seeds=(0, 1, 2, 3)):
    """{(kind, variant): (hits, n, confusions)}; a confusion = a reported tag that is not in the scene (a STOP read as a lamp, ...)."""
    out = {}
    for k in kinds:
        for v in variants:
            hit = conf = 0
            for seed in seeds:
                f, exp, bx = scene(k, seed)
                got = detect(light_variant(f, v, bx))
                hit += sum(1 for t in exp if t in got)
                conf += sum(1 for t in got if t not in exp)
            out[(k, v)] = (hit, len(seeds) * len(scene(k, 0)[1]), conf)
    return out
