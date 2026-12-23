"""Start-of-run camera calibration (igvc_perception/camera_exposure_calib.py, Block 1 2026-12-23): synthetic dim, warm and cool frames,
the white-card reference, and the sign / signal detector on calibrated frames."""
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'igvc_perception'))
from igvc_perception import camera_exposure_calib as C  # noqa: E402
import lighting_bank as L  # noqa: E402


def calibrate(frames, dt=0.1):
    sc = C.StartCalibration(calib_s=1.0)
    out = None
    for i, f in enumerate(frames):
        out = sc.add(i * dt, f)
    return out or sc.finish()


def luma(f):
    sub = C.region(f).reshape(-1, 3).astype(np.float32).mean(axis=0)
    return 0.114 * sub[0] + 0.587 * sub[1] + 0.299 * sub[2]


def test_camera_calib_window_ends_after_calib_s():
    f = L.scene('stop', 0)[0]
    sc = C.StartCalibration(calib_s=1.0)
    assert sc.add(0.0, f) is None and sc.add(0.5, f) is None and not sc.done
    assert sc.add(1.0, f) is not None and sc.done and sc.result.frames == 3


def test_camera_calib_dim_frames_get_a_luma_gain():
    base = L.scene('red', 1)[0]
    dim = L.light_variant(base, 'dark')
    corr = calibrate([dim] * 12)
    assert corr.method == 'gray_world' and corr.luma_gain > 1.2
    assert abs(luma(C.apply(dim, corr, adaptive=False)) - corr.target_luma) < 12


def test_camera_calib_warm_and_cool_casts_are_reduced():
    base = L.scene('stop', 0)[0]
    for v, ch_hi, ch_lo in (('warm', 2, 0), ('cool', 0, 2)):
        f = L.light_variant(base, v)
        corr = calibrate([f] * 12)
        m0 = C.region(f).reshape(-1, 3).astype(np.float32).mean(axis=0)
        m1 = C.region(C.apply(f, corr, adaptive=False)).reshape(-1, 3).astype(np.float32).mean(axis=0)
        assert m1[ch_hi] / m1[ch_lo] < m0[ch_hi] / m0[ch_lo], v          # the cast is smaller
        assert all(0.8 - 1e-6 <= g <= 1.25 + 1e-6 for g in corr.gains), corr.gains   # gray-world stays mild outdoors


def test_camera_calib_white_card_is_the_exact_reference():
    f = L.light_variant(L.scene('stop', 0)[0], 'warm')
    h, w = f.shape[:2]
    card = f.copy()
    card[int(0.25 * h):int(0.75 * h), int(0.25 * w):int(0.75 * w)] = (150, 190, 235)     # a white card under warm light (BGR)
    corr = calibrate([card] * 12)
    assert corr.method == 'card'
    out = C.apply(card, corr, adaptive=False)[h // 2, w // 2].astype(float)
    assert out.max() - out.min() < 6                                                       # the card comes out grey


def test_camera_calib_signal_in_dim_scene_after_correction():
    """A dim frame (x0.45) with a RED signal: after the start correction the lamp is found and nothing else."""
    f, exp, _ = L.scene('stop_and_red', 1)
    dim = L.light_variant(f, 'dark')
    corr = calibrate([dim] * 12)
    assert L.detect(C.apply(dim, corr)) == exp


def test_camera_calib_none_is_identity():
    f = L.scene('stop', 0)[0]
    assert C.apply(f, None) is f
