"""Start-of-run camera exposure / colour calibration for the sign and signal detectors (pure: numpy + cv2, no rclpy). Block 1, 2026-12-23.

Same idea as the IMU tilt zeroing (igvc_planning/tilt_zero.py): the first `calib_s` seconds of TOP camera frames are measured once, and
the result is a fixed correction for the whole run:
  * luminance gain to bring the mean luma of the upper / central image (not the floor) to `target_luma`, bounded;
  * white balance gains per channel. Method 'card' when a large near-uniform, low-saturation patch fills the image centre (a white or grey
    card held up in front of the camera at start): its mean is the exact white reference, gains bounded [0.5, 2.0]. Otherwise 'gray_world'
    over the measured region, bounded [0.8, 1.25] (an outdoor scene is not grey on average: blue sky and green grass, so only mild gains).
Per frame, apply() applies the stored correction and then a mild adaptive part: a bounded per-frame gray-world (+-10 % around the stored
gains) and, for a dim frame, a luminance stretch. The detectors still decide on shape and lit-lamp position; this only brings the pixels
back into the range their thresholds were tuned on.
"""
from dataclasses import dataclass, field

import cv2
import numpy as np


@dataclass
class ExposureCorrection:
    gains: tuple = (1.0, 1.0, 1.0)     # B, G, R white-balance gains
    luma_gain: float = 1.0
    method: str = 'none'               # 'card', 'gray_world' or 'none'
    mean_luma: float = 0.0             # measured during calibration (before correction)
    channel_means: tuple = (0.0, 0.0, 0.0)
    target_luma: float = 110.0
    frames: int = 0

    def summary(self):
        b, g, r = self.gains
        return (f'camera calibration ({self.method}, {self.frames} frames): mean luma {self.mean_luma:.0f} -> gain {self.luma_gain:.2f}, '
                f'white balance B {b:.2f} G {g:.2f} R {r:.2f}')


def region(bgr):
    """Upper and central part of the frame (rows 0..60 %, columns 10..90 %): the floor is left out."""
    h, w = bgr.shape[:2]
    return bgr[:int(0.6 * h), int(0.1 * w):int(0.9 * w)]


def find_card(bgr, min_frac=0.12, max_sat=100, max_std=14.0, min_v=50):
    """Mean BGR of a white / grey reference card in the image centre, or None. The card = the central box (40 % x 40 %), near-uniform
    (V std <= max_std), not strongly coloured (median S <= max_sat: a white card under tungsten light reads S ~90), not dark; it must
    cover >= min_frac of the frame (the central box does)."""
    h, w = bgr.shape[:2]
    c = bgr[int(0.3 * h):int(0.7 * h), int(0.3 * w):int(0.7 * w)]
    if c.size == 0 or (c.shape[0] * c.shape[1]) < min_frac * h * w:
        return None
    hsv = cv2.cvtColor(c, cv2.COLOR_BGR2HSV)
    v = hsv[:, :, 2].astype(np.float32)
    if float(np.median(hsv[:, :, 1])) > max_sat or float(v.std()) > max_std or float(np.median(v)) < min_v:
        return None
    return c.reshape(-1, 3).astype(np.float32).mean(axis=0)


@dataclass
class StartCalibration:
    """Collect frames for calib_s seconds from the first one, then finish() -> ExposureCorrection (also called by add())."""
    calib_s: float = 1.0
    target_luma: float = 110.0
    luma_gain_range: tuple = (1.0, 3.0)    # only lifts dim scenes: darkening a bright day frame (sky ~luma 170) lost the blue P board (Block 4 sim)
    gw_range: tuple = (0.8, 1.25)
    card_range: tuple = (0.5, 2.0)
    _t0: float = None
    _means: list = field(default_factory=list)
    _cards: list = field(default_factory=list)
    result: ExposureCorrection = None

    @property
    def done(self):
        return self.result is not None

    def add(self, t_s, bgr):
        """Feed one frame (BGR) at time t_s. Returns the correction once the window is over, else None."""
        if self.done:
            return self.result
        if self._t0 is None:
            self._t0 = float(t_s)
        reg = region(bgr)
        self._means.append(reg.reshape(-1, 3).astype(np.float32).mean(axis=0))
        card = find_card(bgr)
        if card is not None:
            self._cards.append(card)
        if float(t_s) - self._t0 >= self.calib_s:
            return self.finish()
        return None

    def finish(self):
        if not self._means:
            self.result = ExposureCorrection(target_luma=self.target_luma)
            return self.result
        m = np.mean(self._means, axis=0) + 1e-3
        card_used = len(self._cards) >= max(1, len(self._means) // 2)
        ref = np.mean(self._cards, axis=0) + 1e-3 if card_used else m
        lo, hi = self.card_range if card_used else self.gw_range
        gains = np.clip(ref.mean() / ref, lo, hi)
        luma = float(0.114 * m[0] + 0.587 * m[1] + 0.299 * m[2])
        corrected = float(0.114 * m[0] * gains[0] + 0.587 * m[1] * gains[1] + 0.299 * m[2] * gains[2])
        lg = float(np.clip(self.target_luma / max(corrected, 1.0), *self.luma_gain_range))
        self.result = ExposureCorrection(tuple(float(g) for g in gains), lg, 'card' if card_used else 'gray_world', luma,
                                         tuple(float(v) for v in m), self.target_luma, len(self._means))
        return self.result


def apply(bgr, corr, adaptive=True, frame_gw_tol=0.10, dim_p99=150.0, max_stretch=2.0):
    """Stored correction, then (adaptive) a per-frame gray-world within +-frame_gw_tol of the stored gains and a luminance stretch when the
    99th percentile of the region is below dim_p99. Returns a new uint8 BGR frame (the input is not changed)."""
    if corr is None:
        return bgr
    g = np.asarray(corr.gains, np.float32) * float(corr.luma_gain)
    if adaptive:
        sub = region(bgr)[::4, ::4].reshape(-1, 3).astype(np.float32)
        fm = sub.mean(axis=0) * g + 1e-3
        fg = np.clip(fm.mean() / fm, 1.0 - frame_gw_tol, 1.0 + frame_gw_tol)
        g = g * fg
        p99 = float(np.percentile((sub * g).max(axis=1), 99)) if len(sub) else 255.0
        if p99 < dim_p99:
            g = g * min(max_stretch, 230.0 / max(p99, 1.0))
    if np.allclose(g, 1.0, atol=1e-3):
        return bgr
    return np.clip(bgr.astype(np.float32) * g, 0, 255).astype(np.uint8)
