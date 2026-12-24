"""Zone-edge detection on the BOTTOM camera (pure numpy / OpenCV, no ROS). Optional feature, launch arg zone_detect (default off).

NOT a lane and NOT a wall: it only finds a marked boundary (tape or mat edge of the NAV STOP / PARK box) lying ACROSS the floor ahead, as a row
band where most pixels either fall in a set colour range (zone_hsv_low / zone_hsv_high) or differ strongly from the floor colour
(contrast-only fallback; the floor sample is the median colour of the image ROI, kept as a slow average while no edge is visible).
The result is the ground distance ahead of base_link of the NEAREST row of the marked band's far side ("first row met when looking from far to near").
"""
import math

import numpy as np

try:
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None


def row_to_ground_x(v, height_px, hfov_rad, width_px, cam_x, cam_z, pitch_rad):
    """Ground distance (m) ahead of base_link of image row v for a camera at (cam_x, cam_z), nose-down pitch_rad, pinhole from the HORIZONTAL fov.
    None when the ray does not reach the ground."""
    f = (width_px / 2.0) / math.tan(hfov_rad / 2.0)
    ang = pitch_rad + math.atan2(v - (height_px - 1) / 2.0, f)
    if ang <= 1e-3:
        return None
    return cam_x + cam_z / math.tan(ang)


def learn_hsv_range(bgr, floor_lab_dist=25.0, h_pad=12, s_pad=70, v_pad=70):
    """Auto-learn the zone colour from one frame with the marker in view: the pixels that differ most from the median (floor) colour give the
    range. Returns (low, high) as 3-int lists, or None when nothing differs (no marker in view)."""
    lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
    floor = np.median(lab.reshape(-1, 3), axis=0)
    d = np.linalg.norm(lab - floor, axis=2)
    m = d > floor_lab_dist
    if m.sum() < 0.01 * m.size:
        return None
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV).reshape(-1, 3)[m.reshape(-1)]
    med = np.median(hsv, axis=0)
    low = [int(max(0, med[0] - h_pad)), int(max(0, med[1] - s_pad)), int(max(0, med[2] - v_pad))]
    high = [int(min(179, med[0] + h_pad)), int(min(255, med[1] + s_pad)), int(min(255, med[2] + v_pad))]
    return low, high


class ZoneEdgeDetector:
    def __init__(self, hsv_low=None, hsv_high=None, row_fraction=0.55, min_rows=3, contrast_lab=28.0, roi_top=0.15, roi_bottom=0.95,
                 hfov_rad=1.4, cam_x=0.24, cam_z=0.30, pitch_rad=0.611):
        self.hsv_low = None if not hsv_low else np.array(hsv_low, dtype=np.uint8)
        self.hsv_high = None if not hsv_high else np.array(hsv_high, dtype=np.uint8)
        self.row_fraction, self.min_rows, self.contrast_lab = float(row_fraction), int(min_rows), float(contrast_lab)
        self.roi_top, self.roi_bottom = float(roi_top), float(roi_bottom)
        self.hfov, self.cam_x, self.cam_z, self.pitch = float(hfov_rad), float(cam_x), float(cam_z), float(pitch_rad)
        self.floor_lab = None            # running floor colour (L, a, b), updated only from frames without an edge

    def _mask(self, bgr, r0, r1):
        roi = bgr[r0:r1]
        if self.hsv_low is not None and self.hsv_high is not None:
            return cv2.inRange(cv2.cvtColor(roi, cv2.COLOR_BGR2HSV), self.hsv_low, self.hsv_high) > 0, 'colour'
        lab = cv2.cvtColor(roi, cv2.COLOR_BGR2LAB).astype(np.float32)
        if self.floor_lab is None:
            self.floor_lab = np.median(lab.reshape(-1, 3), axis=0)     # first frame: assume floor only
        return np.linalg.norm(lab - self.floor_lab, axis=2) > self.contrast_lab, 'contrast'

    def detect(self, bgr):
        """Returns None (no edge) or dict(row, x_m, mode, fraction): the far-most row of the first marked band, its ground distance x_m, how many
        rows the band has (rows) and the pixel fraction in it."""
        h, w = bgr.shape[:2]
        r0, r1 = int(self.roi_top * h), int(self.roi_bottom * h)
        mask, mode = self._mask(bgr, r0, r1)
        frac = mask.mean(axis=1)
        marked = frac >= self.row_fraction
        # far -> near scan (top row = far): the first run of >= min_rows marked rows is the edge band
        run = 0
        for i, m in enumerate(marked):
            run = run + 1 if m else 0
            if run >= self.min_rows:
                top = i - run + 1
                row = r0 + top
                x = row_to_ground_x(row, h, self.hfov, w, self.cam_x, self.cam_z, self.pitch)
                if x is None:
                    return None
                return {'row': row, 'x_m': x, 'mode': mode, 'rows': run, 'fraction': float(frac[top:i + 1].mean())}
        if mode == 'contrast':
            lab = cv2.cvtColor(bgr[r0:r1], cv2.COLOR_BGR2LAB).astype(np.float32)
            med = np.median(lab.reshape(-1, 3), axis=0)
            self.floor_lab = med if self.floor_lab is None else 0.9 * self.floor_lab + 0.1 * med    # slow floor update, edge-free frames only
        return None
