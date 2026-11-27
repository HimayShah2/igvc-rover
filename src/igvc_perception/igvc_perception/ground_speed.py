"""Camera ground speed from phase correlation of bird's-eye (floor-plane) frames. No ROS imports.

The floor is a known plane (camera height / pitch known), so a shift in the bird's-eye image is a shift in metres.
Rows run far -> near, so floor texture moving DOWN the image means the rover moves FORWARD; columns run left -> right,
so texture moving RIGHT means the rover moves LEFT (+y).

Method (each frame):
  1. Reference = the stored frame whose age is closest to the gap that gives about `target_px` of image shift at the last
     measured speed (short gap when fast, long gap when slow), limited to [min_gap, max_gap] and to `max_rot` of yaw change.
  2. If the yaw of both frames is known (IMU), the reference is rotated about the rover origin into the current heading,
     so a turn leaves only a translation between the two images.
  3. Coarse phase correlation, then the reference is shifted by the coarse result and correlated again: the second
     (residual) shift is below one pixel, where the sub-pixel peak has no window bias. Total = coarse + residual.
     (A single phase correlation under-reads a large shift: the Hanning window pulls the peak toward zero.)
  4. Quality = the residual peak response, set to 0 when the residual is not small (wrong coarse peak), when the far and
     near halves of the window disagree by more than max_split of the shift (floor not planar: ramp edge, kerb, object),
     or when there is too little texture (flat floor: the fusion then uses the motor model).
Pixels outside the camera view (mask) are filled with the image mean so a static black border cannot pull the peak to 0.
"""
import math

import numpy as np
import cv2


class GroundSpeed:
    def __init__(self, res=0.01, min_gap_s=0.06, max_gap_s=0.6, min_std=6.0, max_hist=24, target_px=30.0,
                 max_rot=0.15, x0=None, y0=None, max_residual_px=0.75, max_split=0.12, max_split_trend=0.05, split_alpha=0.3):
        self.res, self.min_gap, self.max_gap, self.min_std = float(res), float(min_gap_s), float(max_gap_s), float(min_std)
        self.target_px, self.max_rot, self.max_residual = float(target_px), float(max_rot), float(max_residual_px)
        self.max_split, self.max_split_trend, self.split_alpha = float(max_split), float(max_split_trend), float(split_alpha)
        self.split_trend = 0.0      # running mean of the SIGNED far-minus-near split (a ramp ahead biases it one way)
        self.win_half = None
        self.last_split = 0.0
        self.hist = []              # (t, float32 gray, yaw or None)
        self.max_hist = int(max_hist)
        self.win = None
        self.mask = None
        self.x0, self.y0 = x0, y0   # ground coordinates (m, base frame) of BEV pixel (col 0, row 0) centre; needed for de-rotation
        self.v_last = 0.0
        self.last_gap = 0.0

    def reset(self):
        self.hist = []
        self.split_trend = 0.0
        self.v_last = 0.0

    def set_geometry(self, x0, y0, valid=None):
        """x0, y0: base-frame coordinates of BEV pixel (0, 0); valid: bool mask of BEV pixels inside the camera view."""
        self.x0, self.y0 = float(x0), float(y0)
        self.mask = None if valid is None else np.asarray(valid, dtype=bool)

    def _prep(self, g):
        g = g.astype(np.float32)
        if self.mask is not None and self.mask.shape == g.shape and not self.mask.all():
            g = g.copy(); g[~self.mask] = float(g[self.mask].mean()) if self.mask.any() else 0.0
        return g - float(g.mean())

    def _rot_matrix(self, dyaw):
        """Affine map (dst pixel -> src pixel) that samples the reference at R(dyaw) * p (rotation about the rover origin)."""
        c, s, r = math.cos(dyaw), math.sin(dyaw), self.res
        dst, src = [], []
        for col, row in ((0.0, 0.0), (100.0, 0.0), (0.0, 100.0)):
            x, y = self.x0 - row * r, self.y0 - col * r
            xr, yr = c * x - s * y, s * x + c * y
            dst.append((col, row)); src.append(((self.y0 - yr) / r, (self.x0 - xr) / r))
        return cv2.getAffineTransform(np.float32(dst), np.float32(src))

    def _pick_ref(self, t, yaw):
        want = self.target_px * self.res / max(abs(self.v_last), 1e-3)
        want = max(self.min_gap, min(self.max_gap, want))
        best = None
        for tt, gg, yy in self.hist[:-1]:
            age = t - tt
            if age < self.min_gap - 1e-6 or age > self.max_gap + 1e-6:
                continue
            if yaw is not None and yy is not None and abs(_wrap(yaw - yy)) > self.max_rot and age > self.min_gap + 1e-6:
                continue
            if best is None or abs(age - want) < abs((t - best[0]) - want):
                best = (tt, gg, yy)
        return best

    def update(self, gray, t, yaw=None):
        """gray: uint8/float BEV image (near region); yaw: IMU yaw (rad) at the frame time, or None.
        Returns (vx_forward, vy_left, quality) or None (no usable reference yet)."""
        g = np.asarray(gray, dtype=np.float32)
        if self.win is None or self.win.shape != g.shape:
            self.win = cv2.createHanningWindow((g.shape[1], g.shape[0]), cv2.CV_32F)
        t = float(t)
        if self.hist and t <= self.hist[-1][0] + 1e-6:
            return None                               # duplicate / out-of-order frame stamp: no new information
        self.hist.append((t, g, None if yaw is None else float(yaw)))
        self.hist = self.hist[-self.max_hist:]
        ref = self._pick_ref(t, yaw)
        if ref is None:
            return None
        valid = self.mask if (self.mask is not None and self.mask.shape == g.shape) else np.ones(g.shape, bool)
        if float(g[valid].std()) < self.min_std or float(ref[1][valid].std()) < self.min_std:
            return (0.0, 0.0, 0.0)                    # no texture: say so, the fusion falls back to the motor model
        dt = t - ref[0]
        a = self._prep(g)
        b = ref[1]
        dyaw = 0.0
        if yaw is not None and ref[2] is not None and self.x0 is not None:
            dyaw = _wrap(yaw - ref[2])
            if abs(dyaw) > 1e-4:
                b = cv2.warpAffine(b, self._rot_matrix(dyaw), (g.shape[1], g.shape[0]), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                                   borderMode=cv2.BORDER_REPLICATE)
        b = self._prep(b)
        (dx, dy), _ = cv2.phaseCorrelate(b, a, self.win)
        shifted = cv2.warpAffine(b, np.float32([[1, 0, dx], [0, 1, dy]]), (g.shape[1], g.shape[0]), flags=cv2.INTER_LINEAR,
                                 borderMode=cv2.BORDER_REPLICATE)
        (rx, ry), resp = cv2.phaseCorrelate(shifted, a, self.win)
        q = float(max(0.0, min(1.0, resp)))
        if math.hypot(rx, ry) > self.max_residual:
            q = 0.0                                   # coarse peak was not the true one: do not trust this sample
        sx, sy = dx + rx, dy + ry
        # planarity check: the far and near halves of the window must move by the same amount. They do not when the
        # floor ahead is not the plane the rover stands on (bottom / top of a ramp, a kerb, an obstacle in view).
        if q > 0.0 and self.max_split > 0.0:
            h2 = g.shape[0] // 2
            if self.win_half is None or self.win_half.shape != (h2, g.shape[1]):
                self.win_half = cv2.createHanningWindow((g.shape[1], h2), cv2.CV_32F)
            (_, ry_far), _ = cv2.phaseCorrelate(shifted[:h2], a[:h2], self.win_half)
            (_, ry_near), _ = cv2.phaseCorrelate(shifted[h2:2 * h2], a[h2:2 * h2], self.win_half)
            signed = (ry_far - ry_near) / max(abs(sy), 4.0)
            self.last_split = abs(signed)
            self.split_trend += self.split_alpha * (signed - self.split_trend)
            if self.last_split > self.max_split or abs(self.split_trend) > self.max_split_trend:
                q = 0.0
        # shift measured in the current heading; rotate back by half the turn to get the mid-interval forward direction
        c, s = math.cos(dyaw / 2.0), math.sin(dyaw / 2.0)
        fwd, left = sy * self.res, sx * self.res
        vx, vy = (c * fwd - s * left) / dt, (s * fwd + c * left) / dt
        self.last_gap = dt
        if q > 0.0:
            self.v_last = vx
        return (vx, vy, q)


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))
