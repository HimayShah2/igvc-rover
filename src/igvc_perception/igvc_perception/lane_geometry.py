"""Ground-plane geometry for the forward camera (pure numpy/cv2, no ROS).

Frames: base frame x forward, y left, z up (REP 103). The camera is mounted at (cam_x, cam_y, cam_z) in that frame and pitched
`pitch` rad nose-down. Image: u right, v down. The ground is the plane z = 0 of the base frame (set `cam_z` to the camera height
above the ground, not above base_link, if those differ).
"""
import math

import numpy as np

try:
    import cv2
except ImportError:  # unit tests of the pure maths do not need cv2
    cv2 = None


class GroundProjector:
    def __init__(self, width=640, height=360, hfov=1.2290, cam_x=0.24, cam_y=0.0, cam_z=0.40, pitch=0.0, intrinsics=None):
        """intrinsics: optional camera_calib.Intrinsics (from camera_intrinsics.py). With it fx, fy, cx, cy come from the calibration (scaled to
        width x height) and the lens distortion is removed in pixel_to_ground and put back in ground_to_pixel (so the bird's-eye remap reads the
        raw image at the right pixels). None = the ideal pinhole from hfov (unchanged behaviour)."""
        self.w, self.h = int(width), int(height)
        self.intr = intrinsics.scaled(self.w, self.h) if intrinsics is not None else None
        if self.intr is not None:
            self.fx, self.fy, self.cx, self.cy = self.intr.fx, self.intr.fy, self.intr.cx, self.intr.cy
        else:
            self.fx = (self.w / 2.0) / math.tan(hfov / 2.0)
            self.fy = self.fx
            self.cx, self.cy = self.w / 2.0, self.h / 2.0
        self.cam = (float(cam_x), float(cam_y), float(cam_z))
        self.pitch = float(pitch)
        self._c, self._s = math.cos(self.pitch), math.sin(self.pitch)

    # ---- pixel -> ground -------------------------------------------------------------------------------------
    def pixel_to_ground(self, u, v):
        """Return (x, y) on the ground in the base frame, or None when the ray does not go down to the ground. (u, v) are raw image pixels."""
        if self.intr is not None and self.intr.has_distortion():
            u, v = self.intr.undistort_pixels([[u, v]])[0]
        f, l, up = 1.0, -(u - self.cx) / self.fx, -(v - self.cy) / self.fy
        dx = self._c * f + self._s * up
        dz = -self._s * f + self._c * up
        if dz >= -1e-9:                     # the ray must go DOWN; it may land behind the camera x (a straight-down camera sees both sides)
            return None
        t = -self.cam[2] / dz
        return (self.cam[0] + t * dx, self.cam[1] + t * l)

    # ---- ground -> pixel (vectorised) ------------------------------------------------------------------------
    def ground_to_pixel(self, x, y):
        x = np.asarray(x, dtype=np.float64); y = np.asarray(y, dtype=np.float64)
        dx, dy, dz = x - self.cam[0], y - self.cam[1], -self.cam[2]
        f = self._c * dx - self._s * dz
        up = self._s * dx + self._c * dz
        with np.errstate(divide='ignore', invalid='ignore'):
            u = self.cx - self.fx * dy / f
            v = self.cy - self.fy * up / f
        if self.intr is not None and self.intr.has_distortion():
            ok = np.isfinite(u) & np.isfinite(v) & (f > 1e-6)
            uv = np.stack([np.where(ok, u, 0.0).reshape(-1), np.where(ok, v, 0.0).reshape(-1)], axis=1)
            d = self.intr.distort_pixels(uv)
            u = np.where(ok, d[:, 0].reshape(u.shape), u)
            v = np.where(ok, d[:, 1].reshape(v.shape), v)
        valid = (f > 1e-6) & (u >= 0) & (u <= self.w - 1) & (v >= 0) & (v <= self.h - 1)
        return u, v, valid

    # ---- bird's-eye view ----------------------------------------------------------------------------------------
    def make_bev(self, x_min=0.7, x_max=4.5, y_half=2.2, res=0.02):
        """Precompute the remap grid. Rows run from far (top) to near (bottom); columns from left (+y) to right (-y)."""
        xs = np.arange(x_max, x_min, -res) + res / 2.0
        ys = np.arange(y_half, -y_half, -res) - res / 2.0
        gx, gy = np.meshgrid(xs, ys, indexing='ij')
        u, v, valid = self.ground_to_pixel(gx, gy)
        self.bev = dict(xs=xs, ys=ys, res=res, map_u=u.astype(np.float32), map_v=v.astype(np.float32), valid=valid)
        return self.bev

    def to_bev(self, bgr):
        b = self.bev
        out = cv2.remap(bgr, b['map_u'], b['map_v'], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        out[~b['valid']] = 0
        return out

    def bev_to_ground(self, col_row):
        """(col, row) pixel in the BEV image -> (x, y) in the base frame."""
        c, r = col_row
        return (self.bev['xs'][0] - r * self.bev['res'], self.bev['ys'][0] - c * self.bev['res'])
