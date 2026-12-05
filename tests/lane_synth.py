"""Synthetic camera frames for the lane estimator tests: a painted ground seen through the GroundProjector camera model."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_perception', 'igvc_perception'))
from lane_geometry import GroundProjector  # noqa: E402

W, H = 640, 360
GROUNDS = {'green': (60, 120, 50), 'grey': (125, 125, 125), 'dark': (45, 45, 48)}          # RGB
TAPES = {'white': (240, 240, 240), 'yellow': (235, 210, 30), 'red': (200, 30, 30), 'blue': (30, 60, 210), 'orange': (240, 120, 20)}


def ground_grid(gp):
    """(x, y, ok) on the ground for every image pixel."""
    u, v = np.meshgrid(np.arange(W, dtype=np.float64), np.arange(H, dtype=np.float64))
    l, up = -(u - gp.cx) / gp.fx, -(v - gp.cy) / gp.fy
    dx = gp._c + gp._s * up; dz = -gp._s + gp._c * up
    ok = (dz < -1e-9) & (dx > 1e-9)
    t = np.where(ok, -gp.cam[2] / np.where(ok, dz, -1.0), 0.0)
    return gp.cam[0] + t * dx, gp.cam[1] + t * l, ok


def render(gp, ground, tapes=(), patches=(), centre=lambda x: 0.0, half=0.88, tape_w=0.08, lat=0.0, hdg=0.0, noise=3.0, seed=1, shadow=False):
    """Rover at lateral offset `lat` (+ = left of centre) with heading error `hdg` in a lane of half width `half` whose centre
    line is y_c(x) (world, `centre`). tapes = RGB per side (left, right). patches = [(x0, x1, y0, y1, rgb)] in lane coordinates."""
    gx, gy, ok = ground_grid(gp)
    c, s = math.cos(hdg), math.sin(hdg)
    # base frame -> lane frame (rover at y = lat, yaw = hdg): X = x c - y s, Y = lat + x s + y c
    X = gx * c - gy * s; Y = lat + gx * s + gy * c
    d = Y - np.vectorize(centre)(X) if callable(centre) else Y
    img = np.zeros((H, W, 3), np.float32); img[:] = np.array(ground, np.float32)
    for (x0, x1, y0, y1, rgb) in patches:
        m = (X > x0) & (X < x1) & (Y > y0) & (Y < y1); img[m] = rgb
    for sgn, rgb in zip((1, -1), tapes):
        if rgb is None:
            continue
        m = np.abs(d - sgn * half) < tape_w / 2; img[m] = rgb
    if shadow:
        m = (d > -0.5) & (d < 0.5); img[m] *= 0.55
    rng = np.random.default_rng(seed)
    img += rng.normal(0, noise, img.shape)
    img[~ok] = (150, 180, 220)      # sky
    img = np.clip(img, 0, 255).astype(np.uint8)
    return img[:, :, ::-1].copy()    # BGR
