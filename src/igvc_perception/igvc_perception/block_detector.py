"""Camera detector for the 20 x 20 x 20 cm grey concrete blocks (owner 2026-12-20): the LiDAR plane is above them, the LOWER camera must find them.

Pure numpy / cv2, no ROS. NO colour: grey block on grey floor. It uses edges (texture contrast), the ground-plane projection and a height test:
  1. half resolution, grey, blur; Sobel edge magnitude; adaptive threshold (median + k x MAD of the frame, so a textured floor does not trigger);
  2. close the edge map, take the outer contours, keep the bounding boxes;
  3. the box BOTTOM edge lies on the floor: its two corners are projected to the ground (GroundProjector.pixel_to_ground) -> range and WIDTH in m;
     size gate min_w_m .. max_w_m (0.12-0.35: a 0.30 m gate plus the visible SIDE face of the block, which widens the box by up to 0.05 m);
  4. HEIGHT test: the box TOP centre projected onto the ground plane. A flat patch or a tape line ends within a few dm of its bottom edge; the top of a
     block is above the ground plane, so its projection lands far behind (or above the horizon = no hit). Needs a ground depth >= top_gain x width
     (and >= min_top_depth_m) or no ground hit. Flat tape fails the width gate (5 cm) AND this test;
  5. BlockConfirmer: a block counts after `need` hits in the last `frames` frames at about the same place.
Output centre = bottom edge range + half the block depth, in base_link; radius = half diagonal of 0.2 m (0.14).
"""
import math

import numpy as np

try:
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None

BLOCK_SIZE_M = 0.20
BLOCK_RADIUS_M = 0.14


def point_to_pixel(proj, x, y, z):
    """3-D point in the base frame (z above the ground) -> raw pixel (u, v), or None behind the camera."""
    dx, dy, dz = x - proj.cam[0], y - proj.cam[1], z - proj.cam[2]
    f = proj._c * dx - proj._s * dz
    up = proj._s * dx + proj._c * dz
    if f <= 1e-6:
        return None
    return proj.cx - proj.fx * dy / f, proj.cy - proj.fy * up / f


def detect_blocks(gray, proj, scale=0.5, edge_k=4.0, edge_min=18.0, min_w_m=0.12, max_w_m=0.35, x_min=0.5, x_max=2.8,
                  top_gain=1.5, min_top_depth_m=0.45, min_box_px=6):
    """gray: uint8 image (any size the projector was built for, proj.w x proj.h). Returns a list of dict(x, y, r, w, d) in base_link."""
    h0, w0 = gray.shape[:2]
    small = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale != 1.0 else gray
    small = cv2.GaussianBlur(small, (5, 5), 0)
    gx = cv2.Sobel(small, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(small, cv2.CV_32F, 0, 1, ksize=3)
    mag = cv2.magnitude(gx, gy)
    med = float(np.median(mag))
    mad = float(np.median(np.abs(mag - med)))
    thr = max(edge_min, med + edge_k * 1.4826 * mad)
    edges = (mag > thr).astype(np.uint8) * 255
    edges = cv2.morphologyEx(edges, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    cnts, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    inv = 1.0 / scale
    out = []
    for c in cnts:
        x, y, w, h = cv2.boundingRect(c)
        if w < min_box_px or h < min_box_px:
            continue
        u0, u1, vt, vb = x * inv, (x + w) * inv, y * inv, (y + h) * inv
        if vb >= h0 - 3 or u0 <= 2 or u1 >= w0 - 3:           # cut off by the bottom / side of the frame: bottom edge not seen
            continue
        pl, pr = proj.pixel_to_ground(u0, vb), proj.pixel_to_ground(u1, vb)
        if pl is None or pr is None:
            continue
        width = math.hypot(pl[0] - pr[0], pl[1] - pr[1])
        if not (min_w_m <= width <= max_w_m):
            continue
        xb, yb = 0.5 * (pl[0] + pr[0]), 0.5 * (pl[1] + pr[1])
        if not (x_min <= xb <= x_max):
            continue
        top = proj.pixel_to_ground(0.5 * (u0 + u1), max(vt, 0.0))
        if top is not None and (top[0] - xb) < max(min_top_depth_m, top_gain * width):
            continue                                            # the top edge is on the ground plane: flat (tape, mat), not a block
        out.append(dict(x=xb + 0.5 * BLOCK_SIZE_M, y=yb, r=BLOCK_RADIUS_M, w=width, d=xb))
    return out


class BlockConfirmer:
    """Confirm a block after `need` sightings within `frames` frames, each within tol_m of the others (base_link, short gaps between frames)."""

    def __init__(self, frames=3, need=2, tol_m=0.25):
        self.frames, self.need, self.tol = int(frames), int(need), float(tol_m)
        self.hist = []

    def update(self, dets):
        """dets: list of dict from detect_blocks. Returns the confirmed ones (those seen again in the history)."""
        self.hist = (self.hist + [dets])[-self.frames:]
        out = []
        for d in dets:
            n = sum(1 for fr in self.hist if any(math.hypot(d['x'] - e['x'], d['y'] - e['y']) <= self.tol for e in fr))
            if n >= self.need:
                out.append(d)
        return out
