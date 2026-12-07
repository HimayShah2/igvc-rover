"""Synthetic checkerboard renderer for the camera calibration tests: a known camera (K, distortion, pose) looks at a flat 10 x 7 square board."""
import math

import cv2
import numpy as np

SQ = 0.025


def link_to_optical_R(yaw, pitch, roll):
    """Columns = optical x (right), y (down), z (forward) expressed in base_link. pitch + = nose down, roll right-hand about forward."""
    cz, sz, cy, sy, cx, sx = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Rl = Rz @ Ry @ Rx
    M = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)   # columns: optical x = -y_link, y = -z_link, z = x_link
    return Rl @ M


def camera_Rt(x, y, z, yaw, pitch, roll):
    """p_cam = R p_base + t."""
    Rbo = link_to_optical_R(yaw, pitch, roll)
    C = np.array([x, y, z])
    return Rbo.T, -Rbo.T @ C


class Board:
    """Flat board in the plane z = 0 of the world. squares 10 (along +y, across) x 7 (along x), centre at (cx, cy), white margin, grey floor."""

    def __init__(self, cx, cy, sq=SQ, margin=3):
        self.cx, self.cy, self.sq, self.margin = cx, cy, sq, margin

    def colour(self, X, Y):
        u = (self.cy + 5 * self.sq - Y) / self.sq          # square index along y: 0 at the left edge (+y)
        v = (self.cx + 3.5 * self.sq - X) / self.sq        # along x: 0 at the far edge
        inside = (u >= 0) & (u < 10) & (v >= 0) & (v < 7)
        near = (u >= -self.margin) & (u < 10 + self.margin) & (v >= -self.margin) & (v < 7 + self.margin)
        chk = (np.floor(u).astype(int) + np.floor(v).astype(int)) % 2
        out = np.full(X.shape, 110.0)
        out[near] = 235.0
        out[inside] = np.where(chk[inside] == 0, 25.0, 235.0)
        return out


def render(board, size, K, dist, R, t, blur=0.0, noise=0.0, seed=0):
    w, h = size
    uu, vv = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
    pts = np.stack([uu.ravel(), vv.ravel()], axis=1).reshape(-1, 1, 2)
    n = cv2.undistortPoints(pts, K, dist).reshape(-1, 2)
    d = np.stack([n[:, 0], n[:, 1], np.ones(len(n))], axis=1)           # rays in the camera frame
    Rt = R.T
    C = -Rt @ t
    dw = d @ Rt.T                                                      # ray directions in the world frame
    with np.errstate(divide='ignore', invalid='ignore'):
        s = -C[2] / dw[:, 2]
    X = C[0] + s * dw[:, 0]
    Y = C[1] + s * dw[:, 1]
    hit = (s > 0) & np.isfinite(s)
    img = np.full(len(s), 140.0)                                       # sky / far
    img[hit] = board.colour(X[hit], Y[hit])
    img = img.reshape(h, w).astype(np.float32)
    if blur > 0:
        img = cv2.GaussianBlur(img, (0, 0), blur)
    if noise > 0:
        img = img + np.random.RandomState(seed).normal(0, noise, img.shape).astype(np.float32)
    g = np.clip(img, 0, 255).astype(np.uint8)
    return cv2.cvtColor(g, cv2.COLOR_GRAY2BGR)
