"""Camera calibration maths (pure numpy + OpenCV, no ROS).

Used by tools/calibration/camera_intrinsics.py and camera_mount.py, and by lane_geometry.GroundProjector (optional undistortion).

Conventions (REP 103): base_link x forward, y left, z up. camera_link has the same axes; `pitch` is positive NOSE DOWN (as in
robot_geometry.yaml camera_pitch), `roll` is a right-hand rotation about the forward axis, `yaw` is positive to the left.
The image has u right, v down. OpenCV optical frame: x right, y down, z forward.
"""
import math
import os

import numpy as np

try:
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None
try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None


# ======================================================================================= intrinsics file
class Intrinsics:
    """Pinhole + plumb_bob distortion for one image size."""

    def __init__(self, width, height, fx, fy, cx, cy, dist=None, name=''):
        self.w, self.h = int(width), int(height)
        self.fx, self.fy, self.cx, self.cy = float(fx), float(fy), float(cx), float(cy)
        self.dist = np.zeros(5) if dist is None else np.asarray(dist, dtype=np.float64).reshape(-1)
        self.name = name

    @property
    def K(self):
        return np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1.0]])

    def scaled(self, width, height):
        """The same camera at another image size (same field of view: a resized or cropped-by-scale frame)."""
        if int(width) == self.w and int(height) == self.h:
            return self
        sx, sy = width / float(self.w), height / float(self.h)
        return Intrinsics(width, height, self.fx * sx, self.fy * sy, self.cx * sx, self.cy * sy, self.dist, self.name)

    def has_distortion(self):
        return bool(np.any(np.abs(self.dist) > 1e-12))

    def undistort_pixels(self, uv):
        """Raw pixels (N,2) -> ideal pinhole pixels (N,2) with the same K."""
        uv = np.asarray(uv, dtype=np.float64).reshape(-1, 1, 2)
        if not self.has_distortion():
            return uv.reshape(-1, 2)
        out = cv2.undistortPoints(uv, self.K, self.dist, P=self.K)
        return out.reshape(-1, 2)

    def distort_pixels(self, uv):
        """Ideal pinhole pixels (N,2) -> raw pixels (N,2)."""
        uv = np.asarray(uv, dtype=np.float64).reshape(-1, 2)
        if not self.has_distortion():
            return uv
        xn = (uv[:, 0] - self.cx) / self.fx
        yn = (uv[:, 1] - self.cy) / self.fy
        pts = np.stack([xn, yn, np.ones_like(xn)], axis=1).reshape(-1, 1, 3)
        out, _ = cv2.projectPoints(pts, np.zeros(3), np.zeros(3), self.K, self.dist)
        return out.reshape(-1, 2)


def camera_info_dict(name, intr, rms=None, extra=None):
    """A dict that is a valid camera_info YAML (camera_info_manager layout) plus an `igvc` block with the measured numbers."""
    K = intr.K
    P = np.hstack([K, np.zeros((3, 1))])
    d = {
        'image_width': intr.w, 'image_height': intr.h, 'camera_name': name,
        'camera_matrix': {'rows': 3, 'cols': 3, 'data': [float(x) for x in K.reshape(-1)]},
        'distortion_model': 'plumb_bob',
        'distortion_coefficients': {'rows': 1, 'cols': int(intr.dist.size), 'data': [float(x) for x in intr.dist]},
        'rectification_matrix': {'rows': 3, 'cols': 3, 'data': [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]},
        'projection_matrix': {'rows': 3, 'cols': 4, 'data': [float(x) for x in P.reshape(-1)]},
    }
    ig = {}
    if rms is not None:
        ig['rms_reprojection_px'] = float(rms)
    ig.update(extra or {})
    if ig:
        d['igvc'] = ig
    return d


def save_intrinsics(path, name, intr, rms=None, extra=None):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, 'w') as f:
        yaml.safe_dump(camera_info_dict(name, intr, rms, extra), f, sort_keys=False)
    return path


def load_intrinsics(path):
    """Read a camera_info YAML written by save_intrinsics (or by the ROS camera_calibration package)."""
    with open(path) as f:
        d = yaml.safe_load(f)
    K = d['camera_matrix']['data']
    dist = d.get('distortion_coefficients', {}).get('data', [0, 0, 0, 0, 0])
    return Intrinsics(d['image_width'], d['image_height'], K[0], K[4], K[2], K[5], dist, d.get('camera_name', ''))


# ======================================================================================= checkerboard
def object_points(cols, rows, square_m):
    """Inner-corner grid in the board frame (x along the `cols` direction, y along `rows`, z 0)."""
    g = np.zeros((rows * cols, 3), np.float32)
    g[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * float(square_m)
    return g


def find_board(gray, pattern):
    """Sub-pixel inner corners (N,2) float32 or None. pattern = (cols, rows) of INNER corners."""
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK
    ok, c = cv2.findChessboardCorners(gray, tuple(pattern), flags)
    if not ok:
        ok, c = cv2.findChessboardCorners(gray, tuple(pattern), cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not ok:
            return None
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    c = cv2.cornerSubPix(gray, c, (5, 5), (-1, -1), crit)
    return c.reshape(-1, 2).astype(np.float32)


def to_gray(img):
    return img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


def sharpness(gray, corners):
    """Variance of the Laplacian inside the board box. Blurred frames give a low number."""
    x0, y0 = np.floor(corners.min(axis=0)).astype(int)
    x1, y1 = np.ceil(corners.max(axis=0)).astype(int)
    h, w = gray.shape[:2]
    roi = gray[max(0, y0):min(h, y1 + 1), max(0, x0):min(w, x1 + 1)]
    if roi.size < 16:
        return 0.0
    return float(cv2.Laplacian(roi, cv2.CV_64F).var())


def descriptor(corners, pattern, size):
    """Pose descriptor of a view: centre (x, y), size, and the two perspective skews. All roughly in [-1, 1]."""
    w, h = size
    cols, rows = pattern
    c = corners.reshape(-1, 2)
    cx, cy = c.mean(axis=0)
    hull = cv2.convexHull(c.astype(np.float32))
    scale = math.sqrt(max(cv2.contourArea(hull), 1.0) / float(w * h))
    first = np.linalg.norm(c[cols - 1] - c[0])
    last = np.linalg.norm(c[-1] - c[-cols])
    left = np.linalg.norm(c[-cols] - c[0])
    right = np.linalg.norm(c[-1] - c[cols - 1])
    skx = (last - first) / max(0.5 * (last + first), 1e-6)
    sky = (right - left) / max(0.5 * (right + left), 1e-6)
    return np.array([cx / w, cy / h, 2.0 * scale, skx, sky])


class ViewCollector:
    """Accepts sharp, DIFFERENT board views and tracks where on the image the board has been (3 x 3 coverage)."""

    def __init__(self, size, pattern, min_sharp=15.0, min_dist=0.07, grid=(3, 3)):
        self.size, self.pattern = tuple(size), tuple(pattern)
        self.min_sharp, self.min_dist, self.grid = float(min_sharp), float(min_dist), grid
        self.views, self.descs = [], []
        self.cover = np.zeros((grid[1], grid[0]), int)       # rows x cols of board-centre hits
        self.rejected = {'no_board': 0, 'blurry': 0, 'duplicate': 0}

    def offer(self, img):
        """(status, corners, detail). status: accepted / no_board / blurry / duplicate."""
        gray = to_gray(img)
        c = find_board(gray, self.pattern)
        if c is None:
            self.rejected['no_board'] += 1
            return 'no_board', None, 0.0
        s = sharpness(gray, c)
        if s < self.min_sharp:
            self.rejected['blurry'] += 1
            return 'blurry', c, s
        d = descriptor(c, self.pattern, self.size)
        if self.descs:
            dist = min(float(np.linalg.norm(d - e)) for e in self.descs)
            if dist < self.min_dist:
                self.rejected['duplicate'] += 1
                return 'duplicate', c, dist
        self.views.append(c)
        self.descs.append(d)
        gx = min(self.grid[0] - 1, max(0, int(d[0] * self.grid[0])))
        gy = min(self.grid[1] - 1, max(0, int(d[1] * self.grid[1])))
        self.cover[gy, gx] += 1
        return 'accepted', c, s

    def coverage_text(self):
        lines = []
        for r in self.cover:
            lines.append('  ' + ' '.join('%2d' % n if n else ' .' for n in r))
        empty = int((self.cover == 0).sum())
        return '\n'.join(lines) + '\n  empty cells: %d of %d' % (empty, self.cover.size)


def draw_preview(img, pattern, corners, status, collector=None, text=''):
    out = img.copy() if img.ndim == 3 else cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    if corners is not None:
        cv2.drawChessboardCorners(out, tuple(pattern), corners.reshape(-1, 1, 2), True)
    h, w = out.shape[:2]
    if collector is not None:
        gw, gh = collector.grid
        for i in range(1, gw):
            cv2.line(out, (i * w // gw, 0), (i * w // gw, h), (90, 90, 90), 1)
        for j in range(1, gh):
            cv2.line(out, (0, j * h // gh), (w, j * h // gh), (90, 90, 90), 1)
        for j in range(gh):
            for i in range(gw):
                n = int(collector.cover[j, i])
                cv2.putText(out, str(n), (i * w // gw + 6, j * h // gh + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                            (0, 200, 0) if n else (0, 0, 255), 1, cv2.LINE_AA)
    col = {'accepted': (0, 200, 0), 'no_board': (0, 0, 255), 'blurry': (0, 140, 255), 'duplicate': (0, 200, 255)}.get(status, (255, 255, 255))
    cv2.putText(out, '%s %s' % (status, text), (6, h - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2, cv2.LINE_AA)
    return out


# ======================================================================================= intrinsic calibration
def _view_errors(objp, views, K, dist, rvecs, tvecs):
    errs = []
    for c, r, t in zip(views, rvecs, tvecs):
        p, _ = cv2.projectPoints(objp, r, t, K, dist)
        errs.append(float(np.sqrt(np.mean(np.sum((p.reshape(-1, 2) - c.reshape(-1, 2)) ** 2, axis=1)))))
    return errs


def calibrate(views, size, pattern, square_m, fix_k3=False, prune=True):
    """cv2.calibrateCamera over `views` (list of (N,2) corners). One pruning pass drops views whose own error is an outlier.
    Returns dict: rms, intr (Intrinsics), errors (per used view), used (indices), dropped (indices)."""
    objp = object_points(pattern[0], pattern[1], square_m)
    idx = list(range(len(views)))
    dropped = []
    for _pass in range(2):
        obj = [objp] * len(idx)
        img = [views[i].reshape(-1, 1, 2).astype(np.float32) for i in idx]
        flags = cv2.CALIB_FIX_K3 if fix_k3 else 0
        rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(obj, img, tuple(size), None, None, flags=flags)
        errs = _view_errors(objp, [views[i] for i in idx], K, dist, rvecs, tvecs)
        if not prune or _pass == 1:
            break
        lim = max(1.0, 2.5 * float(np.median(errs)))
        keep = [i for i, e in zip(idx, errs) if e <= lim]
        if len(keep) == len(idx) or len(keep) < 8:
            break
        dropped += [i for i in idx if i not in keep]
        idx = keep
    intr = Intrinsics(size[0], size[1], K[0, 0], K[1, 1], K[0, 2], K[1, 2], dist.reshape(-1))
    return {'rms': float(rms), 'intr': intr, 'errors': errs, 'used': idx, 'dropped': dropped}


def measured_fov(intr):
    """Horizontal, vertical and diagonal field of view in rad, from the undistorted edge rays (so lens distortion is included)."""
    w, h = intr.w, intr.h
    pts = np.array([[0, h / 2.0], [w - 1, h / 2.0], [w / 2.0, 0], [w / 2.0, h - 1], [0, 0], [w - 1, h - 1]], np.float64).reshape(-1, 1, 2)
    n = cv2.undistortPoints(pts, intr.K, intr.dist).reshape(-1, 2) if intr.has_distortion() else \
        np.stack([(pts[:, 0, 0] - intr.cx) / intr.fx, (pts[:, 0, 1] - intr.cy) / intr.fy], axis=1)
    hf = math.atan(n[1, 0]) - math.atan(n[0, 0])
    vf = math.atan(n[3, 1]) - math.atan(n[2, 1])
    a = np.array([n[4, 0], n[4, 1], 1.0]); b = np.array([n[5, 0], n[5, 1], 1.0])
    df = math.acos(float(a @ b / (np.linalg.norm(a) * np.linalg.norm(b))))
    return hf, vf, df


def hfov_for_yaml(intr):
    """The value for robot_geometry.yaml camera_hfov: 2 atan((w / 2) / fx), the same formula GroundProjector uses."""
    return 2.0 * math.atan((intr.w / 2.0) / intr.fx)


# ======================================================================================= mount (board flat on the floor)
def board_ground_points(pattern, square_m, board_x, board_y, flip=False):
    """Board corner positions in base_link (z 0) for the corner order of findChessboardCorners.
    The board lies on the floor, its `cols` direction across the rover (y), its `rows` direction away from it (x). Its inner-corner grid
    is centred on (board_x, board_y). The first detected corner is the FAR LEFT one (image top-left). flip = the 180 degree turned order."""
    cols, rows = pattern
    pts = np.zeros((cols * rows, 3), np.float64)
    k = 0
    for j in range(rows):
        for i in range(cols):
            pts[k] = (board_x + ((rows - 1) / 2.0 - j) * square_m, board_y + ((cols - 1) / 2.0 - i) * square_m, 0.0)
            k += 1
    if flip:
        pts = pts[::-1].copy()
    return pts


def _pose_angles(R, t):
    """From p_cam = R p_base + t (OpenCV optical frame) to the camera_link position and yaw / pitch (nose down +) / roll in base_link."""
    Rt = R.T
    pos = -Rt @ t.reshape(3)
    fwd = Rt[:, 2]
    left = -Rt[:, 0]
    yaw = math.atan2(fwd[1], fwd[0])
    pitch = -math.asin(max(-1.0, min(1.0, fwd[2])))
    cp = max(math.cos(pitch), 1e-6)
    roll = math.asin(max(-1.0, min(1.0, left[2] / cp)))
    return pos, yaw, pitch, roll


def solve_mount(corners, intr, pattern, square_m, board_x, board_y):
    """Camera pose in base_link from one board view. Tries both corner orders and keeps the physical one (camera above the floor,
    looking forward). Returns dict x y z yaw pitch roll (m / rad), rms_px, flip."""
    best = None
    for flip in (False, True):
        P = board_ground_points(pattern, square_m, board_x, board_y, flip)
        img = corners.reshape(-1, 1, 2).astype(np.float64)
        ok, rvec, tvec = cv2.solvePnP(P, img, intr.K, intr.dist, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            ok, rvec, tvec = cv2.solvePnP(P, img, intr.K, intr.dist, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            continue
        rvec, tvec = cv2.solvePnPRefineLM(P, img, intr.K, intr.dist, rvec, tvec)
        proj, _ = cv2.projectPoints(P, rvec, tvec, intr.K, intr.dist)
        rms = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - corners.reshape(-1, 2)) ** 2, axis=1))))
        R, _ = cv2.Rodrigues(rvec)
        pos, yaw, pitch, roll = _pose_angles(R, tvec)
        cand = {'x': float(pos[0]), 'y': float(pos[1]), 'z': float(pos[2]), 'yaw': yaw, 'pitch': pitch, 'roll': roll, 'rms_px': rms, 'flip': flip}
        if pos[2] <= 0.0:
            continue
        if best is None or abs(cand['yaw']) < abs(best['yaw']):
            best = cand
    return best


def ground_errors(corners, projector, pattern, square_m, board_x, board_y, flip):
    """Project every corner pixel with `projector.pixel_to_ground` (the lane estimator's own projector) and compare with the true
    board position. Returns dict with the mean board distance, mean / rms / max error in cm, and the mean signed x / y error in cm."""
    P = board_ground_points(pattern, square_m, board_x, board_y, flip)
    err = []
    for (u, v), p in zip(corners.reshape(-1, 2), P):
        g = projector.pixel_to_ground(float(u), float(v))
        err.append((np.nan, np.nan) if g is None else (g[0] - p[0], g[1] - p[1]))
    e = np.array(err, np.float64)
    bad = int(np.isnan(e[:, 0]).sum())
    e = e[~np.isnan(e[:, 0])]
    if len(e) == 0:
        return {'n': 0, 'bad': bad}
    d = np.hypot(e[:, 0], e[:, 1])
    return {'n': int(len(e)), 'bad': bad, 'dist_m': float(np.mean(P[:, 0])), 'mean_cm': float(d.mean() * 100), 'rms_cm': float(np.sqrt((d ** 2).mean()) * 100),
            'max_cm': float(d.max() * 100), 'bias_x_cm': float(e[:, 0].mean() * 100), 'bias_y_cm': float(e[:, 1].mean() * 100)}
