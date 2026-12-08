"""Pure helpers of the GUI view tabs (numpy only: no Qt, no rclpy). Everything here is unit-tested in tests/test_tuner_views.py.

Frames (REP 103): x forward, y left, z up. base_link = centre of the wheel axles on the ground. lidar_link = base_link moved lidar_x ahead,
same heading (robot_geometry.yaml). /obstacle_list and /dynamic_obstacles are in lidar_link (dynamic_obstacle_node adds lidar_x to get base_link).
"""
import math
from collections import deque

import numpy as np


# ---------------------------------------------------------------- LiDAR
def scan_to_base_points(ranges, angle_min, angle_increment, range_min, range_max, lidar_x=0.0):
    """LaserScan -> (N, 2) points in base_link. Invalid (nan, inf, out of range) rays are dropped."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(r.size)
    ok = np.isfinite(r) & (r >= max(range_min, 1e-6)) & (r <= range_max)
    return np.stack([lidar_x + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1) if ok.any() else np.zeros((0, 2))


def lidar_circles_to_base(circles, lidar_x):
    """[(x, y, radius)] in lidar_link -> (N, 3) array in base_link."""
    c = np.asarray(circles, dtype=float).reshape(-1, 3)
    c[:, 0] += lidar_x
    return c


def base_to_world(pts, pose):
    """(N, 2) points in base_link -> world. pose = (x, y, yaw)."""
    p = np.asarray(pts, dtype=float).reshape(-1, 2)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.stack([pose[0] + c * p[:, 0] - s * p[:, 1], pose[1] + s * p[:, 0] + c * p[:, 1]], axis=1)


def world_to_base(pts, pose):
    p = np.asarray(pts, dtype=float).reshape(-1, 2) - np.array([pose[0], pose[1]])
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.stack([c * p[:, 0] + s * p[:, 1], -s * p[:, 0] + c * p[:, 1]], axis=1)


def estimate_velocities(prev_world, cur_world, dt, max_match=0.6):
    """Nearest-neighbour velocity of each current point (world frame) against the previous list.
    Returns a list of (vx, vy) or None (no match within max_match). The messages carry no velocity, so this is an estimate."""
    out = []
    prev = np.asarray(prev_world, dtype=float).reshape(-1, 2)
    for p in np.asarray(cur_world, dtype=float).reshape(-1, 2):
        if prev.shape[0] == 0 or dt <= 1e-3:
            out.append(None)
            continue
        d = np.hypot(prev[:, 0] - p[0], prev[:, 1] - p[1])
        i = int(np.argmin(d))
        out.append(((p[0] - prev[i, 0]) / dt, (p[1] - prev[i, 1]) / dt) if d[i] <= max_match else None)
    return out


def range_rings(max_range, step=1.0):
    return [step * k for k in range(1, int(max_range / step) + 1)]


# ---------------------------------------------------------------- map
def occupancy_to_rgb(width, height, data):
    """nav_msgs/OccupancyGrid data (row-major, row 0 = lowest y, -1 unknown, 0..100 occupancy) -> (height, width, 3) uint8 image with
    row 0 at the TOP = highest y (so it can be drawn as it is). Unknown grey, free white, occupied black."""
    g = np.asarray(data, dtype=np.int16).reshape(height, width)
    img = np.empty((height, width, 3), dtype=np.uint8)
    img[:] = 205
    free = (g >= 0) & (g < 50)
    occ = g >= 50
    img[free] = 255
    img[occ] = 0
    return img[::-1].copy()


def pose_at(history, t):
    """Pose (x, y, yaw) whose stamp is nearest to t. history: iterable of (stamp, x, y, yaw). None when empty."""
    best, bd = None, 1e18
    for h in history:
        d = abs(h[0] - t)
        if d < bd:
            best, bd = h, d
    return None if best is None else best[1:4]


class TapeAccumulator:
    """Tape points (base_link, stamped) accumulated in the world frame, one point per grid cell."""

    def __init__(self, cell=0.05, max_cells=30000):
        self.cell, self.max = cell, max_cells
        self.cells = {}

    def add(self, pts_base, pose):
        if pose is None or len(pts_base) == 0:
            return 0
        w = base_to_world(pts_base, pose)
        n = 0
        for x, y in w:
            k = (int(round(x / self.cell)), int(round(y / self.cell)))
            if k not in self.cells:
                if len(self.cells) >= self.max:
                    self.cells.pop(next(iter(self.cells)))
                self.cells[k] = (float(x), float(y))
                n += 1
        return n

    def points(self):
        return np.array(list(self.cells.values()), dtype=float).reshape(-1, 2)


class Trail:
    def __init__(self, min_step=0.05, maxlen=6000):
        self.pts = deque(maxlen=maxlen)
        self.min_step = min_step

    def add(self, x, y):
        if not self.pts or math.hypot(x - self.pts[-1][0], y - self.pts[-1][1]) >= self.min_step:
            self.pts.append((x, y))


# ---------------------------------------------------------------- camera
def project_ground_point(X, Y, cam_x, cam_z, pitch, focal_px, width, height):
    """Pixel (u, v) of the ground point (X ahead, Y left) in base_link for a pinhole camera at (cam_x, 0, cam_z) with nose-down pitch.
    Returns None when the point is behind the image plane."""
    dx, dz = X - cam_x, -cam_z
    zc = dx * math.cos(pitch) - dz * math.sin(pitch)         # along the optical axis
    if zc <= 1e-3:
        return None
    yc = -(dx * math.sin(pitch) + dz * math.cos(pitch))     # image down
    xc = -Y                                                  # image right (REP 103: y is left)
    return width / 2.0 + focal_px * xc / zc, height / 2.0 + focal_px * yc / zc


def lane_guide_pixels(offset, heading, cam_x, cam_z, pitch, focal_px, width, height, d0=0.9, d1=3.0, n=12):
    """Pixels of the lane centre line from /lane_offset_v2 (x = offset, + = rover left of the centre; y = heading error, + = rover points
    left of the lane). The centre line is at lateral Y(d) = -offset - tan(heading) x d in the rover frame."""
    out = []
    for k in range(n + 1):
        d = d0 + (d1 - d0) * k / n
        px = project_ground_point(d, -offset - math.tan(heading) * d, cam_x, cam_z, pitch, focal_px, width, height)
        if px is not None and -width <= px[0] <= 2 * width and -height <= px[1] <= 2 * height:
            out.append(px)
    return out


def image_to_rgb(encoding, width, height, step, data):
    """sensor_msgs/Image -> (h, w, 3) uint8 RGB array. Supports bgr8, rgb8, mono8, bgra8, rgba8. Raises ValueError otherwise."""
    buf = np.frombuffer(bytes(data) if not isinstance(data, (bytes, bytearray, memoryview, np.ndarray)) else data, dtype=np.uint8)
    ch = {'bgr8': 3, 'rgb8': 3, 'mono8': 1, '8UC1': 1, 'bgra8': 4, 'rgba8': 4}.get(encoding)
    if ch is None:
        raise ValueError('image encoding %s is not supported by the viewer' % encoding)
    a = buf.reshape(height, step)[:, :width * ch].reshape(height, width, ch)
    if encoding == 'bgr8':
        return a[:, :, ::-1].copy()
    if encoding == 'rgb8':
        return a.copy()
    if encoding == 'bgra8':
        return a[:, :, 2::-1].copy()
    if encoding == 'rgba8':
        return a[:, :, :3].copy()
    return np.repeat(a, 3, axis=2)


# ---------------------------------------------------------------- generic message tree
def msg_to_tree(msg, max_items=12, max_depth=8, name='msg'):
    """Any ROS 2 message -> a nested list of dicts {name, type, value, children}. Long arrays are cut after max_items.
    Uses get_fields_and_field_types() of the generated Python class, so it works for every message type (also igvc_msgs)."""
    return _node(name, msg, max_items, max_depth, '')


def _scalar_text(v):
    if isinstance(v, float):
        return '%.6g' % v
    if isinstance(v, (bytes, bytearray)):
        return '<%d bytes>' % len(v)
    return str(v)


def _node(name, v, max_items, depth, ftype):
    if hasattr(v, 'get_fields_and_field_types'):
        kids = []
        if depth < 0:
            return {'name': name, 'type': ftype, 'value': '...', 'children': kids}
        for fname, ft in v.get_fields_and_field_types().items():
            kids.append(_node(fname, getattr(v, fname), max_items, depth - 1, ft))
        return {'name': name, 'type': ftype or type(v).__name__, 'value': '', 'children': kids}
    if isinstance(v, (list, tuple, np.ndarray)) or (hasattr(v, '__len__') and hasattr(v, '__getitem__') and not isinstance(v, (str, bytes, bytearray))):
        n = len(v)
        kids = []
        for i in range(min(n, max_items)):
            kids.append(_node('[%d]' % i, v[i], max_items, depth - 1, ''))
        if n > max_items:
            kids.append({'name': '...', 'type': '', 'value': '%d more items' % (n - max_items), 'children': []})
        short = ''
        if n and not hasattr(v[0], 'get_fields_and_field_types'):
            short = ', '.join(_scalar_text(x) for x in list(v[:4])) + (', ...' if n > 4 else '')
        return {'name': name, 'type': ftype, 'value': '[%d] %s' % (n, short), 'children': kids}
    return {'name': name, 'type': ftype, 'value': _scalar_text(v), 'children': []}


def tree_to_lines(node, indent=0):
    """Flat text of a tree (used by tests and the copy button)."""
    line = '%s%s%s%s' % ('  ' * indent, node['name'], (' (%s)' % node['type']) if node['type'] else '', (': ' + node['value']) if node['value'] else '')
    out = [line]
    for c in node['children']:
        out += tree_to_lines(c, indent + 1)
    return out


# ---------------------------------------------------------------- plots and rates
class Series:
    """(time, value) points of the last `window` seconds."""

    def __init__(self, window=60.0, maxlen=4000):
        self.window = window
        self.d = deque(maxlen=maxlen)

    def add(self, t, v):
        self.d.append((t, float(v)))

    def last(self):
        return self.d[-1][1] if self.d else None

    def view(self, now):
        return [(t - now, v) for t, v in list(self.d) if now - t <= self.window]


def nice_range(vmin, vmax, pad=0.05):
    if not (math.isfinite(vmin) and math.isfinite(vmax)):
        return -1.0, 1.0
    if vmax - vmin < 1e-9:
        return vmin - 0.5, vmax + 0.5
    d = (vmax - vmin) * pad
    return vmin - d, vmax + d


def yaw_deg(q):
    return math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))


def fmt_rate(hz):
    return '%.1f' % hz if hz < 100 else '%.0f' % hz


def fmt_bw(bytes_per_s):
    if bytes_per_s >= 1e6:
        return '%.2f MB/s' % (bytes_per_s / 1e6)
    return '%.1f kB/s' % (bytes_per_s / 1e3)


ULTRASONIC_NAMES = ('fl', 'fr', 'rl', 'rr', 'rear')


def ultrasonic_poses(geo):
    """{name: (x, y, yaw)} in base_link of the 5 ultrasonic sensors from robot_geometry.yaml values (same formula as
    igvc_planning.ultrasonic_avoidance.compute_sensor_poses and the URDF: 4 inset corners of the chassis box + the rear centre)."""
    x_abs = max(0.0, 0.5 * float(geo['chassis_length']) - float(geo['ultrasonic_corner_inset_x']))
    y_abs = max(0.0, 0.5 * float(geo['chassis_width']) - float(geo['ultrasonic_corner_inset_y']))
    rear_x = -max(0.0, 0.5 * float(geo['chassis_length']) - float(geo['ultrasonic_rear_inset_x']))
    return {'fl': (x_abs, y_abs, float(geo['ultrasonic_fl_yaw'])), 'fr': (x_abs, -y_abs, float(geo['ultrasonic_fr_yaw'])),
            'rl': (-x_abs, y_abs, float(geo['ultrasonic_rl_yaw'])), 'rr': (-x_abs, -y_abs, float(geo['ultrasonic_rr_yaw'])),
            'rear': (rear_x, 0.0, float(geo['ultrasonic_rear_yaw']))}


def ultrasonic_cone(pose, fov, length, n=8):
    """Polygon (list of (x, y) in base_link) of a sensor cone: the sensor point, then an arc of radius `length` across the field of view."""
    x, y, yaw = pose
    pts = [(x, y)]
    for i in range(n + 1):
        a = yaw - fov / 2 + fov * i / n
        pts.append((x + length * math.cos(a), y + length * math.sin(a)))
    return pts
