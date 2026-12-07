"""Loader for robot_geometry.yaml (the single source of the rover's geometry numbers)."""
import os

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None

_CACHE = {}


def geometry_path():
    """Path of robot_geometry.yaml in the installed share dir, or '' when the package is not installed."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('igvc_description'), 'config', 'robot_geometry.yaml')
    except Exception:
        return ''


def load_geometry(logger=None):
    """Return the robot_geometry dict, or {} (with a warning on `logger`) when the file cannot be read."""
    if 'g' not in _CACHE:
        g, err = {}, ''
        path = geometry_path()
        try:
            with open(path) as f:
                g = dict(yaml.safe_load(f)['robot_geometry'])
        except Exception as e:  # missing package, file, yaml module or key
            err = f'{path or "igvc_description share dir"}: {e}'
        _CACHE['g'] = (g, err)
    g, err = _CACHE['g']
    if err and logger is not None:
        logger.warning(f'robot_geometry.yaml not loaded ({err}); using the built-in geometry defaults')
    return g


def geo(name, default, logger=None):
    """Geometry value `name` from the yaml, else `default` (the previous hard-coded value)."""
    return load_geometry(logger).get(name, default)


def lidar_self_mask(x, y, margin=None, footprint_length=None, footprint_width=None, lidar_x=None):
    """True for LiDAR returns that hit the rover itself: wheels, the wheel-to-body rocker/bogie rods, chassis, mount.
    x, y: points in lidar_link (x forward, y left; same heading as base_link, lidar_x ahead of it), floats or numpy arrays.
    Every part of the rover lies inside the footprint rectangle (footprint_length x footprint_width around base_link), so any return
    inside it, grown by lidar_self_margin (range noise), is the rover's own body, never an obstacle."""
    import numpy as np
    hl = (geo('footprint_length', 0.954) if footprint_length is None else footprint_length) / 2.0
    hw = (geo('footprint_width', 0.733) if footprint_width is None else footprint_width) / 2.0
    m = geo('lidar_self_margin', 0.03) if margin is None else margin
    bx = np.asarray(x, dtype=float) + (geo('lidar_x', 0.425) if lidar_x is None else lidar_x)
    return (np.abs(bx) < hl + m) & (np.abs(np.asarray(y, dtype=float)) < hw + m)


def camera_ground_view(x, y, cam_x, cam_y, cam_z, pitch, hfov, width, height, margin_px=0.0):
    """True where the ground point (x, y) in base_link falls inside a pinhole camera image (flat ground, camera pitched `pitch` rad nose-down,
    horizontal FOV `hfov`, square pixels), with `margin_px` kept free at every border. Same model as igvc_perception.lane_geometry.GroundProjector.
    x, y: floats or numpy arrays. Used by the planner to know which tape cells the camera could see."""
    import math
    import numpy as np
    x = np.asarray(x, dtype=float); y = np.asarray(y, dtype=float)
    f_px = (width / 2.0) / math.tan(hfov / 2.0)
    c, s = math.cos(pitch), math.sin(pitch)
    dx, dy, dz = x - cam_x, y - cam_y, -cam_z
    fwd = c * dx - s * dz
    up = s * dx + c * dz
    with np.errstate(divide='ignore', invalid='ignore'):
        u = width / 2.0 - f_px * dy / fwd
        v = height / 2.0 - f_px * up / fwd
    return (fwd > 1e-6) & (u >= margin_px) & (u <= width - 1 - margin_px) & (v >= margin_px) & (v <= height - 1 - margin_px)
