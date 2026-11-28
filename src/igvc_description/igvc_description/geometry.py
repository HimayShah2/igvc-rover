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
