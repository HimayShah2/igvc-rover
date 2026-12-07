"""Shared helpers of camera_intrinsics.py and camera_mount.py: camera table, repo paths, image grabber (rclpy), preview file.

The maths is in src/igvc_perception/igvc_perception/camera_calib.py (pure numpy + OpenCV). It is imported by path, so the tools also
run on a PC where the workspace is not built.
"""
import os
import sys
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'src', 'igvc_perception', 'igvc_perception'))
import camera_calib as cc  # noqa: E402,F401

GEOMETRY_YAML = os.path.join(REPO, 'src', 'igvc_description', 'config', 'robot_geometry.yaml')

# prefix = the keys of robot_geometry.yaml; lane_param = the lane_estimator_node parameter that takes the calibration file
CAMERAS = {
    'top': {'topic': '/camera/image_raw', 'name': 'camera_top', 'prefix': 'camera_', 'lane_param': 'intrinsics_file',
            'file': os.path.join(REPO, 'src', 'igvc_description', 'config', 'camera_top_intrinsics.yaml'),
            'role': 'top camera (signs, traffic light, QR)'},
    'bottom': {'topic': '/camera_down/image_raw', 'name': 'camera_bottom', 'prefix': 'camera_down_', 'lane_param': 'down_intrinsics_file',
               'file': os.path.join(REPO, 'src', 'igvc_description', 'config', 'camera_bottom_intrinsics.yaml'),
               'role': 'bottom camera (lane tape)'},
}


def load_geometry(path=GEOMETRY_YAML):
    with open(path) as f:
        return dict(yaml.safe_load(f)['robot_geometry'])


def preview_path(camera, kind):
    return os.path.join('/tmp', 'igvc_calib_%s_%s.png' % (camera, kind))


def write_preview(path, img):
    """Atomic PNG write (the GUI reads the file while the script runs)."""
    import cv2
    tmp = path + '.tmp.png'
    cv2.imwrite(tmp, img)
    os.replace(tmp, path)


def image_to_bgr(msg):
    """sensor_msgs/Image -> BGR uint8 array (rgb8, bgr8, rgba8, bgra8, mono8)."""
    import cv2
    enc = msg.encoding
    ch = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}.get(enc)
    if ch is None:
        raise ValueError('unsupported image encoding %s' % enc)
    row = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
    a = row.reshape(msg.height, msg.width, ch) if ch > 1 else row.reshape(msg.height, msg.width)
    return {'rgb8': lambda: cv2.cvtColor(a, cv2.COLOR_RGB2BGR), 'bgr8': lambda: a.copy(), 'rgba8': lambda: cv2.cvtColor(a, cv2.COLOR_RGBA2BGR),
            'bgra8': lambda: cv2.cvtColor(a, cv2.COLOR_BGRA2BGR), 'mono8': lambda: cv2.cvtColor(a, cv2.COLOR_GRAY2BGR)}[enc]()


class Grabber:
    """Subscribes to one image topic (sensor QoS: matches best-effort and reliable publishers) and hands out new frames."""

    def __init__(self, topic, node_name):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
        self.rclpy = rclpy
        rclpy.init()
        self.node = rclpy.create_node(node_name)
        self.n = 0
        self.last = None
        self.sub = self.node.create_subscription(Image, topic, self._cb, qos_profile_sensor_data)

    def _cb(self, msg):
        self.last = msg
        self.n += 1

    def next(self, timeout=2.0):
        """A frame that arrived after this call, or None."""
        n0 = self.n
        end = time.time() + timeout
        while self.n == n0 and time.time() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.1)
        return image_to_bgr(self.last) if self.n != n0 else None

    def close(self):
        try:
            self.node.destroy_node()
            self.rclpy.shutdown()
        except Exception:
            pass


def common_args(ap):
    ap.add_argument('--camera', choices=sorted(CAMERAS), required=True, help='top = /camera/image_raw, bottom = /camera_down/image_raw')
    ap.add_argument('--topic', default='', help='image topic (empty = the default of the camera)')
    ap.add_argument('--cols', type=int, default=9, help='inner corners along the long side of the board')
    ap.add_argument('--rows', type=int, default=6, help='inner corners along the short side of the board')
    ap.add_argument('--square', type=float, default=0.025, help='side of one square in metres (measure the printed board)')
    ap.add_argument('--preview', default='', help='annotated PNG that is rewritten while the script runs (default /tmp/igvc_calib_<camera>_<kind>.png)')
