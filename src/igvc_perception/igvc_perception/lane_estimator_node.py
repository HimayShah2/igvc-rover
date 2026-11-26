"""ROS 2 wrapper for the colour-agnostic lane estimator, with a short temporal filter.

Subscribes /camera/image_raw, publishes geometry_msgs/Vector3 on `output_topic` (default /lane_offset_v2) with the same meaning as /lane_offset:
x = lateral offset [m] (+ = rover left of lane centre), y = heading error [rad] (+ = rover points left of the lane), z = confidence.

Temporal rules (a confident wrong answer is worse than no answer):
 * a full left+right pair is accepted when it is close to the current state, or after a second agreeing frame when it jumps;
 * a single-boundary reading is promoted to usable confidence only if it agrees with a state that is still fresh;
 * with no new reading, the last value is held with confidence decaying to zero over `hold_s`.
"""
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan

try:
    import cv2
    from igvc_perception.lane_estimator import LaneEstimator
    from igvc_perception.lane_geometry import GroundProjector
except ImportError:  # pragma: no cover
    cv2 = None


class LaneTracker:
    """Pure-python filter so it can be unit-tested without ROS."""

    def __init__(self, hold_s=1.0, gate_lat=0.25, gate_hdg=0.20, alpha=0.5):
        self.hold_s, self.gate_lat, self.gate_hdg, self.alpha = hold_s, gate_lat, gate_hdg, alpha
        self.lat = self.hdg = 0.0
        self.t_state = -1e9            # time of the last accepted measurement
        self.pending = None            # one jumped pair waiting for confirmation

    def fresh(self, t):
        return (t - self.t_state) <= self.hold_s

    def update(self, t, lat, hdg, conf, is_pair):
        """Feed one frame (conf == 0 means nothing usable). Returns (lat, hdg, conf) to publish."""
        if conf > 0.0:
            near = self.fresh(t) and abs(lat - self.lat) < self.gate_lat and abs(hdg - self.hdg) < self.gate_hdg
            if is_pair and conf >= 0.5:
                if near or not self.fresh(t):
                    self._accept(t, lat, hdg, first=not self.fresh(t))
                    self.pending = None
                elif self.pending is not None and abs(lat - self.pending[0]) < self.gate_lat and abs(hdg - self.pending[1]) < self.gate_hdg:
                    self._accept(t, lat, hdg, first=True)    # two jumped frames agree: the lane really moved (new segment)
                    self.pending = None
                else:
                    self.pending = (lat, hdg)
            elif (not is_pair) and near and conf >= 0.3:
                self._accept(t, lat, hdg, first=False)
                conf = max(conf, 0.6)                          # a lone boundary that agrees with fresh state is trustworthy
                return self.lat, self.hdg, conf
        age = t - self.t_state
        if age > self.hold_s:
            return 0.0, 0.0, 0.0
        base = conf if (conf >= 0.5 and is_pair and age == 0.0) else 0.9
        return self.lat, self.hdg, float(base * max(0.0, 1.0 - age / self.hold_s))

    def _accept(self, t, lat, hdg, first):
        if first:
            self.lat, self.hdg = lat, hdg
        else:
            self.lat += self.alpha * (lat - self.lat); self.hdg += self.alpha * (hdg - self.hdg)
        self.t_state = t


class LaneEstimatorNode(Node):
    def __init__(self):
        super().__init__('lane_estimator_node')
        self.declare_parameter('output_topic', '/lane_offset_v2')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('max_rate_hz', 10.0)
        self.declare_parameter('cam_x', 0.325)
        self.declare_parameter('cam_z', 0.40)
        self.declare_parameter('cam_pitch', 0.08)
        self.declare_parameter('hfov', 1.48)
        self.declare_parameter('x_max', 2.4)
        self.declare_parameter('assumed_width', 0.0)     # m; 0 = learn from frames that show both boundaries
        self.declare_parameter('hold_s', 1.0)
        self.declare_parameter('use_scan', True)       # ignore image regions the LiDAR says are occupied by obstacles
        self.declare_parameter('lidar_x', 0.425)
        self.est = None
        self.obstacles = []
        self.scan_t = -1e9
        self.tracker = LaneTracker(hold_s=float(self.get_parameter('hold_s').value))
        self.last_t = -1e9
        self.pub = self.create_publisher(Vector3, self.get_parameter('output_topic').value, 10)
        self.create_subscription(Image, self.get_parameter('image_topic').value, self.image_cb, qos_profile_sensor_data)
        if self.get_parameter('use_scan').value:
            self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.get_logger().info('lane_estimator_node up (output %s)' % self.get_parameter('output_topic').value)

    def scan_cb(self, msg):
        r = np.asarray(msg.ranges, dtype=np.float64)
        a = msg.angle_min + np.arange(r.size) * msg.angle_increment
        ok = np.isfinite(r) & (r > max(0.15, msg.range_min)) & (r < min(4.0, msg.range_max))
        lx = float(self.get_parameter('lidar_x').value)
        self.obstacles = list(zip(lx + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])))[::2]
        self.scan_t = self.get_clock().now().nanoseconds * 1e-9

    def _build(self, w, h):
        gp = GroundProjector(width=w, height=h, hfov=self.get_parameter('hfov').value, cam_x=self.get_parameter('cam_x').value,
                             cam_z=self.get_parameter('cam_z').value, pitch=self.get_parameter('cam_pitch').value)
        gp.make_bev(x_max=float(self.get_parameter('x_max').value))
        self.est = LaneEstimator(gp, x_max=float(self.get_parameter('x_max').value), max_dir=0.7,
                                 assumed_width=float(self.get_parameter('assumed_width').value))

    def image_cb(self, msg):
        t = self.get_clock().now().nanoseconds * 1e-9
        if t - self.last_t < 1.0 / float(self.get_parameter('max_rate_hz').value):
            return
        self.last_t = t
        if msg.encoding not in ('rgb8', 'bgr8'):
            self.get_logger().warn('unsupported image encoding %s' % msg.encoding, throttle_duration_sec=10.0)
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        if self.est is None:
            self._build(msg.width, msg.height)
        obs = self.obstacles if (t - self.scan_t) < 0.5 else None     # a stale scan is worse than none
        o = self.est.estimate(img, obs)
        is_pair = o['left'] is not None and o['right'] is not None
        lat, hdg, conf = self.tracker.update(t, o['lat'], o['hdg'], o['conf'], is_pair)
        out = Vector3(); out.x, out.y, out.z = float(lat), float(hdg), float(conf)
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = LaneEstimatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
