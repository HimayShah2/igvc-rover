"""ROS 2 wrapper for the colour-agnostic lane estimator, with a short temporal filter.

Subscribes /camera/image_raw (or /camera_down/image_raw with `down_camera`), publishes geometry_msgs/Vector3 on `output_topic` (default /lane_offset_v2) with the same meaning as /lane_offset:
x = lateral offset [m] (+ = rover left of lane centre), y = heading error [rad] (+ = rover points left of the lane), z = confidence.

Temporal rules (a confident wrong answer is worse than no answer):
 * a full left+right pair is accepted when it is close to the current state, or after a second agreeing frame when it jumps;
 * a single-boundary reading is promoted to usable confidence only if it agrees with a state that is still fresh;
 * with no new reading the lane is kept as a line in the world and predicted from /pose; confidence falls with distance and time
   (without a fresh pose: the last value is held for `hold_s`).
"""
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Vector3
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

from igvc_description.geometry import geo, lidar_self_mask

try:
    import cv2
    from igvc_perception.lane_estimator import BoundaryMemory, LaneEstimator
    from igvc_perception.lane_geometry import GroundProjector
except ImportError:  # pragma: no cover
    cv2 = None


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class LaneTracker:
    """Pure-python filter so it can be unit-tested without ROS.

    With a pose (x, y, yaw in the world frame) the lane is kept as a LINE OR ARC IN THE WORLD (measured curvature): between camera readings the offset and
    heading are predicted from how the rover has moved, so a cone, a corner or the narrow near-field view does not make the lane
    vanish after a second. The prediction loses confidence with distance travelled (`hold_m`) and time (`hold_t`).
    Without a pose it falls back to holding the last value for `hold_s`.
    """

    def __init__(self, hold_s=1.0, gate_lat=0.25, gate_hdg=0.20, alpha=0.5, hold_m=2.0, hold_t=4.0, kappa_max=0.6):
        self.hold_s, self.gate_lat, self.gate_hdg, self.alpha = hold_s, gate_lat, gate_hdg, alpha
        self.kappa_max = kappa_max
        self.hold_m, self.hold_t = hold_m, hold_t
        self.lat = self.hdg = self.kappa = 0.0
        self.conf_state = 0.0          # confidence of the last accepted measurement: coasting never reports more than this
        self.t_state = -1e9            # time of the last accepted measurement
        self.pending = None            # one jumped pair waiting for confirmation
        self.line = None               # (cx, cy, phi, kappa): a centre-line point, its direction and curvature, world frame
        self.pose0 = None              # pose at the last accepted measurement

    def _predict(self, pose):
        if pose is None or self.line is None:
            return
        cx, cy, phi, k = self.line
        if abs(k) < 1e-3:
            self.lat = (pose[0] - cx) * -math.sin(phi) + (pose[1] - cy) * math.cos(phi)
            self.hdg = _wrap(pose[2] - phi)
            return
        # the lane is a circular arc: centre of curvature 1/k along the left normal of the reference point
        ox, oy = cx - math.sin(phi) / k, cy + math.cos(phi) / k
        d = math.hypot(pose[0] - ox, pose[1] - oy)
        self.lat = math.copysign(1.0, k) * (1.0 / abs(k) - d)
        tangent = math.atan2(pose[1] - oy, pose[0] - ox) + math.copysign(math.pi / 2, k)
        self.hdg = _wrap(pose[2] - tangent)

    def at(self, pose):
        """(lat, hdg) of the kept lane seen from `pose`, without changing the state (latency compensation)."""
        if pose is None or self.line is None:
            return self.lat, self.hdg
        keep = (self.lat, self.hdg); self._predict(pose); out = (self.lat, self.hdg); self.lat, self.hdg = keep
        return out

    def _frac(self, t, pose):
        """How much of the allowed coasting is used up (>= 1: forget the lane)."""
        age = t - self.t_state
        if pose is None or self.line is None or self.pose0 is None:
            return age / self.hold_s
        return max(age / self.hold_t, math.hypot(pose[0] - self.pose0[0], pose[1] - self.pose0[1]) / self.hold_m)

    def fresh(self, t, pose=None):
        return self._frac(t, pose) <= 1.0

    def update(self, t, lat, hdg, conf, is_pair, pose=None, kappa=0.0, curved=False):
        """Feed one frame (conf == 0 means nothing usable; kappa = measured centre-line curvature, + = turning left;
        curved = a single-boundary reading interpolated at the rover from the boundary memory). Returns (lat, hdg, conf)."""
        self._predict(pose)
        use_pose = pose is not None and self.line is not None
        if conf > 0.0:
            near = self.fresh(t, pose) and abs(lat - self.lat) < self.gate_lat and abs(_wrap(hdg - self.hdg)) < self.gate_hdg
            if is_pair and conf >= 0.5:
                if near or not self.fresh(t, pose):
                    self._accept(t, lat, hdg, pose, first=not self.fresh(t, pose), kappa=kappa, conf=conf)
                    self.pending = None
                elif self.pending is not None and abs(lat - self.pending[0]) < self.gate_lat and abs(hdg - self.pending[1]) < self.gate_hdg:
                    self._accept(t, lat, hdg, pose, first=True, kappa=kappa, conf=conf)    # two jumped frames agree: the lane really moved (new segment)
                    self.pending = None
                else:
                    self.pending = (lat, hdg)
            elif (not is_pair) and near and conf >= 0.3:
                self._accept(t, lat, hdg, pose, first=False, kappa=kappa, conf=max(conf, 0.6))
                return self.lat, self.hdg, max(conf, 0.6)          # a lone boundary that agrees with fresh state is trustworthy
            elif (not is_pair) and curved and conf >= 0.35 and not self.fresh(t, pose):
                # the state has lapsed (e.g. a long curve where the inner boundary is out of view): a memory-backed single
                # boundary may restart it, but only after a second frame agrees
                if self.pending is not None and abs(lat - self.pending[0]) < self.gate_lat / 2 and abs(hdg - self.pending[1]) < self.gate_hdg / 2:
                    self._accept(t, lat, hdg, pose, first=True, kappa=kappa, conf=0.6)
                    self.pending = None
                    return self.lat, self.hdg, 0.6
                self.pending = (lat, hdg)
        age = t - self.t_state
        frac = self._frac(t, pose)
        if frac > 1.0:
            return 0.0, 0.0, 0.0
        base = conf if (conf >= 0.5 and is_pair and age == 0.0) else min(0.9, self.conf_state)
        return self.lat, self.hdg, float(base * (1.0 - frac * frac if use_pose else max(0.0, 1.0 - frac)))

    def _accept(self, t, lat, hdg, pose, first, kappa=0.0, conf=0.9):
        kappa = max(-self.kappa_max, min(self.kappa_max, kappa))
        self.conf_state = conf
        if first:
            self.lat, self.hdg, self.kappa = lat, hdg, kappa
        else:
            self.lat += self.alpha * (lat - self.lat); self.hdg += self.alpha * _wrap(hdg - self.hdg)
            self.kappa += self.alpha * (kappa - self.kappa)
        self.t_state = t
        if pose is not None:
            phi = pose[2] - self.hdg
            self.line = (pose[0] + self.lat * math.sin(phi), pose[1] - self.lat * math.cos(phi), phi, self.kappa)   # centre = pos - lat * left_normal
            self.pose0 = (pose[0], pose[1])


class LaneEstimatorNode(Node):
    def __init__(self):
        super().__init__('lane_estimator_node')
        self.declare_parameter('output_topic', '/lane_offset_v2')
        self.declare_parameter('image_topic', '/camera/image_raw')
        # down_camera (launch argument): read the DOWNWARD front camera instead of the main camera. It sees the ground 0.57-2.2 m ahead (the main one 1.15-2.41 m),
        # so the inner tape of a tight bend is in view, but only about +-0.75 m wide at x 1.3 m: a lane 1.76 m wide shows both tapes only at the far end.
        # With down_camera true the down_* values below replace image_topic, cam_*, hfov, x_max, assumed_width and the length limits.
        self.declare_parameter('down_camera', False)
        self.declare_parameter('down_image_topic', '/camera_down/image_raw')
        self.declare_parameter('down_cam_x', geo('camera_down_x', 0.40))
        self.declare_parameter('down_cam_y', geo('camera_down_y', 0.0))
        self.declare_parameter('down_cam_z', geo('camera_down_z', 0.30))
        self.declare_parameter('down_cam_pitch', geo('camera_down_pitch', 0.611))
        self.declare_parameter('down_hfov', geo('camera_down_hfov', 1.4))
        self.declare_parameter('down_intrinsics_file', '')   # camera_info YAML from tools/calibration/camera_intrinsics.py; '' = off (ideal pinhole from down_hfov)
        self.declare_parameter('down_x_min', 0.55)        # m: nearest ground row of the bird's-eye view
        self.declare_parameter('down_x_max', 2.1)         # m: farthest ground row (the camera sees the ground to about 2.2 m)
        self.declare_parameter('down_assumed_width', 1.76)   # m: ASSUMED arena lane width (2 x planner lane_half_width); the width cannot be learned from a view this narrow
        self.declare_parameter('down_min_len_m', 0.30)       # m: shortest Hough piece (main camera: 0.45)
        self.declare_parameter('down_stripe_min_len_m', 0.20)   # m: shortest tape-stripe piece (main camera: 0.30)
        self.declare_parameter('down_single_min_len', 0.50)  # m: boundary length that fixes the lane alone (main camera: 0.90)
        self.declare_parameter('down_full_len', 0.80)        # m: boundary length that counts as fully seen (main camera: 1.20)
        self.declare_parameter('max_rate_hz', 10.0)
        self.declare_parameter('publish_rate_hz', 20.0)  # between frames the kept lane is re-predicted from /pose and republished
        self.declare_parameter('cam_x', geo('camera_x', 0.325))
        self.declare_parameter('cam_z', geo('camera_z', 0.40))
        self.declare_parameter('cam_pitch', geo('camera_pitch', 0.08))
        self.declare_parameter('hfov', geo('camera_hfov', 1.2290))
        self.declare_parameter('intrinsics_file', '')    # camera_info YAML from tools/calibration/camera_intrinsics.py; '' = off (ideal pinhole from hfov)
        self.declare_parameter('x_max', 2.4)
        self.declare_parameter('assumed_width', 0.0)     # m; 0 = learn from frames that show both boundaries
        self.declare_parameter('hold_s', 1.0)
        self.declare_parameter('use_scan', True)       # ignore image regions the LiDAR says are occupied by obstacles
        self.declare_parameter('lidar_x', geo('lidar_x', 0.425))
        self.est = None
        self.obstacles = []
        self.scan_t = -1e9
        self.pose = None
        self.pose_t = -1e9
        self.pose_hist = []            # (stamp, pose): the image is matched to the pose at its own stamp
        self.tracker = LaneTracker(hold_s=float(self.get_parameter('hold_s').value))
        self.memory = BoundaryMemory() if cv2 is not None else None   # boundary pixels of recent frames, moved with /pose
        self.last_t = -1e9
        self.pub = self.create_publisher(Vector3, self.get_parameter('output_topic').value, 10)
        # tape boundary points that agree with the fitted tape (base_link, at the image stamp): the planner keeps them as a tape map
        self.tape_pub = self.create_publisher(PointCloud2, '/lane_tape_points', 10)
        self.down = bool(self.get_parameter('down_camera').value)
        self.create_subscription(Image, self.get_parameter('down_image_topic' if self.down else 'image_topic').value, self.image_cb, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/pose', self.pose_cb, 10)
        if self.get_parameter('use_scan').value:
            self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.create_timer(1.0 / float(self.get_parameter('publish_rate_hz').value), self.tick)
        self.frames = {'frames': 0, 'fits': 0, 'tape_msgs': 0}       # sensor-use counters: camera frames processed / with a lane fit / tape clouds sent
        self.create_timer(30.0, self.log_use)
        self.last_pub_t = -1e9
        self.get_logger().info('lane_estimator_node up (output %s)' % self.get_parameter('output_topic').value)

    def log_use(self):
        c = self.frames
        self.get_logger().info('sensor use (lane_estimator): camera=%s frames=%d lane_fits=%d tape_clouds=%d' % (
            'down' if self.down else 'front', c['frames'], c['fits'], c['tape_msgs']))

    def tick(self):
        """Republish the lane seen from the CURRENT pose between camera frames (the planner must not act on a stale offset)."""
        t = self.get_clock().now().nanoseconds * 1e-9
        if t - self.last_pub_t < 0.5 / float(self.get_parameter('publish_rate_hz').value) or (t - self.pose_t) >= 0.5:
            return
        lat, hdg, conf = self.tracker.update(t, 0.0, 0.0, 0.0, False, self.pose)
        self._publish(t, lat, hdg, conf)

    def _publish(self, t, lat, hdg, conf):
        out = Vector3(); out.x, out.y, out.z = float(lat), float(hdg), float(conf)
        self.pub.publish(out)
        self.last_pub_t = t

    def pose_cb(self, msg):
        q = msg.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.position.x, msg.pose.position.y, yaw)
        self.pose_t = self.get_clock().now().nanoseconds * 1e-9
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.pose_hist = (self.pose_hist + [(st, self.pose)])[-100:]

    def _pose_at(self, stamp):
        if not self.pose_hist or stamp <= 0.0:
            return self.pose
        st, p = min(self.pose_hist, key=lambda e: abs(e[0] - stamp))
        return p if abs(st - stamp) < 0.15 else self.pose

    def scan_cb(self, msg):
        r = np.asarray(msg.ranges, dtype=np.float64)
        a = msg.angle_min + np.arange(r.size) * msg.angle_increment
        ok = np.isfinite(r) & (r > max(0.15, msg.range_min)) & (r < min(4.0, msg.range_max))
        lx = float(self.get_parameter('lidar_x').value)
        px, py = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        own = lidar_self_mask(px, py)                      # the rover's own wheels / rods
        self.obstacles = list(zip(lx + px[~own], py[~own]))[::2]
        self.scan_t = self.get_clock().now().nanoseconds * 1e-9

    def _build(self, w, h):
        def par(name):
            return self.get_parameter(('down_' + name) if self.down else name).value
        intr = None
        path = str(par('intrinsics_file') or '').strip()
        if path:
            try:
                from igvc_perception.camera_calib import load_intrinsics
                intr = load_intrinsics(path)
                self.get_logger().info('lane projection uses the calibration %s (fx %.1f, %d x %d, distortion %s)' % (
                    path, intr.fx, intr.w, intr.h, 'on' if intr.has_distortion() else 'zero'))
            except Exception as e:
                self.get_logger().error('intrinsics_file %s not usable (%s): using the ideal pinhole from hfov' % (path, e))
        gp = GroundProjector(width=w, height=h, hfov=par('hfov'), cam_x=par('cam_x'), cam_y=par('cam_y') if self.down else 0.0,
                             cam_z=par('cam_z'), pitch=par('cam_pitch'), intrinsics=intr)
        extra = dict(min_len_m=float(par('min_len_m')), stripe_min_len_m=float(par('stripe_min_len_m')), single_min_len=float(par('single_min_len')),
                     full_len=float(par('full_len'))) if self.down else {}
        gp.make_bev(x_min=float(par('x_min')), x_max=float(par('x_max'))) if self.down else gp.make_bev(x_max=float(par('x_max')))
        self.est = LaneEstimator(gp, x_max=float(par('x_max')), max_dir=0.7, assumed_width=float(par('assumed_width')), **extra)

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
        fresh = (t - self.pose_t) < 0.5                            # no fresh pose: fall back to a short hold
        pose_img = self._pose_at(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9) if fresh else None
        self.frames['frames'] += 1
        o = self.est.estimate(img, obs, self.memory.prior(pose_img) if pose_img is not None else None)
        self.memory.clear(o.get('stale', ()))
        if pose_img is not None and o['conf'] >= 0.35:
            self.memory.add(o['sel'], pose_img)
        if o['conf'] >= 0.35:
            self.frames['fits'] += 1
        if o['conf'] >= 0.35 and o.get('sel'):
            pts = [(float(px), float(py), 0.0) for k in ('L', 'R') if k in o['sel'] and len(o['sel'][k]) for px, py in o['sel'][k]]
            if pts:
                self.frames['tape_msgs'] += 1
                self.tape_pub.publish(point_cloud2.create_cloud_xyz32(Header(stamp=msg.header.stamp, frame_id='base_link'), pts))
        is_pair = bool(o.get('pair', o['left'] is not None and o['right'] is not None))
        lat, hdg, conf = self.tracker.update(t, o['lat'], o['hdg'], o['conf'], is_pair, pose_img, o.get('kappa', 0.0), bool(o.get('curved')) and not o.get('circle'))   # a circle read (one short arc, radius poorly fixed) may refresh a fresh lock but never start one
        if conf > 0.0 and fresh:
            lat, hdg = self.tracker.at(self.pose)                  # the image is old by the time it is processed: report the lane NOW
        t1 = self.get_clock().now().nanoseconds * 1e-9
        self.get_logger().debug('frame age %.3f s, processing %.3f s' % (t - (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9), t1 - t))
        self.get_logger().info('raw lat %+.2f hdg %+.2f k %+.2f conf %.2f pair %d curved %d width %.2f learned %.2f | out %+.2f %+.2f %.2f' % (
            o['lat'], o['hdg'], o.get('kappa', 0.0), o['conf'], is_pair, bool(o.get('curved')), o['width'], self.est.width, lat, hdg, conf),
            throttle_duration_sec=2.0)
        self._publish(t1, lat, hdg, conf)


def main(args=None):
    rclpy.init(args=args)
    node = LaneEstimatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.log_use()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
