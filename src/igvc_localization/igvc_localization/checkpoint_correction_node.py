import math
from collections import deque
import rclpy
import numpy as np
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Imu
import yaml
import os
from ament_index_python.packages import get_package_share_directory
from igvc_msgs.msg import QRDetection, CheckpointCorrection, SlipRatio
from igvc_localization import scan_match

try:
    from igvc_description.geometry import geo
except ImportError:  # geometry yaml package not installed: keep the built-in defaults
    def geo(name, default, logger=None):
        return default

SCAN_FIX_ID = 200        # checkpoint_id of a LiDAR landmark fix (QR checkpoints use their map ids, tests use 99)


def slip_is_bad(ratio, traction_loss, ratio_limit):
    """One /slip_ratio sample says the wheels are slipping or stalled (encoders count, the IMU does not move)."""
    return bool(traction_loss) or float(ratio) >= float(ratio_limit)


def slip_blocks_correction(last_bad_t, now, hold_s):
    """True while the last bad slip sample is younger than hold_s (None = never seen one). A QR reset taken while the rover
    sits on an edge with spinning wheels would pull the estimate onto a place the rover is not."""
    return last_bad_t is not None and (now - last_bad_t) < hold_s


class CheckpointCorrectionNode(Node):
    """
    Subscribes to /qr_detection.
    Looks up decoded QR tag_id in the known checkpoint_map.yaml.
    Emits /checkpoint_correction to reset the pose estimator x, y ground truth.
    """

    def __init__(self):
        super().__init__('checkpoint_correction_node')

        self.declare_parameter('checkpoint_file', '')
        # The map stores where the ROVER stands when it scans the tag. A QR can decode from several metres away, so a
        # blind reset would teleport the estimate ahead of the true position. Accept only when the current estimate
        # is already within this gate of the checkpoint (it then only removes drift).
        self.declare_parameter('max_gate_m', 0.5)
        self.gate = float(self.get_parameter('max_gate_m').value)
        self.declare_parameter('slip_block_ratio', 0.25)     # /slip_ratio at or above this (or traction_loss) = slipping / stalled
        self.declare_parameter('slip_hold_s', 3.0)           # refuse corrections for this long after the last bad slip sample
        self.slip_limit = float(self.get_parameter('slip_block_ratio').value)
        self.slip_hold = float(self.get_parameter('slip_hold_s').value)
        self.last_slip_bad_t = None
        self.pose = None
        cp_file = self.get_parameter('checkpoint_file').value

        if not cp_file:
            try:
                pkg_dir = get_package_share_directory('igvc_bringup')
                cp_file = os.path.join(pkg_dir, 'config', 'checkpoint_map.yaml')
            except Exception:
                cp_file = '/home/himayspc/igvc-rover-master/src/igvc_bringup/config/checkpoint_map.yaml'

        self.checkpoints = {}
        if os.path.exists(cp_file):
            with open(cp_file, 'r') as f:
                data = yaml.safe_load(f)
                self.checkpoints = data.get('checkpoints', {})
            self.get_logger().info(f'Loaded {len(self.checkpoints)} checkpoints from {cp_file}')
        else:
            self.get_logger().warn(f'Checkpoint file {cp_file} not found!')

        self.qr_sub = self.create_subscription(QRDetection, '/qr_detection', self.qr_callback, 10)
        self.create_subscription(PoseStamped, '/pose', self.pose_cb, 10)
        self.create_subscription(SlipRatio, '/slip_ratio', self.slip_cb, 10)
        self.corr_pub = self.create_publisher(CheckpointCorrection, '/checkpoint_correction', 10)
        self.last_corrected_id = None

        # LiDAR fix against static landmarks (scan_match.py): x, y only, heading stays the IMU yaw
        self.declare_parameter('scan_match_enabled', True)
        self.declare_parameter('landmark_map_file', '')           # '' = igvc_bringup/config/landmark_map.yaml (ASSUMED sim layout)
        self.declare_parameter('scan_match_period_s', 0.5)
        self.declare_parameter('scan_match_gain', 0.5)            # fraction of the measured offset applied per fix (the estimator snaps)
        self.declare_parameter('scan_match_search_m', 2.0)        # coarse search half-width
        self.declare_parameter('scan_match_gate_m', 0.15)         # point-to-feature association distance
        self.declare_parameter('scan_match_min_inliers', 15)
        self.declare_parameter('scan_match_max_rms', 0.06)
        self.declare_parameter('scan_match_min_eig', 8.0)         # information per direction (~ matched points along it) to correct it
        self.declare_parameter('scan_match_pole_min_features', 3)  # POLE mode: few points, but on >= this many separate posts
        self.declare_parameter('scan_match_pole_min_inliers', 6)
        self.declare_parameter('scan_match_pole_min_eig', 1.5)
        self.declare_parameter('scan_match_min_step_m', 0.03)     # smaller offsets are not published
        self.declare_parameter('scan_match_max_tilt_deg', 4.0)    # scan plane not level (ramp, bridge ends): no fix
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.sm_on = bool(gp('scan_match_enabled'))
        self.sm_period, self.sm_gain = float(gp('scan_match_period_s')), float(gp('scan_match_gain'))
        self.sm_kw = dict(search_m=float(gp('scan_match_search_m')), gate_m=float(gp('scan_match_gate_m')),
                          min_inliers=int(gp('scan_match_min_inliers')), max_rms=float(gp('scan_match_max_rms')),
                          min_eig=float(gp('scan_match_min_eig')),
                          pole_min_features=int(gp('scan_match_pole_min_features')),
                          pole_min_inliers=int(gp('scan_match_pole_min_inliers')),
                          pole_min_eig=float(gp('scan_match_pole_min_eig')))
        self.sm_min_step, self.sm_max_tilt = float(gp('scan_match_min_step_m')), math.radians(float(gp('scan_match_max_tilt_deg')))
        self.lidar_x = geo('lidar_x', 0.425)
        self.pose_hist = deque(maxlen=100)       # (t, x, y, yaw) from /pose, 2 s at 50 Hz
        self.tilt = 0.0
        self.sm_last_t = -1e9
        self.segs = self.circ = None
        if self.sm_on:
            lm = gp('landmark_map_file')
            if not lm:
                try:
                    lm = os.path.join(get_package_share_directory('igvc_bringup'), 'config', 'landmark_map.yaml')
                except Exception:
                    lm = ''
            if lm and os.path.exists(lm):
                self.segs, self.circ = scan_match.load_map(lm)
                self.get_logger().info(f'LiDAR landmark fix ON: {len(self.segs)} faces, {len(self.circ)} poles from {lm}')
                self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
                self.create_subscription(Imu, '/imu/data', self.imu_cb, qos_profile_sensor_data)
            else:
                self.sm_on = False
                self.get_logger().warn(f'Landmark map "{lm}" not found: LiDAR landmark fix OFF')

    def pose_cb(self, msg: PoseStamped):
        self.pose = msg.pose.position
        q = msg.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.pose_hist.append((t, msg.pose.position.x, msg.pose.position.y, yaw))

    def imu_cb(self, msg: Imu):
        q = msg.orientation
        roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
        self.tilt = max(abs(roll), abs(pitch))

    def scan_cb(self, msg: LaserScan):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.sm_last_t < self.sm_period or not self.pose_hist:
            return
        self.sm_last_t = now
        # No slip guard here: the LiDAR measures position directly, independent of the wheels. Slip is when the speed-based
        # estimate drifts most, so blocking the fix while slipping kept the error in exactly when it grew (2026-12-03).
        if self.tilt > self.sm_max_tilt:
            return
        ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        t, x, y, yaw = min(self.pose_hist, key=lambda p: abs(p[0] - ts))     # pose at the scan time (the rover moves 6 cm per scan)
        if abs(t - ts) > 0.1:
            return
        pts = scan_match.scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment, (x, y, yaw), self.lidar_x,
                                        r_min=max(0.15, msg.range_min), r_max=min(8.0, msg.range_max))
        sensor = np.array([x + self.lidar_x * math.cos(yaw), y + self.lidar_x * math.sin(yaw)])
        r = scan_match.match(pts, self.segs, self.circ, sensor=sensor, **self.sm_kw)
        if not r['ok']:
            if r['n_in'] > 0:          # landmarks in view but no fix: say why (no landmark in view stays quiet)
                self.get_logger().info(f'LiDAR fix skipped: {r["reason"]}', throttle_duration_sec=5.0)
            return
        dx, dy = (float(v) * self.sm_gain for v in r['delta'])
        if math.hypot(dx, dy) < self.sm_min_step:
            return
        _, xn, yn, _ = self.pose_hist[-1]
        corr = CheckpointCorrection()
        corr.checkpoint_id = SCAN_FIX_ID
        corr.x, corr.y = float(xn + dx), float(yn + dy)
        self.corr_pub.publish(corr)
        self.pose_hist.clear()                   # the estimate jumps: older poses no longer match
        self.get_logger().info(f'LiDAR landmark fix: offset ({r["delta"][0]:+.2f}, {r["delta"][1]:+.2f}) m, applied ({dx:+.2f}, {dy:+.2f}); '
                               f'{r["n_in"]} pts rms {r["rms"]:.3f} eig ({r["eig"][0]:.0f}, {r["eig"][1]:.0f}) at ({xn:.2f}, {yn:.2f})')

    def slip_cb(self, msg: SlipRatio):
        if slip_is_bad(msg.ratio, msg.traction_loss, self.slip_limit):
            self.last_slip_bad_t = self.get_clock().now().nanoseconds * 1e-9

    def qr_callback(self, msg: QRDetection):
        tag = msg.tag_id.strip()
        matched_id = None
        target_coords = None

        for cid, info in self.checkpoints.items():
            if info.get('tag_id') == tag:
                matched_id = cid
                target_coords = (info['x'], info['y'])
                break

        if matched_id is not None and self.pose is not None:
            gap = math.hypot(self.pose.x - target_coords[0], self.pose.y - target_coords[1])
            if gap > self.gate:
                return   # tag seen from too far away: ignore, do not teleport the estimate
            now = self.get_clock().now().nanoseconds * 1e-9
            if slip_blocks_correction(self.last_slip_bad_t, now, self.slip_hold):
                self.get_logger().warn(f'Correction for Checkpoint {matched_id} ({tag}) refused: wheels slipping or stalled '
                                       f'{now - self.last_slip_bad_t:.1f} s ago (/slip_ratio); the estimate is not trusted to be near the tag')
                return
            corr = CheckpointCorrection()
            corr.checkpoint_id = int(matched_id)
            corr.x = float(target_coords[0])
            corr.y = float(target_coords[1])
            self.corr_pub.publish(corr)
            self.get_logger().info(f'Emitted correction for Checkpoint {matched_id} ({tag}) -> x={corr.x}, y={corr.y}')


def main(args=None):
    rclpy.init(args=args)
    node = CheckpointCorrectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
