import math
from collections import deque
import rclpy
from igvc_description.geometry import lidar_self_mask
import numpy as np
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Imu
from igvc_localization.tilt_zero import TiltZero
import os
from ament_index_python.packages import get_package_share_directory
from igvc_msgs.msg import CheckpointCorrection, SlipRatio
from igvc_localization import scan_match
from igvc_localization.fix_gate import FixGate
from igvc_localization.self_map import SelfMap

try:
    from igvc_description.geometry import geo
except ImportError:  # geometry yaml package not installed: keep the built-in defaults
    def geo(name, default, logger=None):
        return default

SCAN_FIX_ID = 200        # checkpoint_id of a LiDAR landmark fix (tests use 99)


def slip_is_bad(ratio, traction_loss, ratio_limit):
    """One /slip_ratio sample says the wheels are slipping or stalled (no encoders: wheel speed comes from the motor model; the IMU does not move)."""
    return bool(traction_loss) or float(ratio) >= float(ratio_limit)


def slip_blocks_correction(last_bad_t, now, hold_s):
    """True while the last bad slip sample is younger than hold_s (None = never seen one). A QR reset taken while the rover
    sits on an edge with spinning wheels would pull the estimate onto a place the rover is not."""
    return last_bad_t is not None and (now - last_bad_t) < hold_s


class CheckpointCorrectionNode(Node):
    """
    LiDAR landmark position fix (scan_match.py): publishes /checkpoint_correction (x, y only; heading stays the IMU yaw).
    QR codes are NOT used for pose correction (2026-12-03): the course has at most one or two QR boards, and they only
    select the route (task_state_machine_node, igvc_planning/qr_route.py).
    """

    def __init__(self):
        super().__init__('checkpoint_correction_node')

        self.declare_parameter('checkpoint_file', '')        # unused since the QR pose correction was removed; kept so old launch files still start
        self.declare_parameter('slip_block_ratio', 0.25)     # /slip_ratio at or above this (or traction_loss) = slipping / stalled
        self.declare_parameter('slip_hold_s', 3.0)           # refuse corrections for this long after the last bad slip sample
        self.slip_limit = float(self.get_parameter('slip_block_ratio').value)
        self.slip_hold = float(self.get_parameter('slip_hold_s').value)
        self.last_slip_bad_t = None
        self.pose = None
        self.create_subscription(PoseStamped, '/pose', self.pose_cb, 10)
        self.create_subscription(SlipRatio, '/slip_ratio', self.slip_cb, 10)
        self.corr_pub = self.create_publisher(CheckpointCorrection, '/checkpoint_correction', 10)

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
        self.declare_parameter('scan_match_max_tilt_deg', 2.5)    # scan plane not level (ramp, bridge ends): no fix (was 4: the plane meets the floor at ~2 m)
        # IMU level at start (owner 2026-12-19, tilt_zero.py): roll / pitch of the first tilt_zero_s seconds count as level. False = raw IMU tilt (simulator).
        self.declare_parameter('tilt_zero_at_start', False)
        self.declare_parameter('tilt_zero_s', 1.0)
        self.declare_parameter('tilt_zero_max_deg', 12.0)
        self.declare_parameter('scan_match_max_gyro', 0.3)        # rad/s: turning faster skews the ~0.1 s scan sweep: no fix (audit L2)
        self.declare_parameter('scan_match_max_jump_m', 0.35)     # a fix moving the estimate more than this needs confirmation
        self.declare_parameter('scan_match_confirm_k', 3)         # this many consecutive fixes must agree for a big jump
        self.declare_parameter('scan_match_confirm_tol_m', 0.25)  # ... within this distance of each other
        self.declare_parameter('scan_match_max_step_m', 0.25)     # a confirmed big jump is applied in steps of at most this
        self.declare_parameter('scan_match_ambig_ratio', 0.8)     # another offset with this fraction of the best score = ambiguous
        self.declare_parameter('scan_match_one_axis_max_m', 0.6)  # one constrained direction only: offsets above this need strong evidence
        self.declare_parameter('scan_match_one_axis_min_eig', 40.0)  # ... an eigenvalue of at least this (a long wall)
        self.declare_parameter('scan_match_use_optional', False)  # landmark map keys optional_segments / optional_circles (low trust, e.g. the random static box): OFF by default
        self.declare_parameter('scan_match_slip_block', False)    # True = no landmark fix while /slip_ratio is bad (CLAUDE.md section 3 says so; the code had it off since 2026-12-03)
        # Self-mapping mode (opt-in): no surveyed map; the node learns static walls / posts from its own scans (self_map.py)
        self.declare_parameter('scan_match_self_map', False)
        self.declare_parameter('self_map_min_obs', 6)             # sightings before a learned feature is used for matching ...
        self.declare_parameter('self_map_min_spread_m', 1.0)      # ... taken from positions at least this far apart
        self.declare_parameter('self_map_max_features', 120)      # map size cap (weakest unconfirmed features go first)
        self.declare_parameter('self_map_build_max_travel_m', 5.0)  # new features only within this odometry travel of the last verified pose
        self.declare_parameter('self_map_drop_misses', 6)         # consecutive scans a feature is expected in view but absent: dropped
        self.declare_parameter('self_map_post_radius_m', 0.06)    # smallest post radius assumed for compact clusters
        self.declare_parameter('self_map_search_m', 1.0)          # coarse match search half-width in this mode (cheaper than the 2.0 of a surveyed map)
        self.declare_parameter('self_map_save_dir', '~/.ros/igvc_maps')
        self.declare_parameter('self_map_status_period_s', 5.0)
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.sm_on = bool(gp('scan_match_enabled'))
        self.sm_period, self.sm_gain = float(gp('scan_match_period_s')), float(gp('scan_match_gain'))
        self.sm_kw = dict(search_m=float(gp('scan_match_search_m')), gate_m=float(gp('scan_match_gate_m')),
                          min_inliers=int(gp('scan_match_min_inliers')), max_rms=float(gp('scan_match_max_rms')),
                          min_eig=float(gp('scan_match_min_eig')),
                          pole_min_features=int(gp('scan_match_pole_min_features')),
                          pole_min_inliers=int(gp('scan_match_pole_min_inliers')),
                          pole_min_eig=float(gp('scan_match_pole_min_eig')),
                          ambig_ratio=float(gp('scan_match_ambig_ratio')),
                          one_axis_max_offset_m=float(gp('scan_match_one_axis_max_m')),
                          one_axis_min_eig=float(gp('scan_match_one_axis_min_eig')))
        self.self_map = None
        self.n_fix_ok = 0
        self.last_reject = ''
        self.n_skipped = 0
        self.prev_xy = None
        self.gate = FixGate(max_jump_m=float(gp('scan_match_max_jump_m')), confirm_k=int(gp('scan_match_confirm_k')),
                            confirm_tol_m=float(gp('scan_match_confirm_tol_m')), max_step_m=float(gp('scan_match_max_step_m')))
        self.n_rejected = 0
        self.sm_min_step, self.sm_max_tilt = float(gp('scan_match_min_step_m')), math.radians(float(gp('scan_match_max_tilt_deg')))
        # Geometry as parameters (default = robot_geometry.yaml, same numbers as before); read once at start
        self.declare_parameter('lidar_x', geo('lidar_x', 0.28))
        self.declare_parameter('lidar_z', geo('lidar_z', geo('wheel_radius', 0.09) + 0.05))
        self.lidar_x = float(self.get_parameter('lidar_x').value)
        self.lidar_h = float(self.get_parameter('lidar_z').value)    # scan plane height above the floor
        self.gz = 0.0
        self.pose_hist = deque(maxlen=100)       # (t, x, y, yaw) from /pose, 2 s at 50 Hz
        self.tilt = 0.0
        self.tilt_zero = (TiltZero(float(self.get_parameter('tilt_zero_s').value), float(self.get_parameter('tilt_zero_max_deg').value), self.get_logger())
                          if self.get_parameter('tilt_zero_at_start').value else None)
        self.sm_last_t = -1e9
        self.segs = self.circ = None
        if self.sm_on:
            lm = gp('landmark_map_file')
            if not lm:
                try:
                    lm = os.path.join(get_package_share_directory('igvc_bringup'), 'config', 'landmark_map.yaml')
                except Exception:
                    lm = ''
            if bool(gp('scan_match_self_map')):
                self.self_map = SelfMap(min_obs=int(gp('self_map_min_obs')), min_spread_m=float(gp('self_map_min_spread_m')),
                                        max_features=int(gp('self_map_max_features')),
                                        build_max_travel_m=float(gp('self_map_build_max_travel_m')),
                                        drop_misses=int(gp('self_map_drop_misses')), post_radius_m=float(gp('self_map_post_radius_m')))
                self.sm_kw['search_m'] = float(gp('self_map_search_m'))
                if lm and os.path.exists(lm):             # a surveyed / earlier-learned map seeds fixed features
                    segs, circ = scan_match.load_map(lm, bool(gp('scan_match_use_optional')))
                    self.self_map.seed(segs, circ)
                self.get_logger().info(f'LiDAR landmark SELF-MAP mode ON (seeded {len(self.self_map.feats)} features from "{lm}"); '
                                       f'learned map is saved to {gp("self_map_save_dir")} on shutdown')
                self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
                self.create_subscription(Imu, '/imu/data', self.imu_cb, qos_profile_sensor_data)
                self.create_timer(float(gp('self_map_status_period_s')), self.status_cb)
            elif lm and os.path.exists(lm):
                self.segs, self.circ = scan_match.load_map(lm, bool(gp('scan_match_use_optional')))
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
        if self.self_map is not None:
            xy = (msg.pose.position.x, msg.pose.position.y)
            if self.prev_xy is not None:
                step = math.hypot(xy[0] - self.prev_xy[0], xy[1] - self.prev_xy[1])
                if step < 0.2:                       # a bigger step is a fix jump, not driving
                    self.self_map.add_travel(step)
            self.prev_xy = xy
        self.pose_hist.append((t, msg.pose.position.x, msg.pose.position.y, yaw))

    def imu_cb(self, msg: Imu):
        q = msg.orientation
        roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
        if self.tilt_zero is not None:
            ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            roll, pitch = self.tilt_zero.update(ts if ts > 0.0 else self.get_clock().now().nanoseconds * 1e-9, roll, pitch)
        self.tilt = max(abs(roll), abs(pitch))
        self.gz = float(msg.angular_velocity.z)

    def scan_cb(self, msg: LaserScan):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.sm_last_t < self.sm_period or not self.pose_hist:
            return
        self.sm_last_t = now
        # No slip guard here: the LiDAR measures position directly, independent of the wheels. Slip is when the speed-based
        # estimate drifts most, so blocking the fix while slipping kept the error in exactly when it grew (2026-12-03).
        if self.tilt > self.sm_max_tilt:
            return
        if bool(self.get_parameter('scan_match_slip_block').value) and slip_blocks_correction(self.last_slip_bad_t, now, self.slip_hold):
            return
        if abs(self.gz) > float(self.get_parameter('scan_match_max_gyro').value):
            return
        ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if msg.scan_time > 0.0:
            ts += 0.5 * msg.scan_time            # the pose in the MIDDLE of the sweep (audit L2)
        t, x, y, yaw = min(self.pose_hist, key=lambda p: abs(p[0] - ts))     # pose at the scan time (the rover moves 6 cm per scan)
        if abs(t - ts) > 0.1:
            return
        r_max = min(8.0, msg.range_max)
        if self.tilt > math.radians(1.0):        # a slightly tilted plane meets the floor: returns beyond that are ground, not landmarks (audit L4)
            r_max = min(r_max, 0.9 * self.lidar_h / math.tan(self.tilt))
        pts = scan_match.scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment, (x, y, yaw), self.lidar_x,
                                        r_min=max(0.15, msg.range_min), r_max=r_max,
                                        self_mask=lidar_self_mask)
        sensor = np.array([x + self.lidar_x * math.cos(yaw), y + self.lidar_x * math.sin(yaw)])
        if self.self_map is not None:
            slip_bad = slip_blocks_correction(self.last_slip_bad_t, now, self.slip_hold)
            r, acc, (dx, dy), why = self.self_map.step(now, pts, sensor, yaw, msg.ranges, msg.angle_min, msg.angle_increment,
                                                       not slip_bad, self.gate, self.sm_gain, self.sm_kw)
            if r is None:
                return
        else:
            r = scan_match.match(pts, self.segs, self.circ, sensor=sensor, **self.sm_kw)
            acc, (dx, dy), why = (False, (0.0, 0.0), '')
        if not r['ok']:
            self.n_rejected += 1 if r['n_in'] > 0 else 0
            if r['n_in'] > 0:          # landmarks in view but no fix: say why (no landmark in view stays quiet)
                self.last_reject = r['reason']
                self.get_logger().info(f'LiDAR fix skipped: {r["reason"]}', throttle_duration_sec=5.0)
            return
        if self.self_map is None:
            acc, (dx, dy), why = self.gate.evaluate(now, r['delta'], self.sm_gain)
        if not acc:
            self.n_rejected += 1
            self.last_reject = why
            self.get_logger().info(f'LiDAR fix REJECTED ({self.n_rejected} so far): {why}; offset ({r["delta"][0]:+.2f}, '
                                   f'{r["delta"][1]:+.2f}) m, {r["n_in"]} pts', throttle_duration_sec=1.0)
            return
        if math.hypot(dx, dy) < self.sm_min_step:
            return
        # The estimate moved on while match() ran (the single-threaded executor could not take /pose meanwhile): the absolute x, y is
        # the NEWEST pose plus the offset, extrapolated to now with the recent velocity (audit L1 / finding 6, 2026-12-03)
        tn, xn, yn, _ = self.pose_hist[-1]
        old = [p for p in self.pose_hist if tn - p[0] <= 0.25]
        if len(old) >= 2 and tn - old[0][0] > 0.05:
            vx, vy = (xn - old[0][1]) / (tn - old[0][0]), (yn - old[0][2]) / (tn - old[0][0])
            lag = max(0.0, min(0.5, self.get_clock().now().nanoseconds * 1e-9 - tn + 0.02))
            xn, yn = xn + vx * lag, yn + vy * lag
        corr = CheckpointCorrection()
        corr.checkpoint_id = SCAN_FIX_ID
        corr.x, corr.y = float(xn + dx), float(yn + dy)
        self.corr_pub.publish(corr)
        self.n_fix_ok += 1
        nseg = len(self.segs) if self.self_map is None else self.self_map.match_nseg
        self.pose_hist.clear()                   # the estimate jumps: older poses no longer match
        self.get_logger().info(f'LiDAR landmark fix: offset ({r["delta"][0]:+.2f}, {r["delta"][1]:+.2f}) m, applied ({dx:+.2f}, {dy:+.2f}); '
                               f'[{why}] landmarks {[("face %d" % i) if i < nseg else ("post %d" % (i - nseg)) for i in r.get("feat_idx", [])]} {r["n_in"]} pts rms {r["rms"]:.3f} eig ({r["eig"][0]:.0f}, {r["eig"][1]:.0f}) at ({xn:.2f}, {yn:.2f})')

    def status_cb(self):
        sm = self.self_map
        ns, nc, n = sm.counts()
        self.get_logger().info(
            f'self-map: {ns + nc} confirmed ({ns} walls, {nc} posts) of {n} features, built {sm.n_built}, dropped {sm.n_dropped}; '
            f'fixes applied {self.n_fix_ok}, rejected {self.n_rejected}'
            f'{(" (last: " + self.last_reject + ")") if self.last_reject else ""}; travel since verified pose {sm.travel:.1f} m, '
            f'scans {sm.n_scans}')

    def save_map(self):
        if self.self_map is None:
            return
        try:
            path = self.self_map.save(self.get_parameter('self_map_save_dir').value)
            self.get_logger().info(f'self-map saved: {path}' if path else 'self-map: nothing confirmed, no file written')
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'self-map save failed: {e}')

    def slip_cb(self, msg: SlipRatio):
        if slip_is_bad(msg.ratio, msg.traction_loss, self.slip_limit):
            self.last_slip_bad_t = self.get_clock().now().nanoseconds * 1e-9


def main(args=None):
    rclpy.init(args=args)
    node = CheckpointCorrectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_map()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
