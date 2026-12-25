"""pose_fix_node: single-axis pose fixes at known floor features (zone-mat edges from /zone_edge, ramp foot from the IMU pitch).

Publishes /checkpoint_correction with checkpoint_id 210..213 (axis_fix.py). NEEDS OWNER OK: new id range on an existing message.
Reads /pose, /zone_edge (zone_edge_node, launch arg zone_detect), /imu/data, /slip_ratio. Heading is never corrected.
A fix is blocked while /slip_ratio reports slipping (same rule as the landmark fix) and when it is outside `fix_gate_m` of the estimate.
Every fix and every rejected candidate is logged with its size.
"""
import bisect
import math

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from igvc_msgs.msg import CheckpointCorrection, SlipRatio
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from igvc_localization.tilt_zero import TiltZero

from igvc_localization.axis_fix import (ID_EDGE_X, ID_EDGE_Y, ID_RAMP_X, ID_RAMP_Y, ID_SIDE_Y, PitchRise, edge_fix, fit_side_line, load_optional_fix_map, pixel_ground, ramp_fix,
                                         side_line_fix)
from sensor_msgs.msg import Image
from igvc_localization.checkpoint_correction_node import slip_blocks_correction, slip_is_bad


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PoseFixNode(Node):
    def __init__(self):
        super().__init__('pose_fix_node')
        self.declare_parameter('fix_map_file', '')            # the venue map YAML (competition_2026_map.yaml): keys fix_edges and ramp_feet
        self.declare_parameter('edge_fix_enabled', True)
        self.declare_parameter('ramp_fix_enabled', True)
        self.declare_parameter('side_fix_enabled', False)     # y fix from the long side tape of the zone mats (bottom camera, needs fix_lines in the map)
        self.declare_parameter('side_image_topic', '/camera_down/image_raw')
        self.declare_parameter('side_hsv_low', [20, 100, 100])
        self.declare_parameter('side_hsv_high', [40, 255, 255])
        self.declare_parameter('side_stride', 4)
        self.declare_parameter('side_min_gap_s', 1.0)
        self.declare_parameter('fix_gate_m', 0.8)
        self.declare_parameter('tape_width_m', 0.05)
        self.declare_parameter('ramp_lead_m', 0.05)           # base_link distance behind the ramp foot (along the travel direction) when the pitch passes pitch_on_deg. 0.05 m = MEASURED in Gazebo (GT at the 3.5 deg crossing); the real rover needs its own floor measurement
        self.declare_parameter('pitch_on_deg', 3.5)
        # IMU level at start (owner 2026-12-19, tilt_zero.py): roll / pitch of the first tilt_zero_s seconds count as level. False = raw IMU tilt (simulator).
        self.declare_parameter('tilt_zero_at_start', False)
        self.declare_parameter('tilt_zero_s', 1.0)
        self.declare_parameter('tilt_zero_max_deg', 12.0)
        self.declare_parameter('edge_min_gap_s', 0.4)         # at most one edge fix per this time
        self.declare_parameter('slip_block_ratio', 0.25)
        self.declare_parameter('slip_hold_s', 3.0)
        gp = self.get_parameter
        path = str(gp('fix_map_file').value)
        self.map = load_optional_fix_map(path)
        self.hist = []                                          # [(t, x, y, yaw)] of /pose
        self.pose = None
        self.last_slip_bad_t = None
        self.last_edge_fix_t = -1e9
        self.pitch = PitchRise(on_deg=float(gp('pitch_on_deg').value))
        self.tilt_zero = (TiltZero(float(self.get_parameter('tilt_zero_s').value), float(self.get_parameter('tilt_zero_max_deg').value), self.get_logger())
                          if self.get_parameter('tilt_zero_at_start').value else None)
        self.n_fix = 0
        self.pending_ramp = None                                # (t, r, est x, est y) of a ramp event that slip blocked; applied when the slip clears (max ramp_pending_s)
        self.declare_parameter('ramp_pending_s', 6.0)
        self.create_timer(0.2, self._pending_tick)
        self.pub = self.create_publisher(CheckpointCorrection, '/checkpoint_correction', 10)
        self.create_subscription(PoseStamped, '/pose', self._pose_cb, 10)
        self.create_subscription(PointStamped, '/zone_edge', self._edge_cb, 10)
        self.create_subscription(Imu, '/imu/data', self._imu_cb, qos_profile_sensor_data)
        self.create_subscription(SlipRatio, '/slip_ratio', self._slip_cb, 10)
        self.side_i, self.last_side_fix_t = 0, -1e9
        if self.get_parameter('side_fix_enabled').value:
            from igvc_description.geometry import geo
            self.cam = dict(hfov=geo('camera_down_hfov', 1.4), cam_x=geo('camera_down_x', 0.24), cam_z=geo('camera_down_z', 0.39), pitch=geo('camera_down_pitch', 1.571))
            self.create_subscription(Image, self.get_parameter('side_image_topic').value, self._side_cb, qos_profile_sensor_data)
        self.get_logger().info(f'pose_fix_node: {len(self.map["edges"])} zone edges, {len(self.map["ramps"])} ramp feet from "{path}"; gate {gp("fix_gate_m").value} m')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _pose_cb(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p = (t, m.pose.position.x, m.pose.position.y, _yaw(m.pose.orientation))
        self.pose = p
        self.hist.append(p)
        if len(self.hist) > 400:
            del self.hist[:100]

    def _pose_at(self, t):
        if not self.hist:
            return None
        ts = [h[0] for h in self.hist]
        i = bisect.bisect_left(ts, t)
        if i <= 0:
            return self.hist[0][1:]
        if i >= len(ts):
            return self.hist[-1][1:]
        a, b = self.hist[i - 1], self.hist[i]
        f = (t - a[0]) / max(b[0] - a[0], 1e-6)
        return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), b[3])

    def _slip_cb(self, m):
        if slip_is_bad(m.ratio, m.traction_loss, self.get_parameter('slip_block_ratio').value):
            self.last_slip_bad_t = self._now()

    def _blocked(self, what):
        if slip_blocks_correction(self.last_slip_bad_t, self._now(), float(self.get_parameter('slip_hold_s').value)):
            self.get_logger().warn(f'{what} fix blocked: the wheels are slipping')
            return True
        return False

    def _send(self, cid, axis, value, other, text):
        msg = CheckpointCorrection()
        msg.x, msg.y = (float(value), float(other)) if axis == 'x' else (float(other), float(value))
        msg.checkpoint_id = int(cid)
        self.pub.publish(msg)
        self.n_fix += 1
        self.get_logger().info(f'>>> axis fix #{self.n_fix}: {text}')

    def _edge_cb(self, m):
        if not self.get_parameter('edge_fix_enabled').value or self.pose is None:
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self._now() - self.last_edge_fix_t < float(self.get_parameter('edge_min_gap_s').value):
            return
        p = self._pose_at(t)
        if p is None:
            return
        gp = self.get_parameter
        r = edge_fix(p, float(m.point.x), self.map['edges'], float(gp('tape_width_m').value), float(gp('fix_gate_m').value))
        if r is None:
            self.get_logger().info(f'zone edge at {m.point.x:.2f} m ahead matches no known edge (pose {p[0]:.2f}, {p[1]:.2f}, yaw {math.degrees(p[2]):.0f} deg): ignored', throttle_duration_sec=2.0)
            return
        if self._blocked('edge'):
            return
        cur = self.pose
        # the measurement is of the image time; apply the SAME offset to the pose of now (the rover moved since)
        now_val = (cur[1] if r['axis'] == 'x' else cur[2]) + r['delta']
        self.last_edge_fix_t = self._now()
        self._send(ID_EDGE_X if r['axis'] == 'x' else ID_EDGE_Y, r['axis'], now_val, cur[2] if r['axis'] == 'x' else cur[1],
                   f'zone edge {r["name"]}: {r["axis"]} {r["delta"]:+.3f} m (edge seen {r["d_meas"]:.2f} m ahead, predicted {r["d_pred"]:.2f} m)')

    def _side_cb(self, m):
        self.side_i += 1
        if self.pose is None or self.side_i % int(self.get_parameter('side_stride').value) or not self.map['lines']:
            return
        if self._now() - self.last_side_fix_t < float(self.get_parameter('side_min_gap_s').value):
            return
        import cv2
        import numpy as np
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p = self._pose_at(t)
        if p is None:
            return
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
        bgr = cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == 'rgb8' else a[:, :, :3]
        gp = self.get_parameter
        mask = cv2.inRange(cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV), np.array(gp('side_hsv_low').value, np.uint8), np.array(gp('side_hsv_high').value, np.uint8)) > 0
        mask[: int(0.12 * m.height)] = False                         # far rows: the ground resolution is too coarse
        vs, us = np.nonzero(mask)
        if len(us) < 80:
            return
        gx, gy, ok = pixel_ground(us, vs, m.width, m.height, self.cam['hfov'], self.cam['cam_x'], self.cam['cam_z'], self.cam['pitch'])
        gx, gy = gx[ok], gy[ok]
        c, s = math.cos(p[2]), math.sin(p[2])
        wx, wy = p[0] + c * gx - s * gy, p[1] + s * gx + c * gy
        line = fit_side_line(wx, wy)
        r = side_line_fix(p, line, self.map['lines'], float(gp('fix_gate_m').value))
        if r is None:
            if line is not None:
                self.get_logger().info(f'side tape line y {line["y"]:.2f} ({line["n"]} px, {line["length"]:.1f} m long) matches no known mat side: ignored', throttle_duration_sec=3.0)
            return
        if self._blocked('side-line'):
            return
        cur = self.pose
        self.last_side_fix_t = self._now()
        self._send(ID_SIDE_Y, 'y', cur[2] + r['delta'], cur[1], f'side tape line {r["name"]}: y {r["delta"]:+.3f} m ({r["n"]} px over {r["length"]:.1f} m)')

    def _imu_cb(self, m):
        q = m.orientation
        if self.tilt_zero is not None:                       # keep learning the level even while ramp_fix is off or no pose yet
            ts = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))
            pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
            pitch = self.tilt_zero.update(ts if ts > 0.0 else self._now(), roll, pitch)[1]
        if not self.get_parameter('ramp_fix_enabled').value or self.pose is None:
            return
        if self.tilt_zero is None:
            pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))   # REP 103: positive = nose down
        if not self.pitch.update(self._now(), -pitch):
            return
        gp = self.get_parameter
        cur = self.pose
        r = ramp_fix((cur[1], cur[2], cur[3]), self.map['ramps'], float(gp('ramp_lead_m').value), float(gp('fix_gate_m').value))
        if r is None:
            self.get_logger().info('nose-up pitch edge matches no ramp foot (outside the gate or the wrong heading): ignored')
            return
        if self._blocked('ramp'):
            self.pending_ramp = (self._now(), r, cur[1], cur[2])      # the slip block must not eat the only chance: keep the event and apply it when the wheels grip again
            return
        self._send_ramp(r, cur, 0.0, 0.0)

    def _send_ramp(self, r, cur, dx, dy):
        # dx, dy = how far the ESTIMATE moved since the event (the fix value was valid at the event time): the same displacement is added to the fix value
        val = r['value'] + (dx if r['axis'] == 'x' else dy)
        delta = r['delta']                                       # offset measured at the event time
        self._send(ID_RAMP_X if r['axis'] == 'x' else ID_RAMP_Y, r['axis'], val, cur[2] if r['axis'] == 'x' else cur[1],
                   f'ramp foot {r["name"]}: {r["axis"]} {delta:+.3f} m' + (f' (held back by slip, applied late, rover moved {math.hypot(dx, dy):.2f} m since)' if dx or dy else ''))

    def _pending_tick(self):
        if self.pending_ramp is None or self.pose is None:
            return
        t, r, ex, ey = self.pending_ramp
        if self._now() - t > float(self.get_parameter('ramp_pending_s').value):
            self.get_logger().warn('ramp fix dropped: slip did not clear in time')
            self.pending_ramp = None
            return
        if slip_blocks_correction(self.last_slip_bad_t, self._now(), float(self.get_parameter('slip_hold_s').value)):
            return
        cur = self.pose
        self.pending_ramp = None
        self._send_ramp(r, cur, cur[1] - ex, cur[2] - ey)


def main(args=None):
    rclpy.init(args=args)
    node = PoseFixNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
