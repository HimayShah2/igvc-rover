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
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from igvc_localization.axis_fix import (ID_EDGE_X, ID_EDGE_Y, ID_RAMP_X, ID_RAMP_Y, PitchRise, edge_fix, load_fix_map, ramp_fix)
from igvc_localization.checkpoint_correction_node import slip_blocks_correction, slip_is_bad


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PoseFixNode(Node):
    def __init__(self):
        super().__init__('pose_fix_node')
        self.declare_parameter('fix_map_file', '')            # the venue map YAML (competition_2026_map.yaml): keys fix_edges and ramp_feet
        self.declare_parameter('edge_fix_enabled', True)
        self.declare_parameter('ramp_fix_enabled', True)
        self.declare_parameter('fix_gate_m', 0.8)
        self.declare_parameter('tape_width_m', 0.05)
        self.declare_parameter('ramp_lead_m', 0.05)           # base_link distance behind the ramp foot (along the travel direction) when the pitch passes pitch_on_deg. 0.05 m = MEASURED in Gazebo (GT at the 3.5 deg crossing); the real rover needs its own floor measurement
        self.declare_parameter('pitch_on_deg', 3.5)
        self.declare_parameter('edge_min_gap_s', 0.4)         # at most one edge fix per this time
        self.declare_parameter('slip_block_ratio', 0.25)
        self.declare_parameter('slip_hold_s', 3.0)
        gp = self.get_parameter
        path = str(gp('fix_map_file').value)
        self.map = load_fix_map(path) if path else dict(edges=[], ramps=[])
        self.hist = []                                          # [(t, x, y, yaw)] of /pose
        self.pose = None
        self.last_slip_bad_t = None
        self.last_edge_fix_t = -1e9
        self.pitch = PitchRise(on_deg=float(gp('pitch_on_deg').value))
        self.n_fix = 0
        self.pending_ramp = None                                # (t, r, est x, est y) of a ramp event that slip blocked; applied when the slip clears (max ramp_pending_s)
        self.declare_parameter('ramp_pending_s', 6.0)
        self.create_timer(0.2, self._pending_tick)
        self.pub = self.create_publisher(CheckpointCorrection, '/checkpoint_correction', 10)
        self.create_subscription(PoseStamped, '/pose', self._pose_cb, 10)
        self.create_subscription(PointStamped, '/zone_edge', self._edge_cb, 10)
        self.create_subscription(Imu, '/imu/data', self._imu_cb, qos_profile_sensor_data)
        self.create_subscription(SlipRatio, '/slip_ratio', self._slip_cb, 10)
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

    def _imu_cb(self, m):
        if not self.get_parameter('ramp_fix_enabled').value or self.pose is None:
            return
        q = m.orientation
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
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
