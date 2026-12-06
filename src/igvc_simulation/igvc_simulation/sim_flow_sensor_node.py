"""SIM ONLY: downward optical-flow + ToF sensor model (MicoAir MTF-02P class) -> /vo_speed.

Source is the rover's TRUE motion from Gazebo (/world/<world>/dynamic_pose/info, read with gz transport like the test harness;
no ros_gz bridge is added). Body-frame velocity comes from successive true poses, then the sensor errors are added:
  - scale error (default +3 %), Gaussian noise (grows as the quality falls), random dropouts (quality 0);
  - ToF height = mount height / cos(tilt) from the true roll and pitch; quality 0 when it leaves [min_height_m, max_height_m]
    or the tilt is above max_tilt_deg (the flow cannot track);
  - fewer features on a uniform floor: quality is texture_quality_low inside `low_texture_zones` (flat x0,y0,x1,y1,... in the
    world frame), else quality_nominal; quality also falls a little with speed (motion blur);
  - quality 0 for an implausible jump (teleport of the test harness: implied speed above max_speed_mps).
Publishes geometry_msgs/Vector3Stamped on /vo_speed at rate_hz: x forward, y lateral (+ left), z quality [0, 1] (0 = ignore).
Consumers: pose_estimator_node (speed_source 'flow', or 'fused' / StallGuard). Started by simulation.launch.py BY DEFAULT
(sim_flow:=true and IGVC_SIM_FLOW unset or not 0); sim_flow:=false or IGVC_SIM_FLOW=0 turns it off. On the real rover the MTF-02P is read by the Mega and forwarded as frame 0x04; serial_bridge_node publishes it on /vo_speed only when enable_flow_vo is true (default false; bench items UNVERIFIED).
"""
import math
import random
import threading
import time
from typing import Sequence, Tuple

import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from igvc_control.micolink_flow import FlowConfig, FlowGeometry, FlowPipeline, roll_pitch_from_quat


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def tilt_of(q) -> float:
    """Angle between the body z axis and world z (rad), from a quaternion with w, x, y, z fields."""
    return math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (q.x * q.x + q.y * q.y))))


def body_rates(q0, q1, dt: float) -> Tuple[float, float, float]:
    """Body-frame angular velocity (rad/s) between two unit quaternions (w, x, y, z), dt seconds apart: q_rel = q0^-1 * q1."""
    w0, x0, y0, z0 = q0
    w1, x1, y1, z1 = q1
    w = w0 * w1 + x0 * x1 + y0 * y1 + z0 * z1
    x = w0 * x1 - x0 * w1 - y0 * z1 + z0 * y1
    y = w0 * y1 + x0 * z1 - y0 * w1 - z0 * x1
    z = w0 * z1 - x0 * y1 + y0 * x1 - z0 * w1
    if w < 0.0:
        w, x, y, z = -w, -x, -y, -z
    n = math.sqrt(x * x + y * y + z * z)
    if n < 1e-9 or dt <= 0.0:
        return 0.0, 0.0, 0.0
    ang = 2.0 * math.atan2(n, w)
    k = ang / (n * dt)
    return x * k, y * k, z * k


def raw_flow_rate(vx_s: float, vy_s: float, height: float, wx: float, wy: float, scale_err: float) -> Tuple[float, float]:
    """What a down-looking flow sensor reports (angular rate, rad/s, rover axes) for a sensor-point ground velocity (vx_s, vy_s) at a
    vertical height, with true body rates wx (roll), wy (pitch): ang_x = vx/h - wy, ang_y = vy/h + wx, times the sensor scale error.
    This is the exact inverse of micolink_flow.compensate_flow."""
    k = 1.0 + scale_err
    return k * (vx_s / height - wy), k * (vy_s / height + wx)


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def tof_height(mount_z_m: float, tilt_rad: float) -> float:
    """ToF range to the floor for a sensor mounted mount_z_m above it, with the body tilted by tilt_rad."""
    c = math.cos(tilt_rad)
    return mount_z_m / c if c > 1e-3 else float('inf')


def tof_valid(height_m: float, tilt_rad: float, min_height_m: float = 0.08, max_height_m: float = 6.0,
              max_tilt_deg: float = 40.0) -> bool:
    return min_height_m <= height_m <= max_height_m and math.degrees(tilt_rad) <= max_tilt_deg


def in_zones(x: float, y: float, zones: Sequence[float]) -> bool:
    """True when (x, y) is inside one of the axis-aligned rectangles in the flat list x0, y0, x1, y1, ..."""
    for i in range(0, len(zones) - 3, 4):
        if min(zones[i], zones[i + 2]) <= x <= max(zones[i], zones[i + 2]) and min(zones[i + 1], zones[i + 3]) <= y <= max(zones[i + 1], zones[i + 3]):
            return True
    return False


def body_velocity(p0: Tuple[float, float, float], p1: Tuple[float, float, float], dt: float,
                  height_m: float, min_height_m: float = 0.08, quality_nominal: float = 0.8) -> Tuple[float, float, float]:
    """(vx, vy, quality) in the body frame from two true poses (x, y, yaw) dt seconds apart.

    The displacement is rotated into the mean heading. Pure rotation about the sensor point gives ~0 speed.
    Quality is 0 when dt <= 0 or the ToF height is below min_height_m (flow cannot track), else quality_nominal.
    """
    if dt <= 0.0:
        return 0.0, 0.0, 0.0
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    yaw = p0[2] + 0.5 * wrap(p1[2] - p0[2])
    c, s = math.cos(yaw), math.sin(yaw)
    vx = (c * dx + s * dy) / dt
    vy = (-s * dx + c * dy) / dt
    q = 0.0 if height_m < min_height_m else float(quality_nominal)
    return vx, vy, q


def sensor_quality(q_floor: float, speed: float, tof_ok: bool, rng_u: float, dropout: float, jump: bool,
                   blur_per_mps: float = 0.15) -> float:
    """Quality in [0, 1]: floor texture quality, minus motion blur, 0 on invalid ToF, a dropout draw or a pose jump."""
    if not tof_ok or jump or rng_u < dropout:
        return 0.0
    return max(0.0, min(1.0, q_floor - blur_per_mps * min(abs(speed), 1.0)))


def corrupt(vx: float, vy: float, q: float, scale_err: float, noise_std: float, rng: random.Random) -> Tuple[float, float]:
    """Scale error and noise (noise std divided by sqrt of quality / 0.8: weaker features, noisier flow)."""
    k = 1.0 + scale_err
    n = noise_std * math.sqrt(0.8 / max(q, 0.1))
    return k * vx + rng.gauss(0.0, n), k * vy + rng.gauss(0.0, n)


class SimFlowSensorNode(Node):
    def __init__(self):
        super().__init__('sim_flow_sensor_node')
        self.declare_parameter('flow_noise_std', 0.02)
        self.declare_parameter('flow_scale_err', 0.03)
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('dropout_prob', 0.02)
        self.declare_parameter('min_height_m', 0.08)
        self.declare_parameter('max_height_m', 6.0)
        self.declare_parameter('max_tilt_deg', 40.0)
        self.declare_parameter('flow_mount_z_m', 0.12)
        self.declare_parameter('quality_nominal', 0.8)
        self.declare_parameter('texture_quality_low', 0.4)
        self.declare_parameter('low_texture_zones', [0.0])      # flat x0,y0,x1,y1,... (a single 0.0 = none)
        self.declare_parameter('max_speed_mps', 2.0)
        self.declare_parameter('world', 'igvc_arena')
        self.declare_parameter('model', 'igvc_rover')
        self.declare_parameter('flow_pos_x', 0.0)       # m, sensor position in base_link. The planned mount is NOT known: 0.0 = at the rotation centre
        self.declare_parameter('flow_pos_y', 0.0)
        self.declare_parameter('compensate_flow', True)  # False: no tilt / gyro / offset compensation (shows what it is worth)
        g = lambda n: self.get_parameter(n).value
        self.noise, self.scale = float(g('flow_noise_std')), float(g('flow_scale_err'))
        self.dropout, self.min_h, self.max_h = float(g('dropout_prob')), float(g('min_height_m')), float(g('max_height_m'))
        self.max_tilt = float(g('max_tilt_deg'))
        self.mount_z, self.q_nom, self.q_low = float(g('flow_mount_z_m')), float(g('quality_nominal')), float(g('texture_quality_low'))
        self.zones = [float(v) for v in g('low_texture_zones')]
        self.max_speed = float(g('max_speed_mps'))
        self.model = str(g('model'))
        self.rng = random.Random()
        self.lock = threading.Lock()
        self.latest = None      # (x, y, yaw, tilt, gz_stamp_s, quaternion w x y z)
        self.pos = (float(g('flow_pos_x')), float(g('flow_pos_y')))
        geo = FlowGeometry(pos_x=self.pos[0], pos_y=self.pos[1], min_range_m=self.min_h)
        if not bool(g('compensate_flow')):
            geo.compensate_tilt = geo.compensate_gyro = geo.compensate_offset = False
        self.pipe = FlowPipeline(FlowConfig(), geo)
        self.create_subscription(Imu, '/imu/data', self._imu_cb, qos_profile_sensor_data)
        self._t_log = 0.0
        self._d_true = self._d_flow = self._d_sig = 0.0      # distance while q >= 0.3: truth, published, published with the raw (uncompensated) height
        self.prev = None
        from gz.transport13 import Node as GzNode          # imported here so the pure helpers can be unit-tested without gz
        from gz.msgs10.pose_v_pb2 import Pose_V
        self.gz = GzNode()
        topic = f"/world/{g('world')}/dynamic_pose/info"
        if not self.gz.subscribe(Pose_V, topic, self._gz_cb):
            self.get_logger().error(f'cannot subscribe to {topic}')
        self.pub = self.create_publisher(Vector3Stamped, '/vo_speed', 10)
        self.create_timer(1.0 / max(1.0, float(g('rate_hz'))), self.tick)
        self.get_logger().info(f'sim flow sensor on: noise {self.noise} m/s, scale err {self.scale}, dropout {self.dropout}, '
                               f'mount z {self.mount_z} m (valid {self.min_h}..{self.max_h} m, tilt <= {self.max_tilt} deg), '
                               f'low-texture zones {len(self.zones) // 4}')

    def _imu_cb(self, msg):
        o = msg.orientation
        roll, pitch = roll_pitch_from_quat(o.w, o.x, o.y, o.z)
        self.pipe.set_imu(msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z, roll, pitch)

    def _gz_cb(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        for p in msg.pose:
            if p.name == self.model:
                with self.lock:
                    o = p.orientation
                    self.latest = (p.position.x, p.position.y, yaw_of(o), tilt_of(o), t, (o.w, o.x, o.y, o.z))
                return

    def tick(self):
        with self.lock:
            cur = self.latest
        prev, self.prev = self.prev, cur
        if cur is None or prev is None or cur[4] <= prev[4]:
            return
        dt = cur[4] - prev[4]
        roll_c, pitch_c = roll_pitch_from_quat(*cur[5])
        h_vert = self.mount_z - self.pos[0] * math.sin(pitch_c)     # nose down lowers a sensor mounted ahead of the rotation centre
        height = tof_height(h_vert, cur[3])                         # slant range along the sensor axis
        tof_ok = tof_valid(height, cur[3], self.min_h, self.max_h, self.max_tilt)
        vx, vy, _ = body_velocity(prev[:3], cur[:3], dt, height, self.min_h, self.q_nom)
        jump = math.hypot(vx, vy) > self.max_speed         # a teleport of the test harness, not motion
        q_floor = self.q_low if in_zones(cur[0], cur[1], self.zones) else self.q_nom
        q = sensor_quality(q_floor, vx, tof_ok, self.rng.random(), self.dropout, jump)
        # The sensor sees the ground speed at ITS point (yaw-rate lever arm), as an angular rate that also contains the body pitch / roll
        # rates, at the true vertical height; the ToF gives the slant range. Then the SAME pipeline as the real rover converts it.
        wx, wy, wz = body_rates(prev[5], cur[5], dt)
        vxs, vys = vx - wz * self.pos[1], vy + wz * self.pos[0]
        ax, ay = raw_flow_rate(vxs, vys, h_vert, wx, wy, self.scale)
        n = self.noise * math.sqrt(0.8 / max(q, 0.1)) / h_vert
        ax += self.rng.gauss(0.0, n)
        ay += self.rng.gauss(0.0, n)
        out = Vector3Stamped()
        now = self.get_clock().now()
        out.header.stamp = now.to_msg()
        out.header.frame_id = 'base_link'
        rng_m = height if tof_ok else 0.0
        ox, oy, oq = self.pipe.convert(ax * 100.0, ay * 100.0, rng_m, q, now.nanoseconds * 1e-9)
        out.vector.x, out.vector.y, out.vector.z = (ox, oy, oq) if oq > 0.0 else (0.0, 0.0, 0.0)
        if oq >= 0.3:
            self._d_true += vx * dt
            self._d_flow += ox * dt
        if now.nanoseconds * 1e-9 - self._t_log > 5.0:
            self._t_log = now.nanoseconds * 1e-9
            self.get_logger().info(f'flow samples lost {self.pipe.n_lost}/{self.pipe.n_in}, flow/truth distance {self._d_flow:.3f}/{self._d_true:.3f} (range below {self.min_h} m, quality 0 or tof invalid) '
                                   f'wall={time.time():.1f}')
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = SimFlowSensorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
