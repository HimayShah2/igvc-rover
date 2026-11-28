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
Consumers: pose_estimator_node (speed_source 'flow', or 'fused' / StallGuard). Started by simulation.launch.py only with
IGVC_SIM_FLOW=1 or sim_flow:=true. The real sensor needs a UART driver (MTF-02P datasheet; not in the repo).
"""
import math
import random
import threading
from typing import Sequence, Tuple

import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def tilt_of(q) -> float:
    """Angle between the body z axis and world z (rad), from a quaternion with w, x, y, z fields."""
    return math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (q.x * q.x + q.y * q.y))))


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
        self.latest = None      # (x, y, yaw, tilt, gz_stamp_s)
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

    def _gz_cb(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        for p in msg.pose:
            if p.name == self.model:
                with self.lock:
                    self.latest = (p.position.x, p.position.y, yaw_of(p.orientation), tilt_of(p.orientation), t)
                return

    def tick(self):
        with self.lock:
            cur = self.latest
        prev, self.prev = self.prev, cur
        if cur is None or prev is None or cur[4] <= prev[4]:
            return
        dt = cur[4] - prev[4]
        height = tof_height(self.mount_z, cur[3])
        tof_ok = tof_valid(height, cur[3], self.min_h, self.max_h, self.max_tilt)
        vx, vy, _ = body_velocity(prev[:3], cur[:3], dt, height, self.min_h, self.q_nom)
        jump = math.hypot(vx, vy) > self.max_speed         # a teleport of the test harness, not motion
        q_floor = self.q_low if in_zones(cur[0], cur[1], self.zones) else self.q_nom
        q = sensor_quality(q_floor, vx, tof_ok, self.rng.random(), self.dropout, jump)
        ox, oy = corrupt(vx, vy, q, self.scale, self.noise, self.rng)
        out = Vector3Stamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'
        out.vector.x, out.vector.y, out.vector.z = (ox, oy, q) if q > 0.0 else (0.0, 0.0, 0.0)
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
