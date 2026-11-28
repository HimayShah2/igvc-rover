import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, Vector3Stamped
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32
from igvc_msgs.msg import EncoderState, SlipRatio

from igvc_localization.speed_fusion import SpeedFusion
try:
    from igvc_description.geometry import geo
except ImportError:  # geometry yaml package not installed: keep the built-in defaults
    def geo(name, default, logger=None):
        return default


class SlipDetectorNode(Node):
    """
    Traction-loss detector WITHOUT wheel encoders (the real rover has none).

    Wheel speed  v_wheel: the motor model (k * v_cmd * V_batt / V_nom, first-order lag, the same law as pose_estimator_node),
                          or the encoder speed when `wheel_source` is 'encoders' (only if encoders are fitted later).
    Ground speed v_ground: camera ground speed /vo_speed (quality >= q_min), compared with the wheel speed at the camera
                           sample's stamp (middle of its frame interval), so camera latency is not read as slip.
    Formula: s = |v_wheel - v_ground| / (|v_wheel| + epsilon), low-pass filtered (tau_s).
    No camera sample for `vo_timeout` s, or the rover (model) is nearly still: s = 0 and traction_loss = False
    (no evidence of slip; the ratio is unknown, not zero, so consumers must not read it as "good traction").
    """

    def __init__(self):
        super().__init__('slip_detector_node')

        # 0.25 (was 0.35): the ratio is low-pass filtered and normalised by |v_wheel| + 0.1, so 30 % slip settles below 0.30
        # and never crossed 0.35; 0.25 flags it while camera noise on a good floor stays well below.
        self.declare_parameter('slip_threshold', 0.25)
        self.declare_parameter('wheel_source', 'model')       # 'model' (no encoders) | 'encoders'
        self.declare_parameter('motor_gain', 1.0)
        self.declare_parameter('motor_tau', 0.25)
        self.declare_parameter('nominal_voltage', 12.0)
        self.declare_parameter('q_min', 0.3)
        self.declare_parameter('vo_timeout', 0.5)
        self.declare_parameter('tau_s', 0.5)
        self.declare_parameter('wheel_radius', geo('wheel_radius', 0.10, self.get_logger()))
        self.declare_parameter('encoder_cpr', 39524)
        self.threshold = float(self.get_parameter('slip_threshold').value)
        self.q_min = float(self.get_parameter('q_min').value)
        self.vo_timeout = float(self.get_parameter('vo_timeout').value)
        self.tau_s = float(self.get_parameter('tau_s').value)
        self.wheel_source = str(self.get_parameter('wheel_source').value)

        # motor model only (no camera fed in): v_model = k * lagged nominal speed
        self.model = SpeedFusion(k=self.get_parameter('motor_gain').value, v_nom=self.get_parameter('nominal_voltage').value,
                                 tau=self.get_parameter('motor_tau').value)
        self.v_enc = 0.0
        self.enc_hist = []          # (t, v_enc) when wheel_source == 'encoders'
        self.slip = 0.0
        self.last_vo = None         # arrival time of the last usable camera sample
        self.last_step_ns = None

        self.create_subscription(Twist, '/cmd_vel', lambda m: self.model.set_command(m.linear.x, m.angular.z), 10)
        self.create_subscription(Float32, '/battery_voltage', lambda m: self.model.set_battery(m.data), 10)
        self.create_subscription(Imu, '/imu/data', lambda m: self.model.set_gyro(m.angular_velocity.z), qos_profile_sensor_data)
        self.create_subscription(Vector3Stamped, '/vo_speed', self.vo_cb, 10)
        if self.wheel_source == 'encoders':
            self.create_subscription(EncoderState, '/encoder_state', self.enc_cb, 10)
        self.slip_pub = self.create_publisher(SlipRatio, '/slip_ratio', 10)

        self.create_timer(0.02, self.step_model)               # 50 Hz model
        self.create_timer(0.1, self.publish_slip)              # 10 Hz output

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def step_model(self):
        now_ns = self.get_clock().now().nanoseconds
        if self.last_step_ns is not None and now_ns > self.last_step_ns:
            self.model.step((now_ns - self.last_step_ns) * 1e-9, now_ns * 1e-9)
        self.last_step_ns = now_ns

    def enc_cb(self, msg: EncoderState):
        cpr = self.get_parameter('encoder_cpr').value
        radius = self.get_parameter('wheel_radius').value
        avg_ticks = sum(msg.ticks) / 6.0
        self.v_enc = (avg_ticks * 2.0 * math.pi * radius / cpr) / 0.02     # 50 Hz packets
        self.enc_hist.append((self._now(), self.v_enc))
        self.enc_hist = self.enc_hist[-150:]

    def _wheel_at(self, t):
        if self.wheel_source == 'encoders':
            if not self.enc_hist:
                return None
            return min(self.enc_hist, key=lambda e: abs(e[0] - t))[1]
        n = self.model._n_at(t)
        return None if n is None else self.model.k * n

    def vo_cb(self, msg: Vector3Stamped):
        if msg.vector.z < self.q_min:
            return
        now = self._now()
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t <= 0.0 or abs(now - t) > 2.0:
            t = now
        v_wheel = self._wheel_at(t)
        if v_wheel is None or abs(v_wheel) < 0.05:
            return
        eps = 0.1
        s = abs(v_wheel - msg.vector.x) / (abs(v_wheel) + eps)
        a = min(1.0, 0.1 / self.tau_s)
        self.slip += a * (min(1.0, s) - self.slip)
        self.last_vo = now

    def publish_slip(self):
        fresh = self.last_vo is not None and self._now() - self.last_vo <= self.vo_timeout
        ratio = self.slip if fresh else 0.0
        msg = SlipRatio()
        msg.ratio = float(min(1.0, ratio))
        msg.traction_loss = bool(fresh and ratio > self.threshold)
        self.slip_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SlipDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
