import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import PoseStamped, TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist, Vector3Stamped
from std_msgs.msg import Float32
from igvc_localization.speed_fusion import SpeedFusion
from igvc_localization.flow_imu_fusion import FlowImuFusion
from igvc_msgs.msg import EncoderState, CheckpointCorrection, SlipRatio
import tf2_ros
try:
    from igvc_description.geometry import geo
except ImportError:  # geometry yaml package not installed: keep the built-in defaults
    def geo(name, default, logger=None):
        return default


def quaternion_to_yaw(q: Quaternion) -> float:
    """Extract planar yaw angle (radians) from geometry_msgs/Quaternion."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def yaw_to_quaternion(yaw: float) -> Quaternion:
    """Convert planar yaw angle to geometry_msgs/Quaternion."""
    q = Quaternion()
    q.w = math.cos(yaw / 2.0)
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    return q


# Node defaults of the stall guard. The guard needs /vo_speed (flow sensor) or /slip_ratio as evidence and stays inactive without them, so
# it is on by default. v_min 0.04: the pick station creeps at 0.05-0.11 m/s and a blocked rover (pedestal, wall) spins its wheels at that speed
# (S4b 2026-12-02: /pose ran 0.1-0.3 m ahead of the truth per pick); confirm 0.3 s; scale 0 = hold the pose while stalled.
STALL_DEFAULTS = dict(v_min=0.04, confirm_s=0.3, scale=0.0)


class StallGuard:
    """Stall / zero-velocity guard for the encoder distance (pure Python, no ROS: unit-tested in tests/test_stall_guard.py).

    Problem: a rover hanging on a ramp edge spins its wheels, so the encoders report distance the body never covered
    (S9: +4.5 m of x drift in 210 s). Encoders alone cannot tell this from driving, and neither can the IMU:
    a constant-velocity drive and a stand-still both read ~0 linear acceleration, so IMU acceleration is NOT used as stall
    evidence (it would freeze the pose in every steady drive). The IMU only supplies a veto: |gyro_z| above `gyro_turn` means the
    body is rotating, i.e. moving, so no stall.

    Evidence that the body is really still while the wheels turn (|v_enc| >= v_min):
      1. camera ground speed /vo_speed (fresh, quality >= q_min) below max(vo_abs, vo_rel * |v_enc|); or
      2. /slip_ratio traction_loss (slip_detector threshold 0.25) with ratio >= slip_stall_ratio. s = |v_wheel - v_ground| /
         (|v_wheel| + 0.1), so a standing body at v_wheel >= 0.2 m/s gives s >= 0.67; partial slip (0.25..0.6) is not a stall.
    No circular dependency: slip_detector_node computes v_wheel from the /cmd_vel motor model (default wheel_source 'model',
    or the raw encoder speed) and v_ground from /vo_speed. It never reads /pose or this node's output, and it does not use the IMU
    for speed. The detector is used because it is the existing, independently tuned traction-loss signal; the pose is not fed back.
    Without /vo_speed and /slip_ratio (stale or absent) there is no evidence and the guard stays inactive (default behaviour).

    A stall needs `confirm_s` of continuous evidence and ends `release_s` after the evidence is gone. While stalled the encoder
    distance is multiplied by `scale` (0 = hold the pose).
    """

    def __init__(self, enable=True, v_min=0.10, confirm_s=0.6, release_s=0.3, scale=0.1, gyro_turn=0.5,
                 vo_q_min=0.3, vo_timeout=0.5, vo_abs=0.03, vo_rel=0.25, slip_stall_ratio=0.6, slip_timeout=0.5):
        self.enable, self.v_min, self.confirm_s, self.release_s = bool(enable), float(v_min), float(confirm_s), float(release_s)
        self.scale, self.gyro_turn = float(scale), float(gyro_turn)
        self.vo_q_min, self.vo_timeout, self.vo_abs, self.vo_rel = float(vo_q_min), float(vo_timeout), float(vo_abs), float(vo_rel)
        self.slip_stall_ratio, self.slip_timeout = float(slip_stall_ratio), float(slip_timeout)
        self.stalled = False
        self._on_t = None       # start of the current continuous evidence
        self._off_t = None      # start of the current continuous absence of evidence

    def evidence(self, now, v_enc, gyro_z, vo_v=None, vo_q=0.0, vo_t=None, slip_ratio=0.0, slip_loss=False, slip_t=None):
        """True when the wheels turn but the body is shown to be still (instantaneous, before debouncing)."""
        if abs(v_enc) < self.v_min or abs(gyro_z) > self.gyro_turn:
            return False
        if vo_v is not None and vo_t is not None and now - vo_t <= self.vo_timeout and vo_q >= self.vo_q_min:
            # ground speed along the wheel direction: a body sliding BACK while the wheels turn forward (curb climb) is a stall too
            fwd = vo_v if v_enc > 0 else -vo_v
            if fwd < max(self.vo_abs, self.vo_rel * abs(v_enc)):
                return True
        if slip_t is not None and now - slip_t <= self.slip_timeout and slip_loss and slip_ratio >= self.slip_stall_ratio:
            return True
        return False

    def update(self, now, v_enc, gyro_z, **kw):
        """Debounced stall state; returns the factor to apply to the encoder distance (1.0 = not stalled)."""
        if not self.enable:
            return 1.0
        if self.evidence(now, v_enc, gyro_z, **kw):
            self._off_t = None
            if self._on_t is None:
                self._on_t = now
            if not self.stalled and now - self._on_t >= self.confirm_s:
                self.stalled = True
        else:
            self._on_t = None
            if self.stalled:
                if self._off_t is None:
                    self._off_t = now
                if now - self._off_t >= self.release_s:
                    self.stalled = False
                    self._off_t = None
        return self.scale if self.stalled else 1.0


class PoseEstimatorNode(Node):
    """
    Proprietary Two-Tier Pose Estimator:
    - Tier 1: Continuous Dead-Reckoning (50 Hz)
      Heading is read DIRECTLY from BNO085 IMU quaternion (avoids skid-steer wheel scrub error).
      Linear distance is integrated from 6-wheel encoder deltas.
      x_{k+1} = x_k + v * dt * cos(theta_imu)
      y_{k+1} = y_k + v * dt * sin(theta_imu)
    - Tier 2: Event-Triggered Checkpoint Reset
      On QR tag scan, x and y are snapped to known ground truth coords.
      Heading theta is preserved from IMU to maintain stability.
    """

    def __init__(self):
        super().__init__('pose_estimator_node')

        self.declare_parameter('wheel_radius', geo('wheel_radius', 0.10, self.get_logger()))       # meters
        self.declare_parameter('encoder_cpr', 39524)        # ticks per rev
        self.declare_parameter('publish_rate', 50.0)        # Hz
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('test_mode', False)
        # speed_source: 'fused' = NO wheel encoders (motor model + camera ground speed + IMU stand-still; the real rover);
        #               'encoders' = integrate /encoder_state (kept as an optional source, e.g. if encoders are fitted later)
        # 'flow' = NO encoders: downward optical-flow + ToF sensor (/vo_speed) fused with the IMU in a Kalman filter, the motor
        #          model (cmd_vel x battery voltage) as a low-weight input (flow_imu_fusion.FlowImuFusion)
        self.declare_parameter('speed_source', 'encoders')   # flips to 'fused' once verified (see docs/UPDATES.md)
        self.declare_parameter('flow_q_min', 0.3)               # 'flow': flow samples below this quality are ignored
        self.declare_parameter('flow_sigma', 0.03)              # m/s, flow noise at quality 1 (variance grows as 1/quality^2)
        self.declare_parameter('flow_model_sigma', 0.12)        # m/s, motor-model noise: flow dominates ~10:1
        self.declare_parameter('flow_timeout', 0.3)             # s without an accepted flow sample: model + IMU carry
        self.declare_parameter('flow_scale_init', 1.0)          # starting flow scale (calibrated: tools/validation/robust/flow_calib.py); learning continues from it
        self.declare_parameter('flow_accel_has_gravity', True)  # UNVERIFIED on the Mega: BNO085 accelerometer (True) or linear-acceleration report (False)
        self.declare_parameter('motor_gain', 1.0)           # k: achieved / commanded speed at nominal voltage (floor calibration)
        self.declare_parameter('motor_tau', 0.25)           # s, drive + inertia lag
        self.declare_parameter('nominal_voltage', 12.0)
        self.declare_parameter('motor_turn_k', 0.0)         # forward speed lost in a turn: v / (1 + turn_k * |w_cmd|) (floor calibration)
        self.declare_parameter('pitch_correction', True)    # horizontal distance = ground distance * cos(IMU pitch)
        # Skid-steer side-slip: in a turn the body rotates about a point icr_x metres ahead of base_link (centre of mass ahead
        # of the axle centre: arm), so base_link also moves sideways at -icr_x * yaw_rate. That point has no sideways speed,
        # so it is the one integrated along the IMU heading. 0.04 m is measured on the Gazebo plant (side-slip -1.3..-6.4 deg
        # in arcs, tools/validation/robust/vo_probe.py); the real rover needs a floor calibration (bounded effect: <= 2 * icr_x).
        self.declare_parameter('icr_x', 0.04)
        # Battery voltage term of the motor model (/battery_voltage). Off = nominal voltage assumed. The real path is the Mega
        # 0x03 frame -> serial_bridge_node; rover_bringup keeps it off until the divider ratio is measured.
        self.declare_parameter('use_battery_voltage', True)
        # Stall guard (encoder mode only): see StallGuard. Needs /vo_speed or /slip_ratio as evidence; inactive without them.
        self.declare_parameter('stall_guard_enable', True)    # inactive without /vo_speed or /slip_ratio evidence
        self.declare_parameter('stall_v_min', STALL_DEFAULTS['v_min'])             # m/s encoder speed below which nothing can be a stall
        self.declare_parameter('stall_confirm_s', STALL_DEFAULTS['confirm_s'])
        self.declare_parameter('stall_release_s', 0.3)
        self.declare_parameter('stall_scale', STALL_DEFAULTS['scale'])              # encoder distance factor while stalled (0 = hold)
        self.declare_parameter('stall_gyro_turn', 0.5)          # rad/s: rotating body = moving, veto
        self.declare_parameter('stall_vo_abs', 0.03)            # m/s
        self.declare_parameter('stall_vo_rel', 0.25)            # camera speed < rel * |v_enc| counts as still
        self.declare_parameter('stall_slip_ratio', 0.6)         # with traction_loss (detector threshold 0.25)

        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.encoder_cpr = self.get_parameter('encoder_cpr').value
        self.test_mode = bool(self.get_parameter('test_mode').value)
        self.speed_source = str(self.get_parameter('speed_source').value)
        self.fusion = SpeedFusion(k=self.get_parameter('motor_gain').value, v_nom=self.get_parameter('nominal_voltage').value,
                                  tau=self.get_parameter('motor_tau').value,
                                  turn_k=self.get_parameter('motor_turn_k').value)
        self.flow_fusion = None
        if self.speed_source == 'flow':
            self.flow_fusion = FlowImuFusion(k=self.get_parameter('motor_gain').value, v_nom=self.get_parameter('nominal_voltage').value,
                                             tau=self.get_parameter('motor_tau').value, turn_k=self.get_parameter('motor_turn_k').value,
                                             q_min=self.get_parameter('flow_q_min').value, flow_sigma=self.get_parameter('flow_sigma').value,
                                             model_sigma=self.get_parameter('flow_model_sigma').value,
                                             flow_timeout=self.get_parameter('flow_timeout').value,
                                             flow_scale_init=self.get_parameter('flow_scale_init').value,
                                             accel_has_gravity=bool(self.get_parameter('flow_accel_has_gravity').value))
        self.pitch = 0.0
        self.last_step_ns = None
        self.icr_x = float(self.get_parameter('icr_x').value)
        self.int_yaw = None                 # IMU yaw at the previous integration step (side-slip term)
        self.meters_per_tick = (2.0 * math.pi * self.wheel_radius) / self.encoder_cpr

        # State variables (world/odom frame)
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0

        self.last_imu_time = None
        self.last_encoder_time = None
        g = self.get_parameter
        self.stall = StallGuard(enable=g('stall_guard_enable').value, v_min=g('stall_v_min').value, confirm_s=g('stall_confirm_s').value,
                                release_s=g('stall_release_s').value, scale=g('stall_scale').value, gyro_turn=g('stall_gyro_turn').value,
                                vo_abs=g('stall_vo_abs').value, vo_rel=g('stall_vo_rel').value, slip_stall_ratio=g('stall_slip_ratio').value)
        self.enc_speed = 0.0                # unguarded filtered encoder speed (stall evidence input)
        self.vo_v = self.vo_q = self.vo_t = None
        self.slip_ratio = 0.0
        self.slip_loss = False
        self.slip_t = None

        # QoS Profiles
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )

        # Subscribers
        self.imu_sub = self.create_subscription(
            Imu, '/imu/data', self.imu_callback, sensor_qos)
        if self.speed_source == 'encoders':
            self.enc_sub = self.create_subscription(
                EncoderState, '/encoder_state', self.encoder_callback, 10)
            if self.stall.enable:
                self.create_subscription(Vector3Stamped, '/vo_speed', self.stall_vo_callback, 10)
                self.create_subscription(SlipRatio, '/slip_ratio', self.stall_slip_callback, 10)
        elif self.speed_source == 'flow':
            self.create_subscription(Twist, '/cmd_vel', lambda m: self.flow_fusion.set_command(m.linear.x, m.angular.z), 10)
            if bool(self.get_parameter('use_battery_voltage').value):
                self.create_subscription(Float32, '/battery_voltage', lambda m: self.flow_fusion.set_battery(m.data), 10)
            self.create_timer(1.0, self._log_flow)
            self.create_subscription(Vector3Stamped, '/vo_speed', lambda m: self.flow_fusion.set_flow(m.vector.x, m.vector.z), 10)
        else:
            self.create_subscription(Twist, '/cmd_vel', lambda m: self.fusion.set_command(m.linear.x, m.angular.z), 10)
            if bool(self.get_parameter('use_battery_voltage').value):
                self.create_subscription(Float32, '/battery_voltage', lambda m: self.fusion.set_battery(m.data), 10)
            self.create_timer(1.0, self._log_fusion)
            self.create_subscription(Vector3Stamped, '/vo_speed', self.vo_callback, 10)
        self.cp_sub = self.create_subscription(
            CheckpointCorrection, '/checkpoint_correction', self.checkpoint_callback, 10)

        # Publishers & TF Broadcaster
        self.pose_pub = self.create_publisher(PoseStamped, '/pose', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odometry/filtered_own', 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        rate = self.get_parameter('publish_rate').value
        self.timer = self.create_timer(1.0 / rate, self.timer_callback)

        self.get_logger().info('PoseEstimatorNode initialized (50 Hz fusion ready).')

    def imu_callback(self, msg: Imu):
        # Heading is taken directly from fused BNO085 orientation
        self.yaw = quaternion_to_yaw(msg.orientation)
        self.angular_velocity = msg.angular_velocity.z
        q = msg.orientation
        self.pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
        self.fusion.set_gyro(msg.angular_velocity.z)
        self.fusion.set_pitch(self.pitch, self.get_clock().now().nanoseconds * 1e-9)
        if self.flow_fusion is not None:
            self.flow_fusion.set_gyro(msg.angular_velocity.z)
            self.flow_fusion.set_imu(msg.linear_acceleration.x, self.pitch)

    def vo_callback(self, msg: Vector3Stamped):
        # stamp = middle of the camera frame interval (visual_odometry_node); the fusion compares it with the model at that time
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now = self.get_clock().now().nanoseconds * 1e-9
        if stamp <= 0.0 or abs(now - stamp) > 2.0:
            stamp = now                     # unstamped or foreign clock: fall back to the arrival time
        self.fusion.set_vo(msg.vector.x, msg.vector.z, stamp, arrival=now)

    def _now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def stall_vo_callback(self, msg: Vector3Stamped):
        self.vo_v, self.vo_q, self.vo_t = float(msg.vector.x), float(msg.vector.z), self._now_s()

    def stall_slip_callback(self, msg: SlipRatio):
        self.slip_ratio, self.slip_loss, self.slip_t = float(msg.ratio), bool(msg.traction_loss), self._now_s()

    def _log_fusion(self):
        f = self.fusion
        self.get_logger().info(
            f'fusion: src={f.src} k={f.k:.3f} s={f.s:.3f} n={f.n:.3f} v={f.v_est:.3f} cam_healthy={f.cam_healthy} '
            f'rejected={f.n_rejected} vbatt={f.v_batt:.2f}', throttle_duration_sec=0.9)

    def _log_flow(self):
        f = self.flow_fusion
        self.get_logger().info(f'flow fusion: src={f.src} v={f.v_est:.3f} bias={f.b:.3f} healthy={f.flow_healthy} '
                               f'rejected={f.n_rejected} model={f.model.v_model:.3f} flow_scale={f.flow_scale:.3f}', throttle_duration_sec=0.9)

    def _slope_factor(self):
        """Ground distance -> horizontal distance (cos of the IMU pitch); `pitch_correction` can be changed at run time."""
        if not self.get_parameter('pitch_correction').value:
            return 1.0
        return math.cos(max(-0.7, min(0.7, self.pitch)))

    def _advance(self, d):
        """Move the pose by ground distance d (already horizontal) along the IMU heading, at the no-side-slip point."""
        th0 = self.yaw if self.int_yaw is None else self.int_yaw
        self.x += d * math.cos(self.yaw) - self.icr_x * (math.cos(self.yaw) - math.cos(th0))
        self.y += d * math.sin(self.yaw) - self.icr_x * (math.sin(self.yaw) - math.sin(th0))
        self.int_yaw = self.yaw

    def _fused_step(self):
        now_ns = self.get_clock().now().nanoseconds
        if self.last_step_ns is not None and now_ns > self.last_step_ns:
            dt = (now_ns - self.last_step_ns) * 1e-9
            v = (self.flow_fusion if self.flow_fusion is not None else self.fusion).step(dt, now_ns * 1e-9)
            # ground distance -> horizontal distance on a slope
            d = v * min(dt, 0.2) * self._slope_factor()
            self._advance(d)
            self.linear_velocity = v
        self.last_step_ns = now_ns

    def encoder_callback(self, msg: EncoderState):
        if msg.estop:
            self.linear_velocity = 0.0
            return

        # Indices: 0:FL, 1:ML, 2:RL, 3:FR, 4:MR, 5:RR
        left_ticks = (msg.ticks[0] + msg.ticks[1] + msg.ticks[2]) / 3.0
        right_ticks = (msg.ticks[3] + msg.ticks[4] + msg.ticks[5]) / 3.0
        avg_ticks = (left_ticks + right_ticks) / 2.0

        distance = avg_ticks * self.meters_per_tick * self._slope_factor()

        # Discard absurdly large single-packet jumps (encoder reset / noise)
        if abs(distance) < 2.0:
            was_stalled = self.stall.stalled
            scale = self.stall.update(self._now_s(), self.enc_speed, self.angular_velocity, vo_v=self.vo_v, vo_q=self.vo_q or 0.0,
                                      vo_t=self.vo_t, slip_ratio=self.slip_ratio, slip_loss=self.slip_loss, slip_t=self.slip_t)
            if self.stall.stalled != was_stalled:
                self.get_logger().warn('stall guard: wheels turn but the body is still, encoder distance x%.2f' % scale
                                       if self.stall.stalled else 'stall guard: released')
            raw = distance
            distance *= scale
            self._advance(distance)
            now_ns = self.get_clock().now().nanoseconds
            dt = 0.02
            if self.last_encoder_time is not None and now_ns > self.last_encoder_time:
                dt = max(0.005, min(0.20, (now_ns - self.last_encoder_time) * 1e-9))
            self.last_encoder_time = now_ns
            # per-packet speed is noisy (tick quantisation, packet timing): light low-pass, ~0.06 s
            self.linear_velocity += (dt / (0.06 + dt)) * (distance / dt - self.linear_velocity)
            self.enc_speed += (dt / (0.06 + dt)) * (raw / dt - self.enc_speed)

    def checkpoint_callback(self, msg: CheckpointCorrection):
        allow_teleport_bypass = self.test_mode and msg.checkpoint_id == 99
        if not allow_teleport_bypass and math.hypot(msg.x - self.x, msg.y - self.y) > 3.5:
            return
        self.get_logger().info(
            f'>>> Checkpoint {msg.checkpoint_id} Reset: ({self.x:.3f}, {self.y:.3f}) -> ({msg.x:.3f}, {msg.y:.3f})')
        self.x = float(msg.x)
        self.y = float(msg.y)
        self.int_yaw = None             # the side-slip term restarts from the reset position
        # Note: self.yaw is NOT modified, preserving continuous IMU orientation.

    # Alias for test runners
    correction_callback = checkpoint_callback

    def timer_callback(self):
        now = self.get_clock().now()
        if self.speed_source != 'encoders':
            self._fused_step()

        # Publish PoseStamped
        pose = PoseStamped()
        pose.header.stamp = now.to_msg()
        pose.header.frame_id = self.get_parameter('odom_frame').value
        pose.pose.position.x = self.x
        pose.pose.position.y = self.y
        pose.pose.position.z = 0.0
        pose.pose.orientation = yaw_to_quaternion(self.yaw)
        self.pose_pub.publish(pose)

        # Publish nav_msgs/Odometry with covariances for downstream EKF compatibility
        odom = Odometry()
        odom.header = pose.header
        odom.child_frame_id = self.get_parameter('base_frame').value
        odom.pose.pose = pose.pose
        odom.pose.covariance = [
            0.02, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.02, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.005,
        ]
        odom.twist.twist.linear.x = float(self.linear_velocity)
        odom.twist.twist.angular.z = float(self.angular_velocity)
        odom.twist.covariance = [
            0.01, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 1e6, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.005,
        ]
        self.odom_pub.publish(odom)

        # Broadcast TF (odom -> base_link)
        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = self.get_parameter('odom_frame').value
        t.child_frame_id = self.get_parameter('base_frame').value
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation = pose.pose.orientation
        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = PoseEstimatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
