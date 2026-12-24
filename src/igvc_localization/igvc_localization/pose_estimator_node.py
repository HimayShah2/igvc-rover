import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import PoseStamped, TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist, Vector3Stamped
from std_msgs.msg import Bool, Float32
from igvc_localization.speed_fusion import SpeedFusion
from igvc_localization.flow_imu_fusion import FlowImuFusion
from igvc_localization.tilt_zero import TiltZero
from igvc_msgs.msg import CheckpointCorrection
from igvc_localization.axis_fix import AXIS_OF_ID, apply_axis_fix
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


class PoseEstimatorNode(Node):
    """
    Proprietary Two-Tier Pose Estimator:
    - Tier 1: Continuous Dead-Reckoning (50 Hz)
      Heading is read DIRECTLY from BNO085 IMU quaternion (avoids skid-steer wheel scrub error).
      The rover has NO wheel encoders (2026-12-03). Forward speed v comes from speed_source:
        'flow'  (default): downward optical-flow + ToF sensor (/vo_speed) fused with the IMU forward acceleration in a Kalman
                 filter; the motor model (/cmd_vel x battery voltage) is a low-weight input (flow_imu_fusion.FlowImuFusion)
        'fused': motor model corrected by camera ground speed (/vo_speed) and IMU stand-still (speed_fusion.SpeedFusion)
      x_{k+1} = x_k + v * dt * cos(theta_imu)
      y_{k+1} = y_k + v * dt * sin(theta_imu)
    - Tier 2: Event-Triggered Position Fix
      /checkpoint_correction (LiDAR landmark fix) sets x and y.
      Heading theta is preserved from IMU to maintain stability.
    """

    def __init__(self):
        super().__init__('pose_estimator_node')

        self.declare_parameter('wheel_radius', geo('wheel_radius', 0.09, self.get_logger()))       # meters
        self.declare_parameter('publish_rate', 50.0)        # Hz
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('test_mode', False)
        # speed_source: 'flow' (default) or 'fused'; see the class docstring. There are no wheel encoders.
        self.declare_parameter('speed_source', 'flow')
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
        self.declare_parameter('axis_fix_gate_m', 0.8)      # single-axis fixes (ids 210-213, pose_fix_node): larger offsets are rejected
        self.declare_parameter('pitch_correction', True)    # horizontal distance = ground distance * cos(IMU pitch)
        # IMU level at start (owner 2026-12-19, tilt_zero.py): roll / pitch of the first tilt_zero_s seconds count as level. False = raw IMU tilt (simulator).
        self.declare_parameter('tilt_zero_at_start', False)
        self.declare_parameter('tilt_zero_s', 1.0)
        self.declare_parameter('tilt_zero_max_deg', 12.0)
        # Skid-steer side-slip: in a turn the body rotates about a point icr_x metres ahead of base_link (centre of mass ahead
        # of the axle centre: arm), so base_link also moves sideways at -icr_x * yaw_rate. That point has no sideways speed,
        # so it is the one integrated along the IMU heading. 0.04 m is measured on the Gazebo plant (side-slip -1.3..-6.4 deg
        # in arcs, tools/validation/robust/vo_probe.py); the real rover needs a floor calibration (bounded effect: <= 2 * icr_x).
        self.declare_parameter('icr_x', 0.04)
        # Battery voltage term of the motor model (/battery_voltage). Off = nominal voltage assumed. The real path is the Mega
        # 0x03 frame -> serial_bridge_node; rover_bringup keeps it off until the divider ratio is measured.
        self.declare_parameter('use_battery_voltage', True)
        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.test_mode = bool(self.get_parameter('test_mode').value)
        self.speed_source = str(self.get_parameter('speed_source').value)
        if self.speed_source not in ('flow', 'fused'):
            raise ValueError(f"speed_source '{self.speed_source}' is not supported: use 'flow' or 'fused' (the rover has no wheel encoders; hook for AS5600 encoders: igvc_localization/encoder_speed.py)")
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
        self.tilt_zero = (TiltZero(float(self.get_parameter('tilt_zero_s').value), float(self.get_parameter('tilt_zero_max_deg').value), self.get_logger())
                          if self.get_parameter('tilt_zero_at_start').value else None)
        self._cmd_moving = False
        self.last_step_ns = None
        self.declare_parameter('cmd_timeout_s', 0.5)        # = the Mega /cmd_vel watchdog
        # Start-heading alignment (audit A1, 2026-12-03). The BNO085 rotation vector is referenced to magnetic north (the game vector to
        # an arbitrary power-up heading), but the waypoints assume +x = the rover's heading at the start line. The mean of the first
        # yaw_tare_samples IMU yaws is taken as the start heading ONCE; odom yaw = IMU yaw - that + start_yaw. This aligns the frame at
        # start; it is not a heading reset (the IMU stays the only heading source). yaw_tare_at_start False = raw IMU yaw (old behaviour).
        self.declare_parameter('yaw_tare_at_start', True)
        self.declare_parameter('yaw_tare_samples', 25)
        self.declare_parameter('start_yaw', 0.0)           # rad: rover heading at the start in the course frame (0 = facing +x)
        self.yaw_tare = None
        self._tare_sc = [0.0, 0.0, 0]       # sum sin, sum cos, count
        self.cmd_timeout_s = float(self.get_parameter('cmd_timeout_s').value)
        self.cmd_t = None                   # node-clock time (s) of the last /cmd_vel
        self.estop = False
        self.cmd_zeroed = True
        self.icr_x = float(self.get_parameter('icr_x').value)
        self.int_yaw = None                 # IMU yaw at the previous integration step (side-slip term)

        # State variables (world/odom frame)
        self.declare_parameter('start_x', 0.0)             # m: rover start position in the course (route) frame; 0, 0 = the route origin (launch arg start_x / start_y)
        self.declare_parameter('start_y', 0.0)
        self.x = float(self.get_parameter('start_x').value)
        self.y = float(self.get_parameter('start_y').value)
        self.yaw = 0.0
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0

        # QoS Profiles
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )

        # Subscribers
        self.declare_parameter('imu_timeout_s', 0.5)
        self._imu_last_t = None
        self.imu_sub = self.create_subscription(
            Imu, '/imu/data', self.imu_callback, sensor_qos)
        if self.speed_source == 'flow':
            self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
            if bool(self.get_parameter('use_battery_voltage').value):
                self.create_subscription(Float32, '/battery_voltage', lambda m: self.flow_fusion.set_battery(m.data), 10)
            self.create_timer(1.0, self._log_flow)
            self.create_subscription(Vector3Stamped, '/vo_speed', lambda m: self.flow_fusion.set_flow(m.vector.x, m.vector.z), 10)
        else:
            self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
            if bool(self.get_parameter('use_battery_voltage').value):
                self.create_subscription(Float32, '/battery_voltage', lambda m: self.fusion.set_battery(m.data), 10)
            self.create_timer(1.0, self._log_fusion)
            self.create_subscription(Vector3Stamped, '/vo_speed', self.vo_callback, 10)
        # The motor model must not run on a stale command: the Mega zeroes the motors 0.5 s after the last /cmd_vel and on an E-stop
        self.create_subscription(Bool, '/estop', self.estop_callback, 10)
        self.cp_sub = self.create_subscription(
            CheckpointCorrection, '/checkpoint_correction', self.checkpoint_callback, 10)

        # Publishers & TF Broadcaster
        self.pose_pub = self.create_publisher(PoseStamped, '/pose', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odometry/filtered_own', 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        rate = self.get_parameter('publish_rate').value
        self.timer = self.create_timer(1.0 / rate, self.timer_callback)

        self.get_logger().info('PoseEstimatorNode initialized (50 Hz fusion ready).')

    def _aligned_yaw(self, raw):
        if not self.get_parameter('yaw_tare_at_start').value:
            return raw
        n_max = int(self.get_parameter('yaw_tare_samples').value)
        if self._tare_sc[2] < n_max:
            self._tare_sc[0] += math.sin(raw)
            self._tare_sc[1] += math.cos(raw)
            self._tare_sc[2] += 1
            self.yaw_tare = math.atan2(self._tare_sc[0], self._tare_sc[1])
            if self._tare_sc[2] == n_max:
                self.get_logger().info(f'Start heading aligned: IMU yaw {math.degrees(self.yaw_tare):.1f} deg = course yaw '
                                       f'{math.degrees(float(self.get_parameter("start_yaw").value)):.1f} deg')
        y = raw - self.yaw_tare + float(self.get_parameter('start_yaw').value)
        return math.atan2(math.sin(y), math.cos(y))

    def imu_callback(self, msg: Imu):
        self._imu_last_t = self.get_clock().now().nanoseconds * 1e-9
        # Heading is taken directly from fused BNO085 orientation (aligned once to the start heading, see yaw_tare_at_start)
        self.yaw = self._aligned_yaw(quaternion_to_yaw(msg.orientation))
        self.angular_velocity = msg.angular_velocity.z
        q = msg.orientation
        self.pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
        pitch_raw = self.pitch                              # gravity removal needs the RAW pitch (accel x is in the tilted sensor frame)
        if self.tilt_zero is not None:                      # heading (yaw) above is untouched
            roll_raw = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))
            self.pitch = self.tilt_zero.update(self._imu_last_t, roll_raw, self.pitch, self._cmd_moving)[1]
        self.fusion.set_gyro(msg.angular_velocity.z)
        self.fusion.set_pitch(self.pitch, self.get_clock().now().nanoseconds * 1e-9)
        if self.flow_fusion is not None:
            self.flow_fusion.set_gyro(msg.angular_velocity.z)
            self.flow_fusion.set_imu(msg.linear_acceleration.x, pitch_raw)   # field 2026-12-19: zeroed pitch left 1.2 m/s^2 of gravity, bias pinned at -1, all flow rejected

    def _speed_model(self):
        return self.flow_fusion if self.flow_fusion is not None else self.fusion

    def cmd_callback(self, msg: Twist):
        self.cmd_t = self.get_clock().now().nanoseconds * 1e-9
        if abs(msg.linear.x) > 1e-3 or abs(msg.angular.z) > 1e-3:
            self._cmd_moving = True
        if self.estop:
            return                          # the Mega holds the motors at zero while the E-stop is latched
        self._speed_model().set_command(msg.linear.x, msg.angular.z)
        self.cmd_zeroed = False

    def estop_callback(self, msg: Bool):
        self.estop = bool(msg.data)
        if self.estop:
            self._speed_model().set_command(0.0, 0.0)
            self.cmd_zeroed = True

    def _cmd_watchdog(self, now_s):
        if not self.cmd_zeroed and (self.cmd_t is None or now_s - self.cmd_t > self.cmd_timeout_s):
            self._speed_model().set_command(0.0, 0.0)
            self.cmd_zeroed = True

    def vo_callback(self, msg: Vector3Stamped):
        # stamp = middle of the camera frame interval (visual_odometry_node); the fusion compares it with the model at that time
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now = self.get_clock().now().nanoseconds * 1e-9
        if stamp <= 0.0 or abs(now - stamp) > 2.0:
            stamp = now                     # unstamped or foreign clock: fall back to the arrival time
        self.fusion.set_vo(msg.vector.x, msg.vector.z, stamp, arrival=now)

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
            dt = min((now_ns - self.last_step_ns) * 1e-9, 0.2)     # one cap for the filter and the distance (pause / clock jump)
            self._cmd_watchdog(now_ns * 1e-9)
            v = self._speed_model().step(dt, now_ns * 1e-9)
            # ground distance -> horizontal distance on a slope
            d = v * dt * self._slope_factor()
            self._advance(d)
            self.linear_velocity = v
        self.last_step_ns = now_ns

    def checkpoint_callback(self, msg: CheckpointCorrection):
        if int(msg.checkpoint_id) in AXIS_OF_ID:      # single-axis fix (zone edge / ramp foot): one coordinate, never the heading
            try:
                nx, ny, delta = apply_axis_fix(self.x, self.y, msg.checkpoint_id, msg.x, msg.y, float(self.get_parameter('axis_fix_gate_m').value))
            except ValueError as ex:
                self.get_logger().warn(f'Correction {msg.checkpoint_id} rejected: {ex}', throttle_duration_sec=2.0)
                return
            self.get_logger().info(f'>>> Axis fix {msg.checkpoint_id} ({AXIS_OF_ID[int(msg.checkpoint_id)]} only): {delta:+.3f} m, ({self.x:.3f}, {self.y:.3f}) -> ({nx:.3f}, {ny:.3f})')
            self.x, self.y = nx, ny
            self.int_yaw = None
            return
        allow_teleport_bypass = self.test_mode and msg.checkpoint_id == 99
        if not allow_teleport_bypass and math.hypot(msg.x - self.x, msg.y - self.y) > 3.5:
            self.get_logger().warn(f'Correction {msg.checkpoint_id} rejected: ({msg.x:.2f}, {msg.y:.2f}) is '
                                   f'{math.hypot(msg.x - self.x, msg.y - self.y):.2f} m from the estimate (gate 3.5 m)', throttle_duration_sec=2.0)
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
        if self._imu_last_t is None or now.nanoseconds * 1e-9 - self._imu_last_t > float(self.get_parameter('imu_timeout_s').value):
            self.get_logger().error('no IMU: heading frozen', throttle_duration_sec=2.0)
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
