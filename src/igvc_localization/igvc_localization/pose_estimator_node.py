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
from igvc_msgs.msg import EncoderState, CheckpointCorrection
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
        self.declare_parameter('speed_source', 'encoders')   # flips to 'fused' once verified (see docs/UPDATES.md)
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

        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.encoder_cpr = self.get_parameter('encoder_cpr').value
        self.test_mode = bool(self.get_parameter('test_mode').value)
        self.speed_source = str(self.get_parameter('speed_source').value)
        self.fusion = SpeedFusion(k=self.get_parameter('motor_gain').value, v_nom=self.get_parameter('nominal_voltage').value,
                                  tau=self.get_parameter('motor_tau').value,
                                  turn_k=self.get_parameter('motor_turn_k').value)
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
            v = self.fusion.step(dt, now_ns * 1e-9)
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
            self._advance(distance)
            now_ns = self.get_clock().now().nanoseconds
            dt = 0.02
            if self.last_encoder_time is not None and now_ns > self.last_encoder_time:
                dt = max(0.005, min(0.20, (now_ns - self.last_encoder_time) * 1e-9))
            self.last_encoder_time = now_ns
            # per-packet speed is noisy (tick quantisation, packet timing): light low-pass, ~0.06 s
            self.linear_velocity += (dt / (0.06 + dt)) * (distance / dt - self.linear_velocity)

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
