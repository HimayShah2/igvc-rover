import math
import os
import random
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from igvc_msgs.msg import ArmCommand, ArmFeedback, EncoderState
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, LaserScan, Range
from igvc_simulation.grip_model import GripSensor
from igvc_simulation.arm_ramp import Ramp, defaults_from_geometry
try:
    from igvc_description.geometry import geo
except ImportError:  # geometry yaml package not installed: keep the built-in defaults
    def geo(name, default, logger=None):
        return default
from std_msgs.msg import Bool, Empty, Float32, Float64

BNO085_Q14_LSB = 1.0 / 16384.0


def quantize_step(value: float, step: float) -> float:
    """Quantize a continuous value to multiples of `step`."""
    if step <= 0.0:
        return value
    return round(value / step) * step


def build_derived_imu_msg(
    stamp,
    yaw: float,
    wz: float,
    ax: float,
    ay: float = 0.0,
    yaw_noise_std: float = 0.0,
    yaw_bias_rad: float = 0.0,
    gyro_noise_std: float = 0.0,
    accel_noise_std: float = 0.0,
    quantize_q14: bool = True,
    frame_id: str = "imu_link",
    rng: Optional[random.Random] = None,
) -> Imu:
    """Derive a BNO085-modeled sensor_msgs/Imu message with noise, bias, and Q14 quantization."""
    gen = rng or random
    noisy_yaw = yaw + yaw_bias_rad + (gen.gauss(0.0, yaw_noise_std) if yaw_noise_std > 0.0 else 0.0)
    qw = math.cos(noisy_yaw / 2.0)
    qz = math.sin(noisy_yaw / 2.0)
    if quantize_q14:
        qw = quantize_step(qw, BNO085_Q14_LSB)
        qz = quantize_step(qz, BNO085_Q14_LSB)
        norm = math.hypot(qw, qz) or 1.0
        qw /= norm
        qz /= norm

    msg = Imu()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.orientation.x = 0.0
    msg.orientation.y = 0.0
    msg.orientation.z = float(qz)
    msg.orientation.w = float(qw)
    msg.angular_velocity.z = float(
        wz + (gen.gauss(0.0, gyro_noise_std) if gyro_noise_std > 0.0 else 0.0)
    )
    msg.linear_acceleration.x = float(
        ax + (gen.gauss(0.0, accel_noise_std) if accel_noise_std > 0.0 else 0.0)
    )
    msg.linear_acceleration.y = float(
        ay + (gen.gauss(0.0, accel_noise_std) if accel_noise_std > 0.0 else 0.0)
    )
    msg.linear_acceleration.z = 9.81
    return msg


class SimulatedMegaBridgeNode(Node):
    """Simulates the Arduino Mega (motor, E-stop, arm, IMU, battery) in Gazebo.

    - Publishes /encoder_state at 50 Hz as the Mega does: ticks always 0 (the rover has NO wheel encoders), seq and E-stop only.
    - Optionally derives noisy, Q14-quantized BNO085 /imu/data at 100 Hz when
      `publish_derived_imu:=true` (disabled by default when ros_gz_bridge bridges IMU).
    - Tracks /estop (std_msgs/Bool) and enforces the 500 ms /cmd_vel watchdog neutral brake.
    """

    def __init__(self):
        super().__init__('simulated_mega_bridge_node')

        self.declare_parameter('wheel_radius', geo('wheel_radius', 0.09, self.get_logger()))          # 200 mm diameter
        self.declare_parameter('track_width', geo('track_width', 0.63, self.get_logger()))          # 653 mm
        self.declare_parameter('publish_derived_imu', False)
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('imu_yaw_noise_std', 0.0025)
        self.declare_parameter('imu_gyro_noise_std', 0.0015)
        self.declare_parameter('imu_accel_noise_std', 0.017)
        self.declare_parameter('enable_realistic_noise', False)
        self.declare_parameter('imu_yaw_bias_drift_deg_per_min', 0.5)
        self.declare_parameter('watchdog_timeout_s', 0.5)
        self.declare_parameter('seed', 42)
        self.declare_parameter('arm_enabled', False)   # False (PoC round): the arm is only a model; it is held in the stow pose, /arm_cmd ignored, no /arm_feedback

        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.track_width = float(self.get_parameter('track_width').value)
        self.publish_derived_imu = bool(self.get_parameter('publish_derived_imu').value)
        self.imu_topic = str(self.get_parameter('imu_topic').value)
        self.imu_yaw_noise_std = float(self.get_parameter('imu_yaw_noise_std').value)
        self.imu_gyro_noise_std = float(self.get_parameter('imu_gyro_noise_std').value)
        self.imu_accel_noise_std = float(self.get_parameter('imu_accel_noise_std').value)
        self.enable_realistic_noise = bool(self.get_parameter('enable_realistic_noise').value) or (
            os.environ.get('IGVC_SIM_REALISTIC_NOISE', '0') == '1'
        )
        self.imu_yaw_bias_drift_deg_per_min = float(
            self.get_parameter('imu_yaw_bias_drift_deg_per_min').value
        )
        self.watchdog_timeout_s = float(self.get_parameter('watchdog_timeout_s').value)
        self.rng = random.Random(int(self.get_parameter('seed').value))
        self.add_on_set_parameters_callback(self._on_param_update)

        self.seq_counter = 0
        self.estop = False

        self.curr_x = 0.0
        self.curr_y = 0.0
        self.world_x: Optional[float] = None
        self.world_y: Optional[float] = None
        self.curr_vx = 0.0
        self.prev_vx = 0.0
        self.curr_wz = 0.0
        self.curr_yaw = 0.0
        self.curr_ax = 0.0
        self.yaw_bias_rad = 0.0
        self.last_imu_bias_ns: Optional[int] = None
        self.last_odom_ns: Optional[int] = None

        # Watchdog state on incoming non-zero /cmd_vel commands
        self.last_cmd_ns: Optional[int] = None
        self.cmd_active = False
        self.watchdog_tripped = False


        # Arm joint positions
        self.arm_enabled = bool(self.get_parameter('arm_enabled').value)
        self.ramp = None
        if self.arm_enabled:
            # The Mega's ramp, waypoint queue and estimate, mirrored bit for bit (igvc_simulation/arm_ramp.py): same rates as the
            # firmware (robot_geometry.yaml arm_ramp_rad_s), starts at the stow pose with the gripper closed like the Mega.
            self.ramp = Ramp(**defaults_from_geometry(geo))
            self.arm_positions = self.ramp.joints_rad()
            self.arm_targets = list(self.arm_positions)
            self.gripper_closed = True
        else:   # held in the stow pose (out of the camera view), gripper closed
            self.arm_positions = [math.radians(a) for a in geo('arm_stow_deg', [0.0, 75.0, -110.0, 35.0])]
            self.arm_targets = list(self.arm_positions)
            self.gripper_closed = True

        # Subscribers
        self.odom_sub = self.create_subscription(
            Odometry, '/model/igvc_rover/odometry', self.odom_callback, 10)
        self.arm_cmd_sub = self.create_subscription(
            ArmCommand, '/arm_cmd', self.arm_cmd_callback, 10)
        self.estop_sub = self.create_subscription(
            Bool, '/estop', self.estop_callback, 10)
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.pose_sub = self.create_subscription(
            PoseStamped, '/pose', self.pose_callback, 10)

        # Publishers
        self.enc_pub = self.create_publisher(EncoderState, '/encoder_state', 10)
        self.arm_fb_pub = self.create_publisher(ArmFeedback, '/arm_feedback', 10)
        self.cmd_brake_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.imu_pub = (
            self.create_publisher(Imu, self.imu_topic, qos_profile_sensor_data)
            if self.publish_derived_imu
            else None
        )

        # Gazebo joint position controller publishers
        self.gz_arm_pubs = [
            self.create_publisher(Float64, f'/arm/joint_{i}/cmd_pos', 10) for i in range(1, 5)
        ]
        self.gz_gripper_pubs = [
            self.create_publisher(Float64, f'/arm/gripper_{i}/cmd_pos', 10) for i in range(1, 4)
        ]
        self.gz_attach_pub = self.create_publisher(Empty, '/arm/gripper/attach', 10)
        self.gz_detach_pub = self.create_publisher(Empty, '/arm/gripper/detach', 10)
        self.prev_gripper_closed = False

        # 50 Hz Encoder + Watchdog Loop
        self.enc_timer = self.create_timer(0.02, self.publish_encoder_state)
        # BMS voltage stand-in (the real value comes from the Mega ADC divider, frame 0x03): constant, with an optional sag for tests
        # (tests change the `battery_voltage` parameter at run time)
        self.declare_parameter('battery_voltage', 12.0)
        self.batt_pub = self.create_publisher(Float32, '/battery_voltage', 10)
        self.create_timer(0.2, lambda: self.batt_pub.publish(Float32(data=float(self.get_parameter('battery_voltage').value))))
        # Opt-in motor plant relay (IGVC_SIM_PLANT_RELAY=1, set by the odometry tests): simulation.launch.py then bridges
        # /cmd_vel_plant (not /cmd_vel) to the Gazebo drive, and this node forwards every /cmd_vel scaled like a real DC
        # drive: wheel speed x battery_voltage / nominal_voltage, and forward speed x (1 - plant_slip) (wheel slip on a
        # slick floor; tests set plant_slip at run time). Off by default: the drive then follows /cmd_vel exactly.
        self.declare_parameter('plant_relay', os.environ.get('IGVC_SIM_PLANT_RELAY', '0') == '1')
        self.declare_parameter('nominal_voltage', 12.0)
        self.declare_parameter('plant_slip', 0.0)
        self.plant_relay = bool(self.get_parameter('plant_relay').value)
        self.plant_pub = self.create_publisher(Twist, '/cmd_vel_plant', 10) if self.plant_relay else None
        # 10 Hz Arm Loop
        self.grip_sensor = GripSensor()
        self.finger_pos = None            # most open gripper finger joint from Gazebo (/joint_states): the grip current follows it, not the command
        self.create_subscription(JointState, '/joint_states', self._joint_cb, 10)
        self.arm_timer = self.create_timer(0.10, self.publish_arm_feedback)
        # 5x Ultrasonic sensors (simulates Mega 0x05 -> /ultrasonic/{fl,fr,rl,rr,rear})
        self.declare_parameter('enable_ultrasonic', True)
        self.declare_parameter('ultrasonic_fov', geo('ultrasonic_fov', 0.5236))
        self.declare_parameter('ultrasonic_min_range', geo('ultrasonic_min_range', 0.05))
        self.declare_parameter('ultrasonic_max_range', geo('ultrasonic_max_range', 2.5))
        self.us_enabled = bool(self.get_parameter('enable_ultrasonic').value)
        self.us_fov = float(self.get_parameter('ultrasonic_fov').value)
        self.us_min_range = float(self.get_parameter('ultrasonic_min_range').value)
        self.us_max_range = float(self.get_parameter('ultrasonic_max_range').value)
        self.us_pubs = {}
        if self.us_enabled:
            for nm in ('fl', 'fr', 'rl', 'rr', 'rear'):
                self.us_pubs[nm] = self.create_publisher(Range, f'/ultrasonic/{nm}', qos_profile_sensor_data)
                self.create_subscription(
                    LaserScan,
                    f'/sim/ultrasonic/{nm}/scan',
                    lambda m, n=nm: self._us_scan_cb(n, m),
                    qos_profile_sensor_data,
                )
        # Optional 100 Hz Derived IMU Loop
        if self.publish_derived_imu:
            self.imu_timer = self.create_timer(0.01, self.publish_imu_state)

        self.get_logger().info(
            f'SimulatedMegaBridgeNode active (50 Hz /encoder_state: E-stop + seq, no ticks, '
            f'derived_imu={self.publish_derived_imu}).'
        )

    def _us_scan_cb(self, name: str, msg: LaserScan):
        pub = self.us_pubs.get(name)
        if pub is None:
            return
        lo = max(self.us_min_range, float(msg.range_min))
        hi = min(self.us_max_range, float(msg.range_max)) if msg.range_max > 0.0 else self.us_max_range
        valid = [r for r in msg.ranges if math.isfinite(r) and lo <= r <= hi]
        r_m = (round(min(valid) * 1000.0) / 1000.0) if valid else float('inf')
        out = Range()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = f'ultrasonic_{name}_link'
        out.radiation_type = Range.ULTRASOUND
        out.field_of_view = self.us_fov
        out.min_range = self.us_min_range
        out.max_range = self.us_max_range
        out.range = float(r_m)
        pub.publish(out)

    def _now_ns(self) -> int:
        return self.get_clock().now().nanoseconds

    def _on_param_update(self, params) -> SetParametersResult:
        for p in params:
            if p.name == 'enable_realistic_noise':
                self.enable_realistic_noise = bool(p.value)
            elif p.name == 'imu_yaw_bias_drift_deg_per_min':
                self.imu_yaw_bias_drift_deg_per_min = float(p.value)
        return SetParametersResult(successful=True)

    def pose_callback(self, msg: PoseStamped):
        self.world_x = float(msg.pose.position.x)
        self.world_y = float(msg.pose.position.y)

    def odom_callback(self, msg: Odometry):
        now_ns = self._now_ns()
        self.curr_x = float(msg.pose.pose.position.x)
        self.curr_y = float(msg.pose.pose.position.y)
        new_vx = float(msg.twist.twist.linear.x)
        self.curr_wz = float(msg.twist.twist.angular.z)
        q = msg.pose.pose.orientation
        self.curr_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        if self.last_odom_ns is not None and now_ns > self.last_odom_ns:
            dt = (now_ns - self.last_odom_ns) * 1e-9
            if 0.002 <= dt <= 0.5:
                self.curr_ax = (new_vx - self.prev_vx) / dt
        self.prev_vx = self.curr_vx
        self.curr_vx = new_vx
        self.last_odom_ns = now_ns

    def estop_callback(self, msg: Bool):
        new_state = bool(msg.data)
        if new_state and not self.estop:
            self.get_logger().warn('E-STOP LATCHED via /estop -> forcing /cmd_vel neutral brake')
            self.cmd_brake_pub.publish(Twist())
        elif not new_state and self.estop:
            self.get_logger().info('E-STOP RELEASED via /estop')
        self.estop = new_state

    def _relay_to_plant(self, msg: Twist):
        if self.plant_pub is None:
            return
        out = Twist()
        if not self.estop:
            volt = float(self.get_parameter('battery_voltage').value) / max(1e-3, float(self.get_parameter('nominal_voltage').value))
            slip = max(0.0, min(1.0, float(self.get_parameter('plant_slip').value)))
            out.linear.x = float(msg.linear.x) * volt * (1.0 - slip)
            out.angular.z = float(msg.angular.z) * volt
        self.plant_pub.publish(out)

    def cmd_vel_callback(self, msg: Twist):
        is_nonzero = (abs(msg.linear.x) > 1e-4) or (abs(msg.angular.z) > 1e-4)
        self._relay_to_plant(msg)
        if self.estop and is_nonzero:
            # Hardware E-Stop overrides any non-zero motion command
            self.cmd_brake_pub.publish(Twist())
            return

        if is_nonzero:
            self.last_cmd_ns = self._now_ns()
            self.cmd_active = True
            self.watchdog_tripped = False
        else:
            self.cmd_active = False
            self.watchdog_tripped = False

    def arm_cmd_callback(self, msg: ArmCommand):
        if not self.arm_enabled:
            return
        self.ramp.command(list(msg.joint_angles), bool(msg.gripper_close))

    def _enforce_watchdog(self, now_ns: int):
        if self.estop:
            self.cmd_brake_pub.publish(Twist())
            return
        if self.cmd_active and self.last_cmd_ns is not None and not self.watchdog_tripped:
            if (now_ns - self.last_cmd_ns) * 1e-9 > self.watchdog_timeout_s:
                self.watchdog_tripped = True
                self.cmd_active = False
                self.cmd_brake_pub.publish(Twist())

    def publish_encoder_state(self):
        """/encoder_state as the Mega sends it: the rover has NO wheel encoders (2026-12-03), so the ticks are always 0.
        The message carries only the sequence counter and the E-stop state (50 Hz)."""
        self._enforce_watchdog(self._now_ns())
        enc_msg = EncoderState()
        enc_msg.ticks = [0] * 6
        enc_msg.seq = self.seq_counter
        enc_msg.estop = self.estop
        self.seq_counter += 1
        self.enc_pub.publish(enc_msg)

    def publish_imu_state(self):
        if self.imu_pub is None:
            return
        now_ns = self._now_ns()
        if self.enable_realistic_noise and self.last_imu_bias_ns is not None and now_ns > self.last_imu_bias_ns:
            dt_s = min(0.1, (now_ns - self.last_imu_bias_ns) * 1e-9)
            sigma_rad_sqrt_s = math.radians(self.imu_yaw_bias_drift_deg_per_min) / math.sqrt(60.0)
            self.yaw_bias_rad += self.rng.gauss(0.0, sigma_rad_sqrt_s * math.sqrt(dt_s))
        self.last_imu_bias_ns = now_ns
        msg = build_derived_imu_msg(
            stamp=self.get_clock().now().to_msg(),
            yaw=self.curr_yaw,
            wz=self.curr_wz,
            ax=self.curr_ax,
            yaw_noise_std=self.imu_yaw_noise_std,
            yaw_bias_rad=self.yaw_bias_rad if self.enable_realistic_noise else 0.0,
            gyro_noise_std=self.imu_gyro_noise_std,
            accel_noise_std=self.imu_accel_noise_std,
            quantize_q14=True,
            rng=self.rng,
        )
        self.imu_pub.publish(msg)

    def _joint_cb(self, msg: JointState):
        # One gripper servo drives all three fingers: it stalls when ANY finger is blocked. Use the most open finger (an off-centre
        # top-down grab closes one finger on air while the other two hold the payload: S4b 3-DOF probe 2026-12-04).
        pos = [float(msg.position[msg.name.index(n)]) for n in ('gripper_finger_1_joint', 'gripper_finger_2_joint', 'gripper_finger_3_joint')
               if n in msg.name]
        if pos:
            self.finger_pos = max(pos)

    def publish_arm_feedback(self):
        finger_angle = -0.45 if self.gripper_closed else 0.40
        if self.ramp is not None:
            r = self.ramp
            r.set_frozen(self.estop)          # the sim has no Pi link to lose: only the E-stop freezes the arm
            closing = bool(r.active[1])       # gripper commanded closed (the current model follows the real fingers)
            amps = self.grip_sensor.update(self.get_clock().now().nanoseconds * 1e-9, closing, self.finger_pos,
                                           0.40 + (-0.45 - 0.40) * r.grip_fraction())
            for _ in range(5):                # the Mega ramps every 20 ms
                r.step(20, int(amps * 20.0 + 0.5))
            self.arm_positions = r.joints_rad()
            self.gripper_closed = closing
            finger_angle = 0.40 + (-0.45 - 0.40) * r.grip_fraction()   # finger joint follows the ramped gripper pulse
            arm_fb = ArmFeedback()
            arm_fb.joint_positions = [float(p) for p in self.arm_positions]
            arm_fb.gripper_state = r.grip_closed_state()
            arm_fb.grip_current = float(amps)
            arm_fb.estimate_valid = True
            arm_fb.gripper_position = float(r.grip_fraction())
            arm_fb.moving = r.moving()
            arm_fb.frozen = r.frozen
            arm_fb.grip_contact = r.grip_contact
            arm_fb.grip_held = r.grip_closed_state()
            arm_fb.current_valid = True
            arm_fb.queue_pending = len(r.pending)
            arm_fb.waypoints_reached = r.wp_seq
            arm_fb.mega_ms = int(self.get_clock().now().nanoseconds // 1_000_000) & 0xFFFFFFFF
            self.arm_fb_pub.publish(arm_fb)

        for i in range(4):
            f_msg = Float64()
            f_msg.data = float(self.arm_positions[i])
            self.gz_arm_pubs[i].publish(f_msg)

        # Finger axis is +Y at radial +0.025 m: negative angle closes inward, positive opens outward
        for pub in self.gz_gripper_pubs:
            g_msg = Float64()
            g_msg.data = finger_angle
            pub.publish(g_msg)

        if self.gripper_closed != self.prev_gripper_closed:
            if self.gripper_closed:
                self.gz_attach_pub.publish(Empty())
            else:
                self.gz_detach_pub.publish(Empty())
            self.prev_gripper_closed = self.gripper_closed


def main(args=None):
    rclpy.init(args=args)
    node = SimulatedMegaBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
