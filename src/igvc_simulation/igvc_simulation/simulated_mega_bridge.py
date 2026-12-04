import math
import os
import random
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from igvc_msgs.msg import ArmCommand, ArmFeedback, EncoderState
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from igvc_simulation.grip_model import GripSensor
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


def integrate_quantized_encoder_ticks(
    cumulative_ticks: List[float],
    sent_int_ticks: List[int],
    v_left: float,
    v_right: float,
    dt: float,
    ticks_per_meter: float,
    noise_std_ticks: float = 0.0,
    rng: Optional[random.Random] = None,
) -> Tuple[List[int], List[float], List[int]]:
    """Accumulate wheel phase and emit integer tick deltas at CPR resolution.

    Carries fractional tick remainder across steps so quantization does not drift.
    """
    new_cum = list(cumulative_ticks)
    new_sent = list(sent_int_ticks)
    deltas = [0] * 6
    gen = rng or random

    for i in range(6):
        v_side = v_left if i < 3 else v_right
        expected_ticks = v_side * ticks_per_meter * dt
        noise = (
            gen.gauss(0.0, noise_std_ticks)
            if (noise_std_ticks > 0.0 and abs(v_side) > 1e-4)
            else 0.0
        )
        new_cum[i] += expected_ticks + noise
        q_total = int(round(new_cum[i]))
        deltas[i] = q_total - new_sent[i]
        new_sent[i] = q_total

    return deltas, new_cum, new_sent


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
    """Simulates the Arduino Mega (motor, encoder frame, E-stop, arm, IMU, battery) in Gazebo.

    - Integrates /model/igvc_rover/odometry into 6-channel RMCS-5030 encoder deltas
      quantized at 39,524 CPR with configurable noise, publishing /encoder_state at 50 Hz.
    - Optionally derives noisy, Q14-quantized BNO085 /imu/data at 100 Hz when
      `publish_derived_imu:=true` (disabled by default when ros_gz_bridge bridges IMU).
    - Tracks /estop (std_msgs/Bool) and enforces the 500 ms /cmd_vel watchdog neutral brake.
    """

    def __init__(self):
        super().__init__('simulated_mega_bridge_node')

        self.declare_parameter('wheel_radius', geo('wheel_radius', 0.10, self.get_logger()))          # 200 mm diameter
        self.declare_parameter('track_width', geo('track_width', 0.653, self.get_logger()))          # 653 mm
        self.declare_parameter('encoder_cpr', 39524)          # RMCS-5030 CPR
        self.declare_parameter('encoder_noise_std_ticks', 1.2)
        self.declare_parameter('publish_derived_imu', False)
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('imu_yaw_noise_std', 0.0025)
        self.declare_parameter('imu_gyro_noise_std', 0.0015)
        self.declare_parameter('imu_accel_noise_std', 0.017)
        self.declare_parameter('enable_realistic_noise', False)
        self.declare_parameter('imu_yaw_bias_drift_deg_per_min', 0.5)
        self.declare_parameter('wheel_scale_factor', 1.0)
        self.declare_parameter('slick_slip_gain', 0.0)
        self.declare_parameter('watchdog_timeout_s', 0.5)
        self.declare_parameter('seed', 42)

        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.track_width = float(self.get_parameter('track_width').value)
        self.encoder_cpr = int(self.get_parameter('encoder_cpr').value)
        self.enc_noise_std = float(self.get_parameter('encoder_noise_std_ticks').value)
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
        self.wheel_scale_factor = float(
            os.environ.get('IGVC_WHEEL_SCALE_FACTOR', self.get_parameter('wheel_scale_factor').value)
        )
        self.slick_slip_gain = float(
            os.environ.get('IGVC_SLICK_SLIP_GAIN', self.get_parameter('slick_slip_gain').value)
        )
        self.watchdog_timeout_s = float(self.get_parameter('watchdog_timeout_s').value)
        self.ticks_per_meter = self.encoder_cpr / (2.0 * math.pi * self.wheel_radius)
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
        self.last_enc_ns: Optional[int] = None

        # Watchdog state on incoming non-zero /cmd_vel commands
        self.last_cmd_ns: Optional[int] = None
        self.cmd_active = False
        self.watchdog_tripped = False

        # Sub-tick phase accumulator and quantized counter for 6 wheels
        self.cumulative_ticks = [0.0] * 6
        self.sent_int_ticks = [0] * 6

        # Arm joint positions
        self.arm_positions = [0.0, 0.0, 0.0, 0.0]
        self.arm_targets = [0.0, 0.0, 0.0, 0.0]
        self.gripper_closed = False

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
        self.finger_pos = None            # gripper_finger_1_joint from Gazebo (/joint_states): the grip current follows it, not the command
        self.create_subscription(JointState, '/joint_states', self._joint_cb, 10)
        self.arm_timer = self.create_timer(0.10, self.publish_arm_feedback)
        # Optional 100 Hz Derived IMU Loop
        if self.publish_derived_imu:
            self.imu_timer = self.create_timer(0.01, self.publish_imu_state)

        self.get_logger().info(
            f'SimulatedMegaBridgeNode active (50 Hz /encoder_state @ {self.encoder_cpr} CPR, '
            f'derived_imu={self.publish_derived_imu}).'
        )

    def _now_ns(self) -> int:
        return self.get_clock().now().nanoseconds

    def _on_param_update(self, params) -> SetParametersResult:
        for p in params:
            if p.name == 'enable_realistic_noise':
                self.enable_realistic_noise = bool(p.value)
            elif p.name == 'imu_yaw_bias_drift_deg_per_min':
                self.imu_yaw_bias_drift_deg_per_min = float(p.value)
            elif p.name == 'wheel_scale_factor':
                self.wheel_scale_factor = float(p.value)
            elif p.name == 'slick_slip_gain':
                self.slick_slip_gain = float(p.value)
        return SetParametersResult(successful=True)

    def pose_callback(self, msg: PoseStamped):
        self.world_x = float(msg.pose.position.x)
        self.world_y = float(msg.pose.position.y)

    def _in_low_friction_zone(self) -> bool:
        # Slick-tile test patch in igvc_arena.sdf: x in [29.5, 34.5], y in [-6.5, -3.5]
        wx = self.world_x if self.world_x is not None else self.curr_x
        wy = self.world_y if self.world_y is not None else self.curr_y
        return (29.5 <= wx <= 34.5) and (-6.5 <= wy <= -3.5)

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
        self.arm_targets = list(msg.joint_angles)
        self.gripper_closed = msg.gripper_close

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
        now_ns = self._now_ns()
        self._enforce_watchdog(now_ns)

        if self.last_enc_ns is None or now_ns <= self.last_enc_ns:
            dt = 0.02
        else:
            dt = max(0.002, min(0.20, (now_ns - self.last_enc_ns) * 1e-9))
        self.last_enc_ns = now_ns

        if self.estop:
            deltas = [0] * 6
        else:
            v_left = self.curr_vx - (self.curr_wz * self.track_width) / 2.0
            v_right = self.curr_vx + (self.curr_wz * self.track_width) / 2.0
            scale = self.wheel_scale_factor
            if self._in_low_friction_zone():
                slip_gain = self.slick_slip_gain if self.slick_slip_gain > 0.0 else (
                    0.25 if self.enable_realistic_noise else 0.0
                )
                scale *= (1.0 + slip_gain)
            deltas, self.cumulative_ticks, self.sent_int_ticks = integrate_quantized_encoder_ticks(
                self.cumulative_ticks,
                self.sent_int_ticks,
                v_left * scale,
                v_right * scale,
                dt,
                self.ticks_per_meter,
                noise_std_ticks=self.enc_noise_std,
                rng=self.rng,
            )

        enc_msg = EncoderState()
        enc_msg.ticks = deltas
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
        if 'gripper_finger_1_joint' in msg.name:
            self.finger_pos = float(msg.position[msg.name.index('gripper_finger_1_joint')])

    def publish_arm_feedback(self):
        for i in range(4):
            diff = self.arm_targets[i] - self.arm_positions[i]
            step = 0.15
            if abs(diff) > step:
                self.arm_positions[i] += math.copysign(step, diff)
            else:
                self.arm_positions[i] = self.arm_targets[i]

        arm_fb = ArmFeedback()
        arm_fb.joint_positions = [float(p) for p in self.arm_positions]
        arm_fb.gripper_state = self.gripper_closed
        arm_fb.grip_current = self.grip_sensor.update(self.get_clock().now().nanoseconds * 1e-9, self.gripper_closed, self.finger_pos)
        self.arm_fb_pub.publish(arm_fb)

        for i in range(4):
            f_msg = Float64()
            f_msg.data = float(self.arm_positions[i])
            self.gz_arm_pubs[i].publish(f_msg)

        # Finger axis is +Y at radial +0.025 m: negative angle closes inward, positive opens outward
        finger_angle = -0.45 if self.gripper_closed else 0.40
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
