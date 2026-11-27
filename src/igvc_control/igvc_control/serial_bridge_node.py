import struct
import serial
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32
from igvc_msgs.msg import EncoderState, ArmCommand, ArmFeedback

START_BYTE = 0xAA


def compute_checksum(msg_id: int, length: int, payload: bytes) -> int:
    cs = msg_id ^ length
    for b in payload:
        cs ^= b
    return cs & 0xFF


class SerialBridgeNode(Node):
    """
    Bidirectional USB-Serial bridge connecting RPi 5 to ESP32 boards:
    - Transmits /cmd_vel as Message 0x10 (v, omega) to Motor ESP32 at 10-20 Hz
    - Transmits /arm_cmd as Message 0x11 (joint targets + gripper) to Arm ESP32
    - Receives Message 0x01 from Motor ESP32 -> publishes /encoder_state (50 Hz)
    - Receives Message 0x02 from Arm ESP32 -> publishes /arm_feedback (10 Hz)
    - Receives Message 0x20 from IMU Bridge -> publishes /imu/data (100 Hz)
    - Receives Message 0x03 (battery voltage, `<f`) -> publishes /battery_voltage (5 Hz)

    single_port:=true is the Arduino Mega mode: ONE USB-Serial link carries every frame in both directions (frames are told
    apart by MSG_ID), `port` is that link. The three-port mode (motor/arm/imu ports) is kept for the retired ESP32 boards.
    """

    def __init__(self):
        super().__init__('serial_bridge_node')

        self.declare_parameter('motor_port', '/dev/ttyESP32_MOTOR')
        self.declare_parameter('arm_port', '/dev/ttyESP32_ARM')
        self.declare_parameter('imu_port', '/dev/ttyESP32_IMU')
        self.declare_parameter('enable_imu_serial', True)
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('single_port', False)
        self.declare_parameter('port', '/dev/ttyMEGA')

        motor_port = self.get_parameter('motor_port').value
        arm_port = self.get_parameter('arm_port').value
        imu_port = self.get_parameter('imu_port').value
        self.enable_imu_serial = bool(self.get_parameter('enable_imu_serial').value)
        baud = self.get_parameter('baud_rate').value

        self.single_port = bool(self.get_parameter('single_port').value)
        if self.single_port:
            self.ser_main = self._open_serial('Arduino Mega', self.get_parameter('port').value, baud)
            self.ser_motor = self.ser_arm = self.ser_main      # commands for every subsystem leave on the one link
            self.ser_imu = None                                # nothing is read from here: ser_main carries IMU frames too
        else:
            self.ser_main = None
            self.ser_motor = self._open_serial('Motor ESP32', motor_port, baud)
            self.ser_arm = self._open_serial('Arm ESP32', arm_port, baud)
            self.ser_imu = (
                self._open_serial('IMU ESP32', imu_port, baud) if self.enable_imu_serial else None
            )

        # Publishers
        self.enc_pub = self.create_publisher(EncoderState, '/encoder_state', 10)
        self.arm_fb_pub = self.create_publisher(ArmFeedback, '/arm_feedback', 10)
        self.imu_pub = (
            self.create_publisher(Imu, '/imu/data', qos_profile_sensor_data)
            if self.enable_imu_serial else None
        )
        self.battery_pub = self.create_publisher(Float32, '/battery_voltage', 10)

        # Subscribers
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.arm_sub = self.create_subscription(ArmCommand, '/arm_cmd', self.arm_cmd_callback, 10)

        # Receive Poll Timer (100 Hz)
        self.poll_timer = self.create_timer(0.01, self.read_serial)

        self.motor_rx_buffer = bytearray()
        self.arm_rx_buffer = bytearray()
        self.imu_rx_buffer = bytearray()
        self.main_rx_buffer = bytearray()

    def _open_serial(self, label: str, port: str, baud: int):
        try:
            ser = serial.Serial(port, baud, timeout=0.01)
            self.get_logger().info(f'Connected to {label} on {port}')
            return ser
        except Exception as e:
            self.get_logger().warn(f'Could not open {label} port {port}: {e}')
            return None

    def cmd_vel_callback(self, msg: Twist):
        if self.ser_motor and self.ser_motor.is_open:
            payload = struct.pack('<ff', float(msg.linear.x), float(msg.angular.z))
            msg_id = 0x10
            length = len(payload)
            cs = compute_checksum(msg_id, length, payload)
            packet = bytes([START_BYTE, msg_id, length]) + payload + bytes([cs])
            self.ser_motor.write(packet)

    def arm_cmd_callback(self, msg: ArmCommand):
        if self.ser_arm and self.ser_arm.is_open:
            payload = struct.pack('<ffffB', msg.joint_angles[0], msg.joint_angles[1],
                                  msg.joint_angles[2], msg.joint_angles[3],
                                  1 if msg.gripper_close else 0)
            msg_id = 0x11
            length = len(payload)
            cs = compute_checksum(msg_id, length, payload)
            packet = bytes([START_BYTE, msg_id, length]) + payload + bytes([cs])
            self.ser_arm.write(packet)

    def read_serial(self):
        if self.single_port:
            if self.ser_main and self.ser_main.is_open and self.ser_main.in_waiting:
                self.main_rx_buffer.extend(self.ser_main.read(self.ser_main.in_waiting))
                for msg_id, length, payload in self._drain_frames(self.main_rx_buffer):
                    self._dispatch(msg_id, length, payload)
            return

        if self.ser_motor and self.ser_motor.is_open and self.ser_motor.in_waiting:
            self.motor_rx_buffer.extend(self.ser_motor.read(self.ser_motor.in_waiting))
            self.process_motor_buffer()

        if self.ser_arm and self.ser_arm.is_open and self.ser_arm.in_waiting:
            self.arm_rx_buffer.extend(self.ser_arm.read(self.ser_arm.in_waiting))
            self.process_arm_buffer()

        if self.ser_imu and self.ser_imu.is_open and self.ser_imu.in_waiting:
            self.imu_rx_buffer.extend(self.ser_imu.read(self.ser_imu.in_waiting))
            self.process_imu_buffer()

    def _drain_frames(self, rx_buffer: bytearray):
        frames = []
        while len(rx_buffer) >= 4:
            if rx_buffer[0] != START_BYTE:
                rx_buffer.pop(0)
                continue

            msg_id = rx_buffer[1]
            length = rx_buffer[2]
            if length > 64:
                rx_buffer.pop(0)
                continue
            total_len = 3 + length + 1

            if len(rx_buffer) < total_len:
                break

            payload = bytes(rx_buffer[3:3 + length])
            cs = rx_buffer[3 + length]
            del rx_buffer[:total_len]

            if compute_checksum(msg_id, length, payload) == cs:
                frames.append((msg_id, length, payload))
        return frames

    def _handle_arm_feedback(self, payload: bytes):
        joints = struct.unpack('<4f', payload[0:16])
        gripper_state, current = struct.unpack('<Bf', payload[16:21])
        arm_fb = ArmFeedback()
        arm_fb.joint_positions = list(joints)
        arm_fb.gripper_state = bool(gripper_state)
        arm_fb.grip_current = float(current)
        self.arm_fb_pub.publish(arm_fb)

    def _handle_encoder(self, payload: bytes):
        ticks = struct.unpack('<6i', payload[0:24])
        seq, estop = struct.unpack('<IB', payload[24:29])
        enc_msg = EncoderState()
        enc_msg.ticks = list(ticks)
        enc_msg.seq = seq
        enc_msg.estop = bool(estop)
        self.enc_pub.publish(enc_msg)

    def _handle_imu(self, payload: bytes):
        # 4 floats quat (w,x,y,z), 3 gyro, 3 accel
        qw, qx, qy, qz, gx, gy, gz, ax, ay, az = struct.unpack('<10f', payload)
        imu_msg = Imu()
        imu_msg.header.stamp = self.get_clock().now().to_msg()
        imu_msg.header.frame_id = 'imu_link'
        imu_msg.orientation.w = qw
        imu_msg.orientation.x = qx
        imu_msg.orientation.y = qy
        imu_msg.orientation.z = qz
        imu_msg.angular_velocity.x = gx
        imu_msg.angular_velocity.y = gy
        imu_msg.angular_velocity.z = gz
        imu_msg.linear_acceleration.x = ax
        imu_msg.linear_acceleration.y = ay
        imu_msg.linear_acceleration.z = az
        self.imu_pub.publish(imu_msg)

    def _dispatch(self, msg_id: int, length: int, payload: bytes):
        """Route one valid frame by MSG_ID and exact length. Unknown ids / lengths are dropped."""
        if msg_id == 0x01 and length == 29:
            self._handle_encoder(payload)
        elif msg_id == 0x02 and length == 21:
            self._handle_arm_feedback(payload)
        elif msg_id == 0x03 and length == 4:
            volts, = struct.unpack('<f', payload)
            self.battery_pub.publish(Float32(data=float(volts)))
        elif msg_id == 0x20 and length == 40 and self.imu_pub is not None:
            self._handle_imu(payload)

    def process_motor_buffer(self):
        for msg_id, length, payload in self._drain_frames(self.motor_rx_buffer):
            if msg_id in (0x01, 0x02, 0x03):
                self._dispatch(msg_id, length, payload)

    def process_arm_buffer(self):
        for msg_id, length, payload in self._drain_frames(self.arm_rx_buffer):
            if msg_id == 0x02:
                self._dispatch(msg_id, length, payload)

    def process_imu_buffer(self):
        for msg_id, length, payload in self._drain_frames(self.imu_rx_buffer):
            if msg_id == 0x20:
                self._dispatch(msg_id, length, payload)


def main(args=None):
    rclpy.init(args=args)
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
