import struct

import serial
from serial import SerialException
import rclpy
from rclpy.exceptions import ParameterUninitializedException
from rclpy.parameter import Parameter
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, Vector3Stamped
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32
from igvc_msgs.msg import EncoderState, ArmCommand, ArmFeedback
from igvc_control.micolink_flow import (MSG_FLOW, FLOW_PAYLOAD_LEN, FlowConfig, FlowGeometry, FlowPipeline, decode_flow_payload,
                                        roll_pitch_from_quat)

START_BYTE = 0xAA
MSG_ESTOP_SW = 0x12          # Pi -> Mega, LEN 1: 1 = latch software E-stop, 0 = clear
REOPEN_PERIOD_S = 2.0
ESTOP_RESEND_PERIOD_S = 0.5  # 2 Hz, only while the value is True
ESTOP_CLEAR_REPEAT_S = 0.1   # spacing of the clear repeats after a True->False edge
ESTOP_CLEAR_FRAMES = 3       # total clear frames per True->False edge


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
    - Receives Message 0x04 (MTF-02P optical flow + ToF, 12 bytes) -> /vo_speed (Vector3Stamped, base_link) ONLY when
      enable_flow_vo:=true (default false, so the sim flow sensor / visual_odometry_node stay the only /vo_speed publishers)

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

        self.baud = baud
        self._warned = set()                  # log each port fault once until it recovers
        self.single_port = bool(self.get_parameter('single_port').value)
        # attr name -> (label, port); every link is (re)opened by _reopen_timer_cb every REOPEN_PERIOD_S
        self._links = {}
        if self.single_port:
            self._links['ser_main'] = ('Arduino Mega', self.get_parameter('port').value)
        else:
            self._links['ser_motor'] = ('Motor ESP32', motor_port)
            self._links['ser_arm'] = ('Arm ESP32', arm_port)
            if self.enable_imu_serial:
                self._links['ser_imu'] = ('IMU ESP32', imu_port)
        self.ser_main = self.ser_motor = self.ser_arm = self.ser_imu = None
        for attr, (label, port) in self._links.items():
            setattr(self, attr, self._open_serial(label, port, baud))
        self._sync_single_port_aliases()

        # Publishers
        self.enc_pub = self.create_publisher(EncoderState, '/encoder_state', 10)
        self.arm_fb_pub = self.create_publisher(ArmFeedback, '/arm_feedback', 10)
        self.imu_pub = (
            self.create_publisher(Imu, '/imu/data', qos_profile_sensor_data)
            if self.enable_imu_serial else None
        )
        self.battery_pub = self.create_publisher(Float32, '/battery_voltage', 10)

        # MTF-02P flow -> /vo_speed. Off by default. Axis map, signs, height offset and good flow_status values are UNVERIFIED bench items.
        self.declare_parameter('enable_flow_vo', False)
        self.declare_parameter('flow_height_offset_m', 0.0)
        self.declare_parameter('flow_swap_axes', False)
        self.declare_parameter('flow_sign_x', 1.0)
        self.declare_parameter('flow_sign_y', 1.0)
        self.declare_parameter('flow_good_status', Parameter.Type.INTEGER_ARRAY)   # not set = accept every flow_status (TODO bench)
        # Mount position of the flow sensor in base_link (yaw-rate lever arm). The real mount is NOT decided yet: 0.0 = no correction.
        self.declare_parameter('flow_pos_x', 0.0)
        self.declare_parameter('flow_pos_y', 0.0)
        self.flow_enabled = bool(self.get_parameter('enable_flow_vo').value)
        try:
            good = self.get_parameter('flow_good_status').value
        except ParameterUninitializedException:
            good = None
        self.flow_cfg = FlowConfig(
            height_offset_m=float(self.get_parameter('flow_height_offset_m').value),
            swap_axes=bool(self.get_parameter('flow_swap_axes').value),
            sign_x=float(self.get_parameter('flow_sign_x').value),
            sign_y=float(self.get_parameter('flow_sign_y').value),
            good_status=[int(g) for g in good] if good else [])
        self.flow_pipe = FlowPipeline(self.flow_cfg, FlowGeometry(pos_x=float(self.get_parameter('flow_pos_x').value),
                                                                  pos_y=float(self.get_parameter('flow_pos_y').value)))
        self.vo_pub = self.create_publisher(Vector3Stamped, '/vo_speed', 10) if self.flow_enabled else None

        # Subscribers
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.arm_sub = self.create_subscription(ArmCommand, '/arm_cmd', self.arm_cmd_callback, 10)
        # /estop: same QoS as simulated_esp32_bridge (reliable, volatile, depth 10); a transient_local subscriber would not match its publishers.
        self.estop_sub = self.create_subscription(Bool, '/estop', self.estop_callback, 10)
        self.estop_clear_left = 0             # remaining repeats of the one-off 0x12 = 0 after a True->False edge
        self.estop_state = None               # None until the first /estop message: nothing is sent before then

        # Receive Poll Timer (100 Hz)
        self.poll_timer = self.create_timer(0.01, self.read_serial)
        self.reopen_timer = self.create_timer(REOPEN_PERIOD_S, self._reopen_timer_cb)
        self.estop_timer = self.create_timer(ESTOP_RESEND_PERIOD_S, self._send_estop)
        self.estop_clear_timer = self.create_timer(ESTOP_CLEAR_REPEAT_S, self._send_estop_clear_repeat)

        self.motor_rx_buffer = bytearray()
        self.arm_rx_buffer = bytearray()
        self.imu_rx_buffer = bytearray()
        self.main_rx_buffer = bytearray()

    def _warn_once(self, key: str, text: str):
        if key not in self._warned:
            self._warned.add(key)
            self.get_logger().warn(text)

    def _open_serial(self, label: str, port: str, baud: int):
        try:
            ser = serial.Serial(port, baud, timeout=0.01, write_timeout=0.05)
        except (SerialException, OSError, ValueError) as e:
            self._warn_once(f'open:{port}', f'Could not open {label} port {port}: {e} (retrying every {REOPEN_PERIOD_S:.0f} s)')
            return None
        self._warned.discard(f'open:{port}')
        self._warned.discard(f'io:{port}')
        self.get_logger().info(f'Connected to {label} on {port}')
        return ser

    def _sync_single_port_aliases(self):
        if self.single_port:
            self.ser_motor = self.ser_arm = self.ser_main    # commands for every subsystem leave on the one link
            self.ser_imu = None                              # nothing is read from here: ser_main carries IMU frames too

    def _reopen_timer_cb(self):
        for attr, (label, port) in self._links.items():
            ser = getattr(self, attr)
            if ser is not None and not ser.is_open:
                self._link_failed(attr, 'port closed')
            if getattr(self, attr) is None:
                setattr(self, attr, self._open_serial(label, port, self.baud))
        self._sync_single_port_aliases()

    def _link_failed(self, attr: str, exc: Exception):
        """Close a broken link (once logged); _reopen_timer_cb retries it. Never raises."""
        label, port = self._links[attr]
        self._warn_once(f'io:{port}', f'{label} port {port} failed: {exc}; closing, will retry every {REOPEN_PERIOD_S:.0f} s')
        ser = getattr(self, attr)
        setattr(self, attr, None)
        try:
            if ser is not None:
                ser.close()
        except Exception:
            pass
        self._rx_buffer_for(attr).clear()
        self._sync_single_port_aliases()

    def _rx_buffer_for(self, attr: str) -> bytearray:
        return {'ser_main': self.main_rx_buffer, 'ser_motor': self.motor_rx_buffer,
                'ser_arm': self.arm_rx_buffer, 'ser_imu': self.imu_rx_buffer}[attr]

    def _write(self, attr: str, packet: bytes):
        ser = getattr(self, attr)
        if ser is None:
            return
        try:
            if ser.is_open:
                ser.write(packet)
        except (SerialException, OSError) as e:
            self._link_failed(attr, e)

    def _link_attr_of(self, ser):
        if ser is None:
            return None
        for attr in self._links:
            if getattr(self, attr) is ser:
                return attr
        return None

    def cmd_vel_callback(self, msg: Twist):
        payload = struct.pack('<ff', float(msg.linear.x), float(msg.angular.z))
        self._write(self._link_attr_of(self.ser_motor) or 'ser_motor', self._pack(0x10, payload))

    def arm_cmd_callback(self, msg: ArmCommand):
        payload = struct.pack('<ffffB', msg.joint_angles[0], msg.joint_angles[1],
                              msg.joint_angles[2], msg.joint_angles[3],
                              1 if msg.gripper_close else 0)
        self._write(self._link_attr_of(self.ser_arm) or 'ser_arm', self._pack(0x11, payload))

    def estop_callback(self, msg: Bool):
        new = bool(msg.data)
        prev = self.estop_state
        self.estop_state = new
        if new:
            self.estop_clear_left = 0
            if prev is not True:
                self._write_estop(1)
        elif prev is True:
            # True->False edge only: a bare False (first message, or False after False) never clears the latch.
            self._write_estop(0)
            self.estop_clear_left = ESTOP_CLEAR_FRAMES - 1

    def _write_estop(self, value: int):
        self._write(self._link_attr_of(self.ser_motor) or 'ser_motor',
                    self._pack(MSG_ESTOP_SW, bytes([value])))

    def _send_estop(self):
        """Re-send 0x12 = 1 at 2 Hz while /estop is True. Never re-sends 0 (an explicit operator clear is required)."""
        if self.estop_state is True:
            self._write_estop(1)

    def _send_estop_clear_repeat(self):
        if self.estop_clear_left > 0 and self.estop_state is False:
            self.estop_clear_left -= 1
            self._write_estop(0)
        else:
            self.estop_clear_left = 0

    @staticmethod
    def _pack(msg_id: int, payload: bytes) -> bytes:
        return bytes([START_BYTE, msg_id, len(payload)]) + payload + bytes([compute_checksum(msg_id, len(payload), payload)])

    def _read_link(self, attr: str, buf: bytearray) -> bool:
        """Read pending bytes of one link into buf. Returns True when new data was added; never raises."""
        ser = getattr(self, attr)
        if ser is None:
            return False
        try:
            if ser.is_open and ser.in_waiting:
                buf.extend(ser.read(ser.in_waiting))
                return True
        except (SerialException, OSError) as e:
            self._link_failed(attr, e)
        return False

    def read_serial(self):
        if self.single_port:
            if self._read_link('ser_main', self.main_rx_buffer):
                for msg_id, length, payload in self._drain_frames(self.main_rx_buffer):
                    self._dispatch(msg_id, length, payload)
            return
        if self._read_link('ser_motor', self.motor_rx_buffer):
            self.process_motor_buffer()
        if self._read_link('ser_arm', self.arm_rx_buffer):
            self.process_arm_buffer()
        if self._read_link('ser_imu', self.imu_rx_buffer):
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
            if compute_checksum(msg_id, length, payload) != cs:
                rx_buffer.pop(0)                 # false start: drop ONE byte and rescan, a good frame inside the claimed span survives
                continue
            del rx_buffer[:total_len]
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
        roll, pitch = roll_pitch_from_quat(qw, qx, qy, qz)
        self.flow_pipe.set_imu(gx, gy, gz, roll, pitch)      # gyro + tilt for the flow compensation

    def _handle_flow(self, payload: bytes):
        sample = decode_flow_payload(payload)
        if sample is None:
            return
        cfg = self.flow_cfg
        ok = sample.distance_mm >= max(cfg.min_distance_mm, 1) and (not cfg.good_status or sample.flow_status in cfg.good_status)
        now = self.get_clock().now()
        vx, vy, q = self.flow_pipe.convert(sample.flow_vel_x, sample.flow_vel_y, sample.distance_mm / 1000.0 if ok else 0.0,
                                           min(max(sample.flow_quality / 255.0, 0.0), 1.0) if ok else 0.0, now.nanoseconds * 1e-9)
        out = Vector3Stamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'
        out.vector.x, out.vector.y, out.vector.z = vx, vy, q
        self.vo_pub.publish(out)

    def _dispatch(self, msg_id: int, length: int, payload: bytes):
        """Route one valid frame by MSG_ID and exact length. Unknown ids / lengths are dropped."""
        if msg_id == 0x01 and length == 29:
            self._handle_encoder(payload)
        elif msg_id == 0x02 and length == 21:
            self._handle_arm_feedback(payload)
        elif msg_id == 0x03 and length == 4:
            volts, = struct.unpack('<f', payload)
            self.battery_pub.publish(Float32(data=float(volts)))
        elif msg_id == MSG_FLOW and length == FLOW_PAYLOAD_LEN and self.vo_pub is not None:
            self._handle_flow(payload)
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
