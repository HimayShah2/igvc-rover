import struct
import os
import time

import serial
from serial import SerialException
import rclpy
from rclpy.exceptions import ParameterUninitializedException
from rclpy.parameter import Parameter
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, Vector3Stamped
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import Bool, Float32
from igvc_msgs.msg import EncoderState, ArmCommand, ArmFeedback
try:
    from igvc_description.geometry import geo
except ImportError:
    def geo(name, default, logger=None):
        return default
from igvc_control.arm_codec import (ARM_FB_LENGTHS, MSG_ARM_CMD, MSG_ARM_CONFIG, decode_arm_feedback, encode_arm_cmd,
                                    encode_arm_config)
from igvc_control.micolink_flow import (DEFAULT_MSP_RAD_PER_COUNT, MSG_FLOW, FLOW_PAYLOAD_LEN, FlowConfig, FlowGeometry, FlowPipeline, FlowSample,
                                        MtfSerialParser, decode_flow_payload, roll_pitch_from_quat)

START_BYTE = 0xAA
MSG_ULTRASONIC = 0x05        # Mega -> Pi, LEN 10: 5x uint16 mm (FL, FR, RL, RR, REAR)
ULTRASONIC_PAYLOAD_LEN = 10
ULTRASONIC_NAMES = ('fl', 'fr', 'rl', 'rr', 'rear')
MSG_ESTOP_SW = 0x12          # Pi -> Mega, LEN 1: 1 = latch software E-stop, 0 = clear
REOPEN_PERIOD_S = 2.0
MEGA_BOOT_WAIT_S = 2.0       # Mega auto-reset on port open (DTR): bootloader time before frames are accepted
ESTOP_RESEND_PERIOD_S = 0.5  # 2 Hz, only while the value is True
ESTOP_CLEAR_REPEAT_S = 0.1   # spacing of the clear repeats after a True->False edge
ESTOP_CLEAR_FRAMES = 3       # total clear frames per True->False edge
ESTOP_ECHO_EXPIRE_S = 1.0    # a /estop message the bridge published and has not seen come back after this long is forgotten


def compute_checksum(msg_id: int, length: int, payload: bytes) -> int:
    cs = msg_id ^ length
    for b in payload:
        cs ^= b
    return cs & 0xFF



def port_holders(port: str, proc_root: str = '/proc') -> list:
    """PIDs (other than this one) that have the device `port` open, from /proc/<pid>/fd. Empty when the port does not exist
    or /proc cannot be read (never blocks an open by mistake)."""
    try:
        target = os.path.realpath(port)
        if not os.path.exists(target):
            return []
        pids = [d for d in os.listdir(proc_root) if d.isdigit()]
    except OSError:
        return []
    me, out = os.getpid(), []
    for pid in pids:
        if int(pid) == me:
            continue
        fd_dir = os.path.join(proc_root, pid, 'fd')
        try:
            for fd in os.listdir(fd_dir):
                try:
                    if os.path.realpath(os.path.join(fd_dir, fd)) == target:
                        out.append(int(pid))
                        break
                except OSError:
                    continue
        except OSError:
            continue
    return out

class SerialBridgeNode(Node):
    """
    Bidirectional USB-Serial bridge between the RPi 5 and the Arduino Mega 2560 (ONE link, `port`, default /dev/ttyMEGA).
    Every frame travels on that link in both directions; frames are told apart by MSG_ID (docs/mega_protocol.md):
    - Transmits /cmd_vel as Message 0x10 (v, omega) at 10-20 Hz
    - Transmits /arm_cmd as Message 0x11 (joint targets + gripper)
    - Transmits /estop as Message 0x12 (software E-stop latch / clear)
    - Publishes /estop = True when the Mega reports its E-stop latched (frame 0x01, E-stop byte: the hardware pin OR a software latch).
      Merge rule (2026-12-08): /estop is latched when EITHER source is latched. The Mega frame can only set it True (rising edge,
      repeated at 2 Hz while latched) and only the Mega reporting clear (and no software True in force) sets it False. A software
      False (GUI / test harness) never overrides a hardware latch: while the Mega still reports latched, the bridge re-asserts True
      at once. The bridge's own /estop messages are recognised when they come back through its subscription and are not taken as
      a software command (so a hardware latch does not turn into a software latch that needs its own clear).
    - Receives Message 0x01 -> publishes /encoder_state (50 Hz; no encoders: E-stop + seq)
    - Receives Message 0x02 -> publishes /arm_feedback (20 Hz; 34 B v2, 21 B old firmware)
    - Receives Message 0x20 -> publishes /imu/data (100 Hz) when enable_imu_serial is true
    - Receives Message 0x03 (battery voltage, `<f`) -> publishes /battery_voltage (5 Hz)
    - Receives Message 0x04 (MTF-02P optical flow + ToF, 12 bytes) -> /vo_speed (Vector3Stamped, base_link) ONLY when
      enable_flow_vo:=true (default false, so the sim flow sensor / visual_odometry_node stay the only /vo_speed publishers)

    The retired three-board ESP32 mode (motor/arm/imu ports) was removed on 2026-12-04; it is archived in archive/esp32/.
    """

    def __init__(self):
        super().__init__('serial_bridge_node')

        self.declare_parameter('enable_imu_serial', True)
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('port', '/dev/ttyMEGA')

        self.enable_imu_serial = bool(self.get_parameter('enable_imu_serial').value)
        baud = self.get_parameter('baud_rate').value

        self.baud = baud
        self._warned = set()                  # log each port fault once until it recovers
        # the one Mega link; _reopen_timer_cb (re)opens it every REOPEN_PERIOD_S
        self.label, self.port = 'Arduino Mega', self.get_parameter('port').value
        # Opening the Mega port toggles DTR and resets the board; its bootloader ignores bytes for about 1-2 s. Frames sent in that
        # window are lost and the reply bytes are boot noise, so wait mega_boot_wait_s, flush the input, then re-send the E-stop state.
        self.mega_boot_wait_s = max(0.0, float(self.declare_parameter('mega_boot_wait_s', MEGA_BOOT_WAIT_S).value))
        self.main_ready_t = 0.0               # monotonic time from which the Mega link is used (after the boot wait)
        self.main_booting = False
        self.ser_main = self._open_main()

        # Publishers
        self.enc_pub = self.create_publisher(EncoderState, '/encoder_state', 10)
        self.arm_enabled = bool(self.declare_parameter('arm_enabled', False).value)   # False (PoC round): no ArmCmd frames sent, 0x02 frames ignored
        self.arm_fb_pub = self.create_publisher(ArmFeedback, '/arm_feedback', 10)
        # 0x13 ArmConfig: ramp rates and gripper squeeze (defaults = robot_geometry.yaml, the same numbers the firmware is built with).
        # Sent after every Mega boot and every arm_config_period_s (idempotent). The last 0x11 is repeated at 5 Hz: the Mega freezes
        # the arm when neither 0x10 nor 0x11 arrives for 500 ms (link watchdog) and ignores a repeat of the pose it already has.
        self.arm_rates = [float(v) for v in self.declare_parameter('arm_ramp_rad_s', [float(v) for v in geo('arm_ramp_rad_s', [1.2, 1.0, 1.0, 1.0])]).value]
        self.grip_open_us = int(geo('gripper_open_us', 1000))
        self.grip_close_us = int(geo('gripper_close_us', 2200))
        self.arm_cfg_payload = None
        if self.arm_enabled:
            try:
                self.arm_cfg_payload = encode_arm_config(
                    self.arm_rates, int(self.declare_parameter('gripper_rate_us_s', int(geo('gripper_rate_us_s', 1200))).value),
                    int(self.declare_parameter('gripper_backoff_us', int(geo('gripper_backoff_us', 60))).value),
                    float(self.declare_parameter('gripper_stall_a', float(geo('gripper_stall_a', 0.6))).value),
                    float(self.declare_parameter('gripper_dwell_ms', float(geo('gripper_dwell_ms', 300))).value))
            except ValueError as e:
                self.get_logger().error(f'ArmConfig not sent: {e}')
        self.last_arm_payload = None
        self.arm_cfg_period_s = float(self.declare_parameter('arm_config_period_s', 5.0).value)
        self._arm_cfg_t = 0.0
        self.imu_pub = (
            self.create_publisher(Imu, '/imu/data', qos_profile_sensor_data)
            if self.enable_imu_serial else None
        )
        self.battery_pub = self.create_publisher(Float32, '/battery_voltage', 10)

        # 5x top-plate ultrasonic sensors (Mega frame 0x05 -> sensor_msgs/Range)
        self.declare_parameter('enable_ultrasonic', True)
        self.declare_parameter('ultrasonic_fov', geo('ultrasonic_fov', 0.5236))
        self.declare_parameter('ultrasonic_min_range', geo('ultrasonic_min_range', 0.05))
        self.declare_parameter('ultrasonic_max_range', geo('ultrasonic_max_range', 2.5))
        self.declare_parameter('ultrasonic_topics', [f'/ultrasonic/{n}' for n in ULTRASONIC_NAMES])
        self.ultrasonic_enabled = bool(self.get_parameter('enable_ultrasonic').value)
        self.us_fov = float(self.get_parameter('ultrasonic_fov').value)
        self.us_min_range = float(self.get_parameter('ultrasonic_min_range').value)
        self.us_max_range = float(self.get_parameter('ultrasonic_max_range').value)
        us_topics = list(self.get_parameter('ultrasonic_topics').value)
        self.us_pubs = (
            [self.create_publisher(Range, t, qos_profile_sensor_data) for t in us_topics]
            if self.ultrasonic_enabled and len(us_topics) == len(ULTRASONIC_NAMES) else []
        )

        # MTF-02P flow -> /vo_speed. Off by default. Axis map, signs, height offset and good flow_status values are UNVERIFIED bench items.
        self.declare_parameter('enable_flow_vo', False)
        # Direct Pi UART (merged 2026-12-15 from the code that ran on the Pi, MTF-02P on /dev/ttyAMA0, 3.3 V, no level shifter): a non-empty flow_port
        # makes THIS node read the sensor itself (MicoLink 0xEF or MSPv2 $X<, auto-detected) and the Mega frame 0x04 is ignored. '' = Mega frame 0x04.
        self.declare_parameter('flow_port', '/dev/ttyAMA0')
        self.declare_parameter('flow_baud', 115200)
        self.declare_parameter('flow_msp_rad_per_count', DEFAULT_MSP_RAD_PER_COUNT)   # MSP mode only: rad per raw count (bench-calibrate)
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
        self.flow_port = str(self.get_parameter('flow_port').value).strip()
        self.flow_baud = int(self.get_parameter('flow_baud').value)
        self.mtf_parser = MtfSerialParser(msp_rad_per_count=float(self.get_parameter('flow_msp_rad_per_count').value))
        self.ser_flow = self._open_serial('MTF-02P flow', self.flow_port, self.flow_baud) if (self.flow_enabled and self.flow_port) else None
        if self.flow_enabled and self.imu_pub is None:
            # the IMU does not come through this node (imu_source bno08x_driver / i2c): the flow compensation still needs gyro + tilt
            self.create_subscription(Imu, '/imu/data', self._imu_flow_cb, qos_profile_sensor_data)

        # Subscribers
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.arm_sub = self.create_subscription(ArmCommand, '/arm_cmd', self.arm_cmd_callback, 10)
        # /estop: same QoS as simulated_mega_bridge (reliable, volatile, depth 10); a transient_local subscriber would not match its publishers.
        self.estop_sub = self.create_subscription(Bool, '/estop', self.estop_callback, 10)
        self.estop_clear_left = 0             # remaining repeats of the one-off 0x12 = 0 after a True->False edge
        self.estop_state = None               # SOFTWARE source only: None until the first /estop message from another node
        self.estop_pub = self.create_publisher(Bool, '/estop', 10)   # hardware source: True while the Mega reports its latch
        self.hw_estop = False                 # last E-stop byte of Mega frame 0x01
        self.bus_estop = None                 # last /estop value on the topic (own or foreign): avoids duplicate publishes
        self._estop_echo = []                 # [(value, time)] own publications still expected back through estop_sub

        # Receive Poll Timer (100 Hz)
        self.poll_timer = self.create_timer(0.01, self.read_serial)
        self.reopen_timer = self.create_timer(REOPEN_PERIOD_S, self._reopen_timer_cb)
        self.estop_timer = self.create_timer(ESTOP_RESEND_PERIOD_S, self._send_estop)
        self.arm_timer = self.create_timer(0.2, self._arm_keepalive) if self.arm_enabled else None
        self.estop_clear_timer = self.create_timer(ESTOP_CLEAR_REPEAT_S, self._send_estop_clear_repeat)

        self.main_rx_buffer = bytearray()

    def _warn_once(self, key: str, text: str):
        if key not in self._warned:
            self._warned.add(key)
            self.get_logger().warn(text)

    def _open_serial(self, label: str, port: str, baud: int):
        others = port_holders(port)
        if others:
            # Opening a port another process holds resets the Mega (DTR) and the two bridges then fight: refuse instead (2026-12-17 run).
            self._warn_once(f'busy:{port}', f'{label} port {port} is already open in process(es) {others} (another bridge or '
                                            f'drive_base.sh?): NOT opening it; stop that process. Retrying every {REOPEN_PERIOD_S:.0f} s')
            return None
        self._warned.discard(f'busy:{port}')
        try:
            ser = serial.Serial(port, baud, timeout=0.01, write_timeout=0.05)
        except (SerialException, OSError, ValueError) as e:
            self._warn_once(f'open:{port}', f'Could not open {label} port {port}: {e} (retrying every {REOPEN_PERIOD_S:.0f} s)')
            return None
        self._warned.discard(f'open:{port}')
        self._warned.discard(f'io:{port}')
        self.get_logger().info(f'Connected to {label} on {port}')
        return ser

    def _open_main(self):
        ser = self._open_serial(self.label, self.port, self.baud)
        if ser is not None:
            self.main_ready_t = time.monotonic() + self.mega_boot_wait_s
            self.main_booting = True
            if self.mega_boot_wait_s > 0.0:
                self.get_logger().info(f'Mega reset expected on port open: waiting {self.mega_boot_wait_s:.1f} s before use')
        return ser

    def _main_ready(self, ser) -> bool:
        """False during the boot wait after an open. At its end: flush the boot bytes once and re-send the software E-stop state."""
        if not self.main_booting:
            return True
        if time.monotonic() < self.main_ready_t:
            return False
        self.main_booting = False
        try:
            ser.reset_input_buffer()
        except (SerialException, OSError) as e:
            self._link_failed(e)
            return False
        self.main_rx_buffer.clear()
        self._arm_cfg_t = 0.0                 # the reset dropped the ArmConfig: re-send it on the next keep-alive
        if self.estop_state is True:
            self._write_estop(1)              # the reset cleared the Mega's software latch: assert it again at once
        return True

    def _reopen_timer_cb(self):
        if self.ser_main is not None and not self.ser_main.is_open:
            self._link_failed('port closed')
        if self.ser_main is None:
            self.ser_main = self._open_main()
        if self.flow_enabled and self.flow_port:
            if self.ser_flow is not None and not self.ser_flow.is_open:
                self._flow_link_failed('port closed')
            if self.ser_flow is None:
                self.ser_flow = self._open_serial('MTF-02P flow', self.flow_port, self.flow_baud)

    def _flow_link_failed(self, exc):
        self._warn_once(f'io:{self.flow_port}', f'MTF-02P flow port {self.flow_port} failed: {exc}; closing, will retry every {REOPEN_PERIOD_S:.0f} s')
        ser, self.ser_flow = self.ser_flow, None
        try:
            if ser is not None:
                ser.close()
        except Exception:
            pass
        self.mtf_parser.clear()

    def _read_flow_port(self):
        ser = self.ser_flow
        if ser is None:
            return
        try:
            if not (ser.is_open and ser.in_waiting):
                return
            chunk = ser.read(ser.in_waiting)
        except (SerialException, OSError) as e:
            self._flow_link_failed(e)
            return
        now = self.get_clock().now()
        for sample in self.mtf_parser.feed(chunk, now.nanoseconds * 1e-9):
            self._publish_flow_sample(sample)

    def _imu_flow_cb(self, msg: Imu):
        q, g = msg.orientation, msg.angular_velocity
        roll, pitch = roll_pitch_from_quat(q.w, q.x, q.y, q.z)
        self.flow_pipe.set_imu(g.x, g.y, g.z, roll, pitch)

    def _link_failed(self, exc):
        """Close the broken link (once logged); _reopen_timer_cb retries it. Never raises."""
        self._warn_once(f'io:{self.port}', f'{self.label} port {self.port} failed: {exc}; closing, will retry every {REOPEN_PERIOD_S:.0f} s')
        ser, self.ser_main = self.ser_main, None
        try:
            if ser is not None:
                ser.close()
        except Exception:
            pass
        self.main_rx_buffer.clear()

    def _write(self, packet: bytes):
        ser = self.ser_main
        if ser is None or self.main_booting:
            return                           # no link, or the Mega is still in its bootloader after the open (bytes would be lost)
        try:
            if ser.is_open:
                ser.write(packet)
        except (SerialException, OSError) as e:
            self._link_failed(e)

    def cmd_vel_callback(self, msg: Twist):
        payload = struct.pack('<ff', float(msg.linear.x), float(msg.angular.z))
        self._write(self._pack(0x10, payload))

    def arm_cmd_callback(self, msg: ArmCommand):
        if not self.arm_enabled:
            return
        payload = encode_arm_cmd(msg.joint_angles, msg.gripper_close)
        self.last_arm_payload = payload
        self._write(self._pack(MSG_ARM_CMD, payload))

    def _arm_keepalive(self):
        """5 Hz: repeat the last 0x11 (the Mega ignores a repeat, it only feeds its link watchdog) and send 0x13 periodically."""
        if self.ser_main is None or self.main_booting:
            return
        now = time.monotonic()
        if self.arm_cfg_payload is not None and now - self._arm_cfg_t >= self.arm_cfg_period_s:
            self._arm_cfg_t = now
            self._write(self._pack(MSG_ARM_CONFIG, self.arm_cfg_payload))
        if self.last_arm_payload is not None:
            self._write(self._pack(MSG_ARM_CMD, self.last_arm_payload))

    def _publish_estop(self, value: bool):
        self._estop_echo = [e for e in self._estop_echo if time.monotonic() - e[1] < ESTOP_ECHO_EXPIRE_S]
        self._estop_echo.append((bool(value), time.monotonic()))
        self.bus_estop = bool(value)
        self.estop_pub.publish(Bool(data=bool(value)))

    def _on_mega_estop(self, latched: bool):
        """Hardware source (Mega frame 0x01). Rising edge -> /estop True. Falling edge -> /estop False unless a software True holds."""
        prev, self.hw_estop = self.hw_estop, latched
        if latched and not prev:
            self.get_logger().warn('Mega reports E-STOP latched (hardware pin or software): publishing /estop True')
            if self.bus_estop is not True:
                self._publish_estop(True)
        elif prev and not latched:
            self.get_logger().info('Mega reports E-stop clear')
            if self.bus_estop is True and self.estop_state is not True:
                self._publish_estop(False)

    def estop_callback(self, msg: Bool):
        new = bool(msg.data)
        now = time.monotonic()
        for i, (val, t) in enumerate(self._estop_echo):
            if now - t < ESTOP_ECHO_EXPIRE_S and val == new:
                del self._estop_echo[:i + 1]
                return                       # our own message (hardware source) coming back: not a software command
        self.bus_estop = new
        prev = self.estop_state
        self.estop_state = new
        if new:
            self.estop_clear_left = 0
            if prev is not True:
                self._write_estop(1)
        elif prev is True or self.hw_estop:
            # True->False edge, or a False while the Mega still reports a latch (the operator releases the pin, then clears): send the
            # clear. The Mega applies it only when its pin reads healthy. A bare False with nothing latched sends nothing.
            self._write_estop(0)
            self.estop_clear_left = ESTOP_CLEAR_FRAMES - 1
        if not new and self.hw_estop:
            self._publish_estop(True)        # latched if either source is latched: a software False cannot lift the hardware latch

    def _write_estop(self, value: int):
        self._write(self._pack(MSG_ESTOP_SW, bytes([value])))

    def _send_estop(self):
        """Re-send 0x12 = 1 at 2 Hz while /estop is True. Never re-sends 0 (an explicit operator clear is required)."""
        if self.estop_state is True:
            self._write_estop(1)
        if self.hw_estop:
            self._publish_estop(True)        # late joiners (volatile topic) learn the latch within 0.5 s

    def _send_estop_clear_repeat(self):
        if self.estop_clear_left > 0 and self.estop_state is False:
            self.estop_clear_left -= 1
            self._write_estop(0)
        else:
            self.estop_clear_left = 0

    @staticmethod
    def _pack(msg_id: int, payload: bytes) -> bytes:
        return bytes([START_BYTE, msg_id, len(payload)]) + payload + bytes([compute_checksum(msg_id, len(payload), payload)])

    def read_serial(self):
        """Read pending bytes of the Mega link and dispatch every complete frame; never raises."""
        if self.ser_flow is not None:
            self._read_flow_port()
        ser = self.ser_main
        if ser is None or not self._main_ready(ser):
            return
        try:
            if not (ser.is_open and ser.in_waiting):
                return
            self.main_rx_buffer.extend(ser.read(ser.in_waiting))
        except (SerialException, OSError) as e:
            self._link_failed(e)
            return
        for msg_id, length, payload in self._drain_frames(self.main_rx_buffer):
            self._dispatch(msg_id, length, payload)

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
        d = decode_arm_feedback(payload, self.grip_open_us, self.grip_close_us)
        if d is None:
            return
        arm_fb = ArmFeedback()
        arm_fb.joint_positions = [float(v) for v in d['joint_positions']]
        arm_fb.gripper_state = d['gripper_state']
        arm_fb.grip_current = d['grip_current']
        for k in ('estimate_valid', 'gripper_position', 'moving', 'frozen', 'grip_contact', 'grip_held', 'current_valid',
                  'queue_pending', 'waypoints_reached', 'mega_ms'):
            setattr(arm_fb, k, d[k])
        self.arm_fb_pub.publish(arm_fb)

    def _handle_encoder(self, payload: bytes):
        ticks = struct.unpack('<6i', payload[0:24])
        seq, estop = struct.unpack('<IB', payload[24:29])
        enc_msg = EncoderState()
        enc_msg.ticks = list(ticks)
        enc_msg.seq = seq
        enc_msg.estop = bool(estop)
        self.enc_pub.publish(enc_msg)
        self._on_mega_estop(bool(estop))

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
        if sample is not None:
            self._publish_flow_sample(sample)

    def _publish_flow_sample(self, sample: FlowSample):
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

    def _handle_ultrasonic(self, payload: bytes):
        if not self.us_pubs:
            return
        ranges_mm = struct.unpack('<5H', payload)
        stamp = self.get_clock().now().to_msg()
        for name, pub, mm in zip(ULTRASONIC_NAMES, self.us_pubs, ranges_mm):
            msg = Range()
            msg.header.stamp = stamp
            msg.header.frame_id = f'ultrasonic_{name}_link'
            msg.radiation_type = Range.ULTRASOUND
            msg.field_of_view = self.us_fov
            msg.min_range = self.us_min_range
            msg.max_range = self.us_max_range
            msg.range = (mm / 1000.0) if mm > 0 else float('inf')
            pub.publish(msg)

    def _dispatch(self, msg_id: int, length: int, payload: bytes):
        """Route one valid frame by MSG_ID and exact length. Unknown ids / lengths are dropped."""
        if msg_id == 0x01 and length == 29:
            self._handle_encoder(payload)
        elif msg_id == 0x02 and length in ARM_FB_LENGTHS:       # 21 B = old firmware, 34 B = v2 (estimate, flags, timestamp)
            if self.arm_enabled:
                self._handle_arm_feedback(payload)
        elif msg_id == 0x03 and length == 4:
            volts, = struct.unpack('<f', payload)
            self.battery_pub.publish(Float32(data=float(volts)))
        elif msg_id == MSG_FLOW and length == FLOW_PAYLOAD_LEN and self.vo_pub is not None and not self.flow_port:   # flow_port set = the Pi UART is the source
            self._handle_flow(payload)
        elif msg_id == 0x05 and length == 10:
            self._handle_ultrasonic(payload)
        elif msg_id == 0x20 and length == 40 and self.imu_pub is not None:
            self._handle_imu(payload)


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
