"""Loopback tests verifying all 5 UART message IDs against firmware struct layouts and SerialBridgeNode routing."""

import struct
import pytest

try:
    import rclpy
    from geometry_msgs.msg import Twist
    from igvc_msgs.msg import ArmCommand
    from igvc_control.serial_bridge_node import SerialBridgeNode, START_BYTE, compute_checksum
    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False


class FakeSerial:
    """In-memory pyserial stand-in recording writes and feeding RX bytes."""

    def __init__(self):
        self.is_open = True
        self.written = bytearray()
        self.rx_queue = bytearray()

    @property
    def in_waiting(self) -> int:
        return len(self.rx_queue)

    def write(self, data: bytes) -> int:
        self.written.extend(data)
        return len(data)

    def read(self, size: int = 1) -> bytes:
        chunk = bytes(self.rx_queue[:size])
        del self.rx_queue[:size]
        return chunk


def _wrap_frame(msg_id: int, payload: bytes) -> bytes:
    cs = compute_checksum(msg_id, len(payload), payload)
    return bytes([START_BYTE, msg_id, len(payload)]) + payload + bytes([cs])


@pytest.mark.skipif(not ROS_AVAILABLE, reason="Requires sourced ROS 2 Jazzy workspace")
def test_serial_bridge_loopback_all_five_message_ids():
    if not rclpy.ok():
        rclpy.init()

    node = SerialBridgeNode()
    ser_motor = FakeSerial()
    ser_arm = FakeSerial()
    ser_imu = FakeSerial()
    node.ser_motor = ser_motor
    node.ser_arm = ser_arm
    node.ser_imu = ser_imu

    enc_msgs, arm_msgs, imu_msgs = [], [], []
    node.enc_pub.publish = enc_msgs.append
    node.arm_fb_pub.publish = arm_msgs.append
    node.imu_pub.publish = imu_msgs.append

    try:
        # 1. 0x10 CmdVel -> ser_motor only (8-byte <2f> firmware layout)
        cmd = Twist()
        cmd.linear.x = 0.55
        cmd.angular.z = -0.30
        node.cmd_vel_callback(cmd)
        assert len(ser_arm.written) == 0
        assert len(ser_imu.written) == 0
        assert ser_motor.written[:3] == bytes([0xAA, 0x10, 8])
        assert struct.unpack('<2f', ser_motor.written[3:11]) == pytest.approx((0.55, -0.30), abs=1e-6)
        assert ser_motor.written[11] == compute_checksum(0x10, 8, ser_motor.written[3:11])

        # 2. 0x11 ArmCmd -> ser_arm only (17-byte <4fB> firmware layout, NOT ser_motor)
        ser_motor.written.clear()
        arm_cmd = ArmCommand()
        arm_cmd.joint_angles = [0.1, 0.8, -1.1, 0.25]
        arm_cmd.gripper_close = True
        node.arm_cmd_callback(arm_cmd)
        assert len(ser_motor.written) == 0
        assert ser_arm.written[:3] == bytes([0xAA, 0x11, 17])
        assert struct.unpack('<4fB', ser_arm.written[3:20]) == pytest.approx((0.1, 0.8, -1.1, 0.25, 1), abs=1e-6)
        assert ser_arm.written[20] == compute_checksum(0x11, 17, ser_arm.written[3:20])

        # 3. 0x01 EncoderState from motor ESP32 (29-byte <6iIB> firmware layout)
        enc_payload = struct.pack('<6iIB', 101, 102, 103, -98, -99, -100, 42, 1)
        assert len(enc_payload) == 29
        ser_motor.rx_queue.extend(_wrap_frame(0x01, enc_payload))

        # 4. 0x02 ArmFeedback from arm ESP32 (21-byte <4fBf> firmware layout)
        arm_payload = struct.pack('<4fBf', 0.0, 1.2, -1.3, 0.1, 1, 1.75)
        assert len(arm_payload) == 21
        ser_arm.rx_queue.extend(_wrap_frame(0x02, arm_payload))

        # 5. 0x20 IMUData from IMU ESP32 (40-byte <10f> firmware layout)
        imu_payload = struct.pack('<10f', 1.0, 0.0, 0.0, 0.0, 0.01, -0.02, 0.35, 0.1, -0.1, 9.81)
        assert len(imu_payload) == 40
        ser_imu.rx_queue.extend(_wrap_frame(0x20, imu_payload))

        node.read_serial()

        assert len(enc_msgs) == 1
        assert list(enc_msgs[0].ticks) == [101, 102, 103, -98, -99, -100]
        assert enc_msgs[0].seq == 42
        assert enc_msgs[0].estop is True

        assert len(arm_msgs) == 1
        assert list(arm_msgs[0].joint_positions) == pytest.approx([0.0, 1.2, -1.3, 0.1], abs=1e-6)
        assert arm_msgs[0].gripper_state is True
        assert arm_msgs[0].grip_current == pytest.approx(1.75, abs=1e-6)

        assert len(imu_msgs) == 1
        assert imu_msgs[0].orientation.w == pytest.approx(1.0, abs=1e-6)
        assert imu_msgs[0].angular_velocity.z == pytest.approx(0.35, abs=1e-6)
        assert imu_msgs[0].linear_acceleration.z == pytest.approx(9.81, abs=1e-6)
    finally:
        node.destroy_node()
