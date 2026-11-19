import struct
import serial
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from igvc_msgs.msg import EncoderState, ArmCommand, ArmFeedback

START_BYTE = 0xAA


def compute_checksum(msg_id: int, length: int, payload: bytes) -> int:
    cs = msg_id ^ length
    for b in payload:
        cs ^= b
    return cs & 0xFF


class SerialBridgeNode(Node):
    """
    Bidirectional USB-Serial bridge connecting RPi 5 to ESP32:
    - Transmits /cmd_vel as Message 0x10 (v, omega) at 10-20 Hz
    - Transmits /arm_cmd as Message 0x11 (joint targets + gripper)
    - Receives Message 0x01 from ESP32 -> publishes /encoder_state (50 Hz)
    - Receives Message 0x02 from ESP32 -> publishes /arm_feedback (10 Hz)
    - Receives Message 0x20 from IMU Bridge -> publishes /imu/data (100 Hz)
    """

    def __init__(self):
        super().__init__('serial_bridge_node')

        self.declare_parameter('motor_port', '/dev/ttyESP32_MOTOR')
        self.declare_parameter('imu_port', '/dev/ttyESP32_IMU')
        self.declare_parameter('baud_rate', 115200)

        motor_port = self.get_parameter('motor_port').value
        imu_port = self.get_parameter('imu_port').value
        baud = self.get_parameter('baud_rate').value

        self.ser_motor = None
        self.ser_imu = None

        try:
            self.ser_motor = serial.Serial(motor_port, baud, timeout=0.01)
            self.get_logger().info(f'Connected to Motor ESP32 on {motor_port}')
        except Exception as e:
            self.get_logger().warn(f'Could not open motor port {motor_port}: {e}')

        try:
            self.ser_imu = serial.Serial(imu_port, baud, timeout=0.01)
            self.get_logger().info(f'Connected to IMU ESP32 on {imu_port}')
        except Exception as e:
            self.get_logger().warn(f'Could not open IMU port {imu_port}: {e}')

        # Publishers
        self.enc_pub = self.create_publisher(EncoderState, '/encoder_state', 10)
        self.arm_fb_pub = self.create_publisher(ArmFeedback, '/arm_feedback', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', qos_profile_sensor_data)

        # Subscribers
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.arm_sub = self.create_subscription(ArmCommand, '/arm_cmd', self.arm_cmd_callback, 10)

        # Receive Poll Timer (100 Hz)
        self.poll_timer = self.create_timer(0.01, self.read_serial)

        self.motor_rx_buffer = bytearray()
        self.imu_rx_buffer = bytearray()

    def cmd_vel_callback(self, msg: Twist):
        if self.ser_motor and self.ser_motor.is_open:
            payload = struct.pack('<ff', float(msg.linear.x), float(msg.angular.z))
            msg_id = 0x10
            length = len(payload)
            cs = compute_checksum(msg_id, length, payload)
            packet = bytes([START_BYTE, msg_id, length]) + payload + bytes([cs])
            self.ser_motor.write(packet)

    def arm_cmd_callback(self, msg: ArmCommand):
        if self.ser_motor and self.ser_motor.is_open:
            payload = struct.pack('<ffffB', msg.joint_angles[0], msg.joint_angles[1],
                                  msg.joint_angles[2], msg.joint_angles[3],
                                  1 if msg.gripper_close else 0)
            msg_id = 0x11
            length = len(payload)
            cs = compute_checksum(msg_id, length, payload)
            packet = bytes([START_BYTE, msg_id, length]) + payload + bytes([cs])
            self.ser_motor.write(packet)

    def read_serial(self):
        # Poll Motor Serial
        if self.ser_motor and self.ser_motor.is_open:
            while self.ser_motor.in_waiting:
                self.motor_rx_buffer.append(self.ser_motor.read(1)[0])
                self.process_motor_buffer()

        # Poll IMU Serial
        if self.ser_imu and self.ser_imu.is_open:
            while self.ser_imu.in_waiting:
                self.imu_rx_buffer.append(self.ser_imu.read(1)[0])
                self.process_imu_buffer()

    def process_motor_buffer(self):
        while len(self.motor_rx_buffer) >= 4:
            if self.motor_rx_buffer[0] != START_BYTE:
                self.motor_rx_buffer.pop(0)
                continue

            msg_id = self.motor_rx_buffer[1]
            length = self.motor_rx_buffer[2]
            total_len = 3 + length + 1

            if len(self.motor_rx_buffer) < total_len:
                break

            payload = bytes(self.motor_rx_buffer[3:3 + length])
            cs = self.motor_rx_buffer[3 + length]
            del self.motor_rx_buffer[:total_len]

            if compute_checksum(msg_id, length, payload) != cs:
                continue

            if msg_id == 0x01 and length == 29:
                ticks = struct.unpack('<6i', payload[0:24])
                seq, estop = struct.unpack('<IB', payload[24:29])
                enc_msg = EncoderState()
                enc_msg.ticks = list(ticks)
                enc_msg.seq = seq
                enc_msg.estop = bool(estop)
                self.enc_pub.publish(enc_msg)

            elif msg_id == 0x02 and length == 21:
                joints = struct.unpack('<4f', payload[0:16])
                gripper_state, current = struct.unpack('<Bf', payload[16:21])
                arm_fb = ArmFeedback()
                arm_fb.joint_positions = list(joints)
                arm_fb.gripper_state = bool(gripper_state)
                arm_fb.grip_current = float(current)
                self.arm_fb_pub.publish(arm_fb)

    def process_imu_buffer(self):
        while len(self.imu_rx_buffer) >= 4:
            if self.imu_rx_buffer[0] != START_BYTE:
                self.imu_rx_buffer.pop(0)
                continue

            msg_id = self.imu_rx_buffer[1]
            length = self.imu_rx_buffer[2]
            total_len = 3 + length + 1

            if len(self.imu_rx_buffer) < total_len:
                break

            payload = bytes(self.imu_rx_buffer[3:3 + length])
            cs = self.imu_rx_buffer[3 + length]
            del self.imu_rx_buffer[:total_len]

            if compute_checksum(msg_id, length, payload) != cs:
                continue

            if msg_id == 0x20 and length == 40:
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
