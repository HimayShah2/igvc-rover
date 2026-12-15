import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

try:
    import board
    import busio
    from adafruit_bno08x.i2c import BNO08X_I2C
    from adafruit_bno08x import (
        BNO_REPORT_ACCELEROMETER,
        BNO_REPORT_GYROSCOPE,
        BNO_REPORT_ROTATION_VECTOR,
        BNO_REPORT_GAME_ROTATION_VECTOR,
    )
    BNO_HARDWARE_AVAILABLE = True
except Exception:
    BNO_HARDWARE_AVAILABLE = False


class BNO085I2CNode(Node):
    """
    Direct Hardware I2C ROS 2 Driver for BNO085 on Raspberry Pi 5.
    Used only with imu_source:=i2c (the default since 2026-12-15 is bno08x_driver, also on the Pi I2C; the Mega no longer reads the BNO085). Never run on the real rover.
    Connects to physical I2C pins (Pin 3: SDA, Pin 5: SCL).
    Default I2C Address: 0x4A (or 0x4B if DI/ALT pin pulled high).
    Publishes to /imu/data at 100 Hz.
    """

    def __init__(self):
        super().__init__('bno085_i2c_node')

        self.declare_parameter('i2c_address', 0x4A)
        self.declare_parameter('publish_rate', 100.0)
        self.declare_parameter('game_rotation_vector', False)  # owner 2026-12-15: magnetometer in the heading; True = no magnetometer
        self.game_rv = bool(self.get_parameter('game_rotation_vector').value)
        self.declare_parameter('frame_id', 'imu_link')

        self.i2c_addr = self.get_parameter('i2c_address').value
        self.rate = self.get_parameter('publish_rate').value
        self.frame_id = self.get_parameter('frame_id').value

        self.imu_pub = self.create_publisher(Imu, '/imu/data', qos_profile_sensor_data)

        self.bno = None
        self.init_sensor()

        # Timer loop for polling at requested rate (e.g. 100 Hz -> 10ms)
        self.timer = self.create_timer(1.0 / self.rate, self.poll_sensor)
        self.get_logger().info(f'BNO085 I2C Node initialized (Address: 0x{self.i2c_addr:02X}, Rate: {self.rate} Hz)')

    def init_sensor(self):
        if not BNO_HARDWARE_AVAILABLE:
            self.get_logger().warn('CircuitPython BNO08x libraries not available or I2C bus inactive.')
            return

        try:
            i2c = busio.I2C(board.SCL, board.SDA)
            self.bno = BNO08X_I2C(i2c, address=self.i2c_addr)

            # Enable reports at 10ms (100 Hz)
            self.bno.enable_feature(BNO_REPORT_GAME_ROTATION_VECTOR if self.game_rv else BNO_REPORT_ROTATION_VECTOR, 10000)
            self.bno.enable_feature(BNO_REPORT_GYROSCOPE, 10000)
            self.bno.enable_feature(BNO_REPORT_ACCELEROMETER, 10000)
            self.get_logger().info('BNO085 connected via hardware I2C and reports enabled.')
        except Exception as e:
            self.bno = None
            self.get_logger().warn(f'Failed to initialize BNO085 over I2C: {e}. Retrying on loop...')

    def poll_sensor(self):
        if self.bno is None:
            return

        try:
            # Read quaternion (w, i, j, k)
            i, j, k, real = self.bno.game_quaternion if self.game_rv else self.bno.quaternion
            # Read gyro (rad/s)
            gx, gy, gz = self.bno.gyro
            # Read accel (m/s^2)
            ax, ay, az = self.bno.acceleration

            msg = Imu()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id

            msg.orientation.w = float(real)
            msg.orientation.x = float(i)
            msg.orientation.y = float(j)
            msg.orientation.z = float(k)

            msg.angular_velocity.x = float(gx)
            msg.angular_velocity.y = float(gy)
            msg.angular_velocity.z = float(gz)

            msg.linear_acceleration.x = float(ax)
            msg.linear_acceleration.y = float(ay)
            msg.linear_acceleration.z = float(az)

            # Covariances for BNO085 internal sensor fusion
            msg.orientation_covariance[0] = 0.002
            msg.orientation_covariance[4] = 0.002
            msg.orientation_covariance[8] = 0.002

            msg.angular_velocity_covariance[0] = 0.001
            msg.angular_velocity_covariance[4] = 0.001
            msg.angular_velocity_covariance[8] = 0.001

            msg.linear_acceleration_covariance[0] = 0.01
            msg.linear_acceleration_covariance[4] = 0.01
            msg.linear_acceleration_covariance[8] = 0.01

            self.imu_pub.publish(msg)

        except Exception as e:
            self.get_logger().warn(f'I2C read glitch: {e}', throttle_duration_sec=2.0)


def main(args=None):
    rclpy.init(args=args)
    node = BNO085I2CNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
