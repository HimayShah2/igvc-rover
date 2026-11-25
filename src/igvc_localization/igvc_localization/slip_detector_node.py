import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from igvc_msgs.msg import EncoderState, SlipRatio


class SlipDetectorNode(Node):
    """
    Detects traction loss on ramps/rough terrain by comparing encoder velocity
    against short-window integrated linear acceleration from BNO085 IMU.
    Formula: s = |v_encoder - v_imu| / (v_encoder + epsilon)
    """

    def __init__(self):
        super().__init__('slip_detector_node')

        self.declare_parameter('slip_threshold', 0.35)
        self.declare_parameter('wheel_radius', 0.10)
        self.declare_parameter('encoder_cpr', 39524)
        self.threshold = self.get_parameter('slip_threshold').value

        self.v_enc = 0.0
        self.v_imu = 0.0
        self.last_imu_time = None

        self.enc_sub = self.create_subscription(EncoderState, '/encoder_state', self.enc_cb, 10)
        self.imu_sub = self.create_subscription(Imu, '/imu/data', self.imu_cb, qos_profile_sensor_data)
        self.slip_pub = self.create_publisher(SlipRatio, '/slip_ratio', 10)

        self.timer = self.create_timer(0.1, self.publish_slip)  # 10 Hz

    def enc_cb(self, msg: EncoderState):
        cpr = self.get_parameter('encoder_cpr').value
        radius = self.get_parameter('wheel_radius').value
        avg_ticks = sum(msg.ticks) / 6.0
        # 50 Hz packet rate -> dt ~ 0.02s
        self.v_enc = abs((avg_ticks * 2.0 * math.pi * radius / cpr) / 0.02)

    def imu_cb(self, msg: Imu):
        now = self.get_clock().now()
        if self.last_imu_time is not None:
            dt = (now - self.last_imu_time).nanoseconds * 1e-9
            if 0.0 < dt < 0.1:
                # Gravity compensation from IMU quaternion pitch so ramps don't bias a_x
                q = msg.orientation
                sinp = 2.0 * (q.w * q.y - q.z * q.x)
                sinp = max(-1.0, min(1.0, sinp))
                a_x = msg.linear_acceleration.x - 9.81 * sinp
                if abs(a_x) > 0.15:  # Noise threshold
                    self.v_imu = max(0.0, self.v_imu * 0.95 + a_x * dt)
        self.last_imu_time = now

    def publish_slip(self):
        eps = 0.1
        ratio = abs(self.v_enc - self.v_imu) / (self.v_enc + eps)
        msg = SlipRatio()
        msg.ratio = float(min(1.0, ratio))
        msg.traction_loss = bool(ratio > self.threshold)
        self.slip_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SlipDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
