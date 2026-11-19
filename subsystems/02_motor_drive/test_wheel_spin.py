#!/usr/bin/env python3
"""
Subsystem 02: Wheel Spin and Encoder Direction Diagnostic.
Publishes step /cmd_vel commands and validates encoder tick feedback.
"""

import sys
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from igvc_msgs.msg import EncoderState

class MotorSpinDiagnostic(Node):
    def __init__(self):
        super().__init__('motor_spin_diagnostic')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.enc_sub = self.create_subscription(EncoderState, '/encoder_state', self.encoder_callback, 10)
        self.latest_encoder = None
        self.get_logger().info('Motor Spin Diagnostic Node Initialized.')

    def encoder_callback(self, msg: EncoderState):
        self.latest_encoder = msg

    def run_spin_test(self, test_name: str, linear_x: float, angular_z: float, duration_sec: float = 2.0):
        print(f"\n--- Testing: {test_name} (v={linear_x:.2f} m/s, w={angular_z:.2f} rad/s) ---")
        twist = Twist()
        twist.linear.x = float(linear_x)
        twist.angular.z = float(angular_z)

        start_time = time.time()
        start_ticks_l = self.latest_encoder.left_ticks if self.latest_encoder else 0
        start_ticks_r = self.latest_encoder.right_ticks if self.latest_encoder else 0

        rate = self.create_rate(20)  # 20 Hz
        while (time.time() - start_time) < duration_sec:
            self.cmd_pub.publish(twist)
            rclpy.spin_once(self, timeout_sec=0.05)

        # Stop command
        stop_twist = Twist()
        for _ in range(5):
            self.cmd_pub.publish(stop_twist)
            rclpy.spin_once(self, timeout_sec=0.05)

        end_ticks_l = self.latest_encoder.left_ticks if self.latest_encoder else 0
        end_ticks_r = self.latest_encoder.right_ticks if self.latest_encoder else 0

        delta_l = end_ticks_l - start_ticks_l
        delta_r = end_ticks_r - start_ticks_r
        print(f"  Delta Left Ticks:  {delta_l:+d}")
        print(f"  Delta Right Ticks: {delta_r:+d}")

        if linear_x > 0:
            if delta_l > 0 and delta_r > 0:
                print("  ✅ DIRECTION CORRECT: Both left and right ticks accumulated positively.")
            elif self.latest_encoder is None:
                print("  ⚠️  NO ENCODER FEEDBACK RECEIVED (check serial connection or hardware power).")
            else:
                print("  ❌ POLARITY ERROR: Check encoder phase A/B or motor driver RPWM/LPWM wiring.")

def main():
    rclpy.init()
    node = MotorSpinDiagnostic()
    try:
        print("Waiting 1.0s for encoder feedback...")
        time.sleep(1.0)
        rclpy.spin_once(node, timeout_sec=0.5)

        node.run_spin_test("Gentle Forward Step", linear_x=0.2, angular_z=0.0, duration_sec=1.5)
        node.run_spin_test("Pivot In Place Left", linear_x=0.0, angular_z=0.5, duration_sec=1.5)
        node.run_spin_test("Pivot In Place Right", linear_x=0.0, angular_z=-0.5, duration_sec=1.5)
    except KeyboardInterrupt:
        print("\nTest cancelled by user.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
