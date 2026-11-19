#!/usr/bin/env python3
"""
Subsystem 03: BNO085 IMU Stream & Drift Verification Tool.
Subscribes to /imu/data, calculates publication frequency, Euler angles,
quaternion normalization, and stationary yaw drift over time.
"""

import math
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

def quat_to_euler(w, x, y, z):
    # Roll (x-axis rotation)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    # Pitch (y-axis rotation)
    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    # Yaw (z-axis rotation)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)

class IMUDiagnostic(Node):
    def __init__(self):
        super().__init__('imu_diagnostic')
        self.sub = self.create_subscription(Imu, '/imu/data', self.callback, 10)
        self.timestamps = []
        self.yaws = []
        self.latest_msg = None

    def callback(self, msg: Imu):
        now = time.time()
        self.latest_msg = msg
        self.timestamps.append(now)
        w, x, y, z = msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z
        _, _, yaw = quat_to_euler(w, x, y, z)
        self.yaws.append((now, yaw))

    def evaluate(self, duration_sec: float = 5.0):
        print("=" * 60)
        print(" 🧭 SUBSYSTEM 03: BNO085 IMU STREAM AUDIT")
        print("=" * 60)
        print(f"Sampling /imu/data for {duration_sec:.1f} seconds...")

        start = time.time()
        while time.time() - start < duration_sec:
            rclpy.spin_once(self, timeout_sec=0.05)

        if not self.timestamps:
            print("⚠️  NO IMU MESSAGES RECEIVED on /imu/data!")
            print("   Check physical wiring, I2C pull-ups, or run launch with imu_source:=serial.")
            return

        count = len(self.timestamps)
        elapsed = self.timestamps[-1] - self.timestamps[0] if count > 1 else 1.0
        freq = (count - 1) / elapsed if elapsed > 0 else 0.0

        w = self.latest_msg.orientation.w
        x = self.latest_msg.orientation.x
        y = self.latest_msg.orientation.y
        z = self.latest_msg.orientation.z
        norm = math.sqrt(w*w + x*x + y*y + z*z)
        r, p, yaw = quat_to_euler(w, x, y, z)

        print(f"\n[1] Message Frequency: {freq:.1f} Hz (Target: 100 Hz ± 10%)")
        if 85.0 <= freq <= 115.0:
            print("  ✅ Rate check: PASSED")
        else:
            print(f"  ⚠️  Rate check: WARNING (measured {freq:.1f} Hz)")

        print(f"\n[2] Quaternion Normalization: ||q|| = {norm:.6f}")
        if abs(norm - 1.0) < 0.005:
            print("  ✅ Normalization: PASSED")
        else:
            print(f"  ❌ Normalization: FAILED (error = {abs(norm - 1.0):.6f})")

        print(f"\n[3] Current Orientation (Euler degrees):")
        print(f"  Roll:  {r:+6.2f}°")
        print(f"  Pitch: {p:+6.2f}°")
        print(f"  Yaw:   {yaw:+6.2f}° (Heading Authority)")

        if len(self.yaws) > 10:
            initial_yaw = self.yaws[0][1]
            final_yaw = self.yaws[-1][1]
            drift_deg = abs(final_yaw - initial_yaw)
            drift_rate_per_min = (drift_deg / elapsed) * 60.0
            print(f"\n[4] Stationary Yaw Drift Rate: {drift_rate_per_min:.3f}°/min (Limit: < 0.5°/min)")
            if drift_rate_per_min < 0.5:
                print("  ✅ Drift rate: EXCELLENT")
            else:
                print("  ⚠️  Drift rate: ELEVATED (Perform figure-8 calibration or check motor vibration)")

def main():
    rclpy.init()
    node = IMUDiagnostic()
    try:
        node.evaluate(5.0)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
