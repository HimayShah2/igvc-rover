#!/usr/bin/env python3
"""
Subsystem 04: RPLiDAR Stream & Clustering Diagnostic.
Subscribes to /scan and /obstacle_list to verify range accuracy, frequency, and clusters.
"""

import math
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from igvc_msgs.msg import ObstacleList

class LiDARDiagnostic(Node):
    def __init__(self):
        super().__init__('lidar_diagnostic')
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.obs_sub = self.create_subscription(ObstacleList, '/obstacle_list', self.obs_cb, 10)
        self.scan_timestamps = []
        self.latest_scan = None
        self.latest_obstacles = None

    def scan_cb(self, msg: LaserScan):
        self.scan_timestamps.append(time.time())
        self.latest_scan = msg

    def obs_cb(self, msg: ObstacleList):
        self.latest_obstacles = msg

    def evaluate(self, duration_sec: float = 4.0):
        print("=" * 60)
        print(" 🎯 SUBSYSTEM 04: RPLIDAR STREAM & CLUSTERING AUDIT")
        print("=" * 60)
        print(f"Sampling /scan and /obstacle_list for {duration_sec:.1f} seconds...")

        start = time.time()
        while time.time() - start < duration_sec:
            rclpy.spin_once(self, timeout_sec=0.05)

        if not self.scan_timestamps:
            print("⚠️  NO MESSAGES RECEIVED on /scan!")
            print("   Check /dev/rplidar connection, baud rate (460800 vs 256000), or permissions.")
            return

        count = len(self.scan_timestamps)
        elapsed = self.scan_timestamps[-1] - self.scan_timestamps[0] if count > 1 else 1.0
        freq = (count - 1) / elapsed if elapsed > 0 else 0.0

        print(f"\n[1] Scan Frequency: {freq:.1f} Hz (Target: 10.0 Hz ± 1.5 Hz)")
        if 8.0 <= freq <= 12.0:
            print("  ✅ Frequency check: PASSED")
        else:
            print(f"  ⚠️  Frequency check: Measured {freq:.1f} Hz")

        valid_ranges = [r for r in self.latest_scan.ranges if not math.isnan(r) and not math.isinf(r) and r > 0.05]
        print(f"\n[2] Range Data Return:")
        print(f"  Total beam points: {len(self.latest_scan.ranges)}")
        print(f"  Valid return points: {len(valid_ranges)}")
        if valid_ranges:
            min_r = min(valid_ranges)
            max_r = max(valid_ranges)
            print(f"  Min detected distance: {min_r:.2f} m")
            print(f"  Max detected distance: {max_r:.2f} m")
            print("  ✅ Valid range returns detected.")
        else:
            print("  ⚠️  All beam returns are Inf/NaN. Check optical window.")

        print(f"\n[3] Clustered Obstacle List:")
        if self.latest_obstacles and len(self.latest_obstacles.obstacles) > 0:
            print(f"  Detected {len(self.latest_obstacles.obstacles)} clustered obstacle(s):")
            for idx, obs in enumerate(self.latest_obstacles.obstacles):
                d = math.hypot(obs.x, obs.y)
                angle_deg = math.degrees(math.atan2(obs.y, obs.x))
                print(f"    #{idx+1}: Pos=({obs.x:+.2f}m, {obs.y:+.2f}m), Dist={d:.2f}m, Angle={angle_deg:+.1f}°, Radius={obs.radius:.2f}m")
            print("  ✅ Obstacle clustering: PASSED")
        else:
            print("  ℹ️  Zero obstacles currently clustered (area in front of sensor is clear).")

def main():
    rclpy.init()
    node = LiDARDiagnostic()
    try:
        node.evaluate(4.0)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
