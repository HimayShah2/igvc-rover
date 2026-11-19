#!/usr/bin/env python3
"""
Subsystem 05: Camera Stream and Detection Diagnostic.
Monitors /camera/image_raw, /camera/image_annotated, and /qr_detection.
"""

import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from igvc_msgs.msg import QRDetection

class CameraDiagnostic(Node):
    def __init__(self):
        super().__init__('camera_diagnostic')
        self.img_sub = self.create_subscription(Image, '/camera/image_raw', self.img_cb, 10)
        self.annotated_sub = self.create_subscription(Image, '/camera/image_annotated', self.annotated_cb, 10)
        self.qr_sub = self.create_subscription(QRDetection, '/qr_detection', self.qr_cb, 10)
        
        self.raw_timestamps = []
        self.annotated_timestamps = []
        self.latest_raw = None
        self.latest_qr = None

    def img_cb(self, msg: Image):
        self.raw_timestamps.append(time.time())
        self.latest_raw = msg

    def annotated_cb(self, msg: Image):
        self.annotated_timestamps.append(time.time())

    def qr_cb(self, msg: QRDetection):
        self.latest_qr = msg

    def evaluate(self, duration_sec: float = 4.0):
        print("=" * 60)
        print(" 📷 SUBSYSTEM 05: CAMERA VISION STREAM AUDIT")
        print("=" * 60)
        print(f"Sampling video topics for {duration_sec:.1f} seconds...")

        start = time.time()
        while time.time() - start < duration_sec:
            rclpy.spin_once(self, timeout_sec=0.05)

        if not self.raw_timestamps:
            print("⚠️  NO RAW FRAMES on /camera/image_raw.")
            print("   Ensure camera hardware is connected or simulation camera plugin is running.")
            return

        count = len(self.raw_timestamps)
        elapsed = self.raw_timestamps[-1] - self.raw_timestamps[0] if count > 1 else 1.0
        fps = (count - 1) / elapsed if elapsed > 0 else 0.0

        print(f"\n[1] Raw Stream Rate: {fps:.1f} FPS (Target: 15–30 FPS)")
        print(f"  Frame resolution: {self.latest_raw.width}x{self.latest_raw.height}, encoding: {self.latest_raw.encoding}")
        if fps >= 12.0:
            print("  ✅ Stream rate: PASSED")
        else:
            print(f"  ⚠️  Stream rate: LOW ({fps:.1f} FPS)")

        ann_count = len(self.annotated_timestamps)
        ann_fps = (ann_count - 1) / elapsed if elapsed > 0 and ann_count > 1 else 0.0
        print(f"\n[2] Annotated Stream Rate: {ann_fps:.1f} FPS")
        if ann_fps >= 10.0:
            print("  ✅ Pipeline throughput: PASSED")
        else:
            print("  ℹ️  Annotated stream is processing or idle.")

        print("\n[3] QR Code Detector Status:")
        if self.latest_qr:
            print(f"  ✅ Active QR Detected: Text='{self.latest_qr.qr_text}', Checkpoint #{self.latest_qr.checkpoint_id}")
            print(f"     Ground Truth Position: ({self.latest_qr.tag_x:.2f}m, {self.latest_qr.tag_y:.2f}m)")
        else:
            print("  ℹ️  No QR code in current view (place a QR code in front of lens to verify).")

def main():
    rclpy.init()
    node = CameraDiagnostic()
    try:
        node.evaluate(4.0)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
