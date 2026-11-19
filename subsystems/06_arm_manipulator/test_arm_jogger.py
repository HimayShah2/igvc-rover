#!/usr/bin/env python3
"""
Subsystem 06: Interactive Arm Joint Jogger.
Allows commanding individual servo angles and pre-defined postures via /arm_cmd.
"""

import sys
import time
import rclpy
from rclpy.node import Node
from igvc_msgs.msg import ArmCommand, ArmFeedback

class ArmJogger(Node):
    def __init__(self):
        super().__init__('arm_jogger')
        self.cmd_pub = self.create_publisher(ArmCommand, '/arm_cmd', 10)
        self.fb_sub = self.create_subscription(ArmFeedback, '/arm_feedback', self.feedback_cb, 10)
        self.latest_feedback = None
        self.get_logger().info('Arm Jogger Initialized.')

    def feedback_cb(self, msg: ArmFeedback):
        self.latest_feedback = msg

    def send_posture(self, name: str, joints: list, grip_closed: bool):
        print(f"\n--- Moving Arm to: {name} ---")
        print(f"  Target Joints (rad): [W={joints[0]:.2f}, S={joints[1]:.2f}, E={joints[2]:.2f}, W={joints[3]:.2f}]")
        print(f"  Gripper: {'CLOSED' if grip_closed else 'OPEN'}")

        cmd = ArmCommand()
        cmd.joint_angles = [float(j) for j in joints]
        cmd.gripper_closed = bool(grip_closed)

        for _ in range(5):
            self.cmd_pub.publish(cmd)
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.05)

        time.sleep(1.0)
        if self.latest_feedback:
            print("  ✅ Feedback Received:")
            print(f"     Actual Joints: {list(self.latest_feedback.joint_angles)}")
            print(f"     Grip Current:  {self.latest_feedback.gripper_current:.2f} A")
        else:
            print("  ℹ️  Command published. (No live ESP32 feedback on bench).")

def main():
    rclpy.init()
    node = ArmJogger()
    try:
        print("=" * 60)
        print(" 🦾 SUBSYSTEM 06: ARM MANIPULATOR JOGGER")
        print("=" * 60)
        # Test 1: Home Posture (Stowed)
        node.send_posture("POSTURE_HOME (Stowed)", [0.0, 1.20, -1.30, 0.10], grip_closed=False)
        time.sleep(1.5)

        # Test 2: Ready Posture (Extended forward)
        node.send_posture("POSTURE_READY (Forward Reach)", [0.0, 0.50, -0.80, 0.30], grip_closed=False)
        time.sleep(1.5)

        # Test 3: Close Gripper
        node.send_posture("CLOSE GRIPPER", [0.0, 0.50, -0.80, 0.30], grip_closed=True)
        time.sleep(1.5)

        # Test 4: Return Home
        node.send_posture("RETURN TO HOME", [0.0, 1.20, -1.30, 0.10], grip_closed=False)
        print("\n✅ Arm motion cycle completed successfully.")
    except KeyboardInterrupt:
        print("\nJogging stopped by user.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
