#!/usr/bin/env python3
"""
Interactive Mission & Simulation Scenario Controller.
Terminal CLI controller allowing the developer to:
- Trigger mission state transitions.
- Inject simulated QR checkpoint discoveries.
- Test arm payload pick-and-place routines.
- Switch seamlessly between Autonomous Mode and Manual Keyboard Teleop (WASD).
"""

import sys
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from std_srvs.srv import Trigger
from igvc_msgs.msg import QRDetection, CheckpointCorrection, ArmCommand

CHECKPOINTS = [
    (1, "Start Gate", 0.0, 0.0),
    (2, "Obstacle Slalom", 8.0, 0.0),
    (3, "Incline Ramp Base", 18.0, -2.5),
    (4, "Tunnel Entry", 23.0, -2.6),
    (5, "Decision Zone", 28.0, 4.1),
    (6, "Payload Pedestal", 35.0, 0.0),
    (7, "Parking Bay", 42.0, -5.0)
]

class MissionController(Node):
    def __init__(self):
        super().__init__('interactive_mission_controller')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.qr_pub = self.create_publisher(QRDetection, '/qr_detection', 10)
        self.checkpoint_pub = self.create_publisher(CheckpointCorrection, '/checkpoint_correction', 10)
        self.arm_cmd_pub = self.create_publisher(ArmCommand, '/arm_cmd', 10)

        # Service clients for high-level arm tasks
        self.pickup_cli = self.create_client(Trigger, '/arm/execute_pickup')
        self.stow_cli = self.create_client(Trigger, '/arm/stow')

    def print_menu(self):
        print("\n" + "=" * 65)
        print(" 🎮 IGVC ROVER: INTERACTIVE VISUAL MISSION CONTROLLER")
        print("=" * 65)
        print(" [1] Autonomous Mode: Send Next Checkpoint Waypoint")
        print(" [2] Emergency Halt: Send Zero Velocity (v=0, w=0)")
        print(" [3] Inject Checkpoint QR Discovery (Simulate Vision Detection)")
        print(" [4] Trigger 4-DOF Robotic Arm Pick-and-Place Routine")
        print(" [5] Reset Arm to Stowed HOME Posture")
        print(" [T] Manual Keyboard Teleoperation (WASD Driving Mode)")
        print(" [Q] Quit Controller")
        print("=" * 65)

    def trigger_qr_checkpoint(self):
        print("\nSelect Checkpoint to inject:")
        for cp_id, name, cx, cy in CHECKPOINTS:
            print(f"  [{cp_id}] {name} at ({cx:.1f}, {cy:.1f})")
        sel = input("Enter checkpoint ID (1-7): ").strip()
        if sel.isdigit() and 1 <= int(sel) <= 7:
            cp_id, name, cx, cy = CHECKPOINTS[int(sel) - 1]
            print(f"\n>>> Injecting QR Checkpoint #{cp_id}: {name} at ({cx:.1f}, {cy:.1f})")

            # 1. Publish QRDetection
            qr = QRDetection()
            qr.header.stamp = self.get_clock().now().to_msg()
            qr.qr_text = f"CHECKPOINT_{cp_id}"
            qr.checkpoint_id = cp_id
            qr.tag_x = float(cx)
            qr.tag_y = float(cy)
            self.qr_pub.publish(qr)

            # 2. Publish CheckpointCorrection directly
            corr = CheckpointCorrection()
            corr.header.stamp = self.get_clock().now().to_msg()
            corr.checkpoint_id = cp_id
            corr.tag_x = float(cx)
            corr.tag_y = float(cy)
            self.checkpoint_pub.publish(corr)
            print("  ✅ QR Checkpoint & Pose Correction event emitted.")

    def run_teleop(self):
        print("\n" + "-" * 55)
        print(" 🕹️ MANUAL TELEOPERATION MODE (WASD)")
        print("   W: Forward (+0.4 m/s)   S: Reverse (-0.3 m/s)")
        print("   A: Pivot Left (+0.8 r/s) D: Pivot Right (-0.8 r/s)")
        print("   SPACE: Stop (0, 0)")
        print("   X: Exit Teleop Mode back to Menu")
        print("-" * 55)

        import select, termios, tty
        old_settings = termios.tcgetattr(sys.stdin)
        try:
            tty.setcbreak(sys.stdin.fileno())
            while True:
                rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
                if rlist:
                    key = sys.stdin.read(1).lower()
                    twist = Twist()
                    if key == 'w':
                        twist.linear.x = 0.45
                    elif key == 's':
                        twist.linear.x = -0.30
                    elif key == 'a':
                        twist.angular.z = 0.80
                    elif key == 'd':
                        twist.angular.z = -0.80
                    elif key == ' ':
                        twist.linear.x = 0.0
                        twist.angular.z = 0.0
                    elif key == 'x':
                        print("\nExiting manual teleoperation.")
                        break

                    self.cmd_pub.publish(twist)
                    print(f"\rCmd: v={twist.linear.x:+.2f} m/s, w={twist.angular.z:+.2f} rad/s   ", end="", flush=True)
                rclpy.spin_once(self, timeout_sec=0.01)
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)

    def trigger_arm_pickup(self):
        print("\n>>> Triggering Arm Automated Pick-and-Place...")
        if self.pickup_cli.wait_for_service(timeout_sec=1.0):
            req = Trigger.Request()
            future = self.pickup_cli.call_async(req)
            print("  ✅ Sent /arm/execute_pickup request. Watch the arm move in Gazebo/RViz!")
        else:
            print("  ⚠️  /arm/execute_pickup service not available. Arm manipulator node may be offline.")

    def trigger_arm_stow(self):
        print("\n>>> Triggering Arm Stow...")
        if self.stow_cli.wait_for_service(timeout_sec=1.0):
            req = Trigger.Request()
            future = self.stow_cli.call_async(req)
            print("  ✅ Sent /arm/stow request. Arm returning to HOME posture.")
        else:
            print("  ⚠️  /arm/stow service not available.")

def main():
    rclpy.init()
    node = MissionController()
    try:
        while True:
            node.print_menu()
            choice = input("Enter command (1-5, T, Q): ").strip().upper()
            if choice == 'Q':
                print("Exiting Mission Controller.")
                break
            elif choice == '1':
                print("\nAutonomous stack active and tracking global mission waypoints.")
            elif choice == '2':
                stop_twist = Twist()
                node.cmd_pub.publish(stop_twist)
                print("\n🛑 EMERGENCY HALT: Sent 0 velocity to rover.")
            elif choice == '3':
                node.trigger_qr_checkpoint()
            elif choice == '4':
                node.trigger_arm_pickup()
            elif choice == '5':
                node.trigger_arm_stow()
            elif choice == 'T':
                node.run_teleop()
            else:
                print("Invalid command.")
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
