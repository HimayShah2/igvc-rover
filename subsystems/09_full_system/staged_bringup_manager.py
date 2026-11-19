#!/usr/bin/env python3
"""
Subsystem 09: Staged Bringup Manager.
Interactive CLI tool to commission each subsystem step-by-step in isolation.
"""

import os
import sys
import subprocess

PARTS = [
    ("Part 01: Power Bus & Serial Ports", "python3 subsystems/01_power_and_serial/check_serial_ports.py"),
    ("Part 02: Motor Encoders & Watchdog", "python3 subsystems/02_motor_drive/test_estop_watchdog.py"),
    ("Part 03: BNO085 IMU Stream & Drift", "python3 subsystems/03_imu_bno085/test_imu_stream.py"),
    ("Part 04: RPLiDAR 2D Obstacle Scan", "python3 subsystems/04_lidar_rplidar/test_lidar_ranges.py"),
    ("Part 05: Camera Vision & QR Detector", "python3 subsystems/05_camera_vision/test_camera_stream.py"),
    ("Part 06: Robotic Arm & Gripper Jogger", "python3 subsystems/06_arm_manipulator/test_arm_jogger.py"),
    ("Part 07: Localization & 5m Odometry", "python3 subsystems/07_localization_fusion/test_odometry_tape.py"),
    ("Part 08: APF Force Field Planner", "python3 subsystems/08_navigation_planning/test_apf_forces.py"),
    ("Part 09: Full System Health Audit", "python3 subsystems/09_full_system/system_health_audit.py")
]

def print_menu():
    print("\n" + "=" * 65)
    print(" 🚀 IGVC ROVER: STAGED SUBSYSTEM BRINGUP MANAGER")
    print("=" * 65)
    print(" Select a subsystem to bring up and test independently:")
    for idx, (name, _) in enumerate(PARTS, 1):
        print(f"  [{idx}] {name}")
    print("  [A] Run All Diagnostic Audits in Sequence")
    print("  [Q] Quit")
    print("=" * 65)

def run_cmd(cmd: str):
    print(f"\n>>> Executing: {cmd}\n")
    try:
        subprocess.run(cmd, shell=True, check=False)
    except Exception as e:
        print(f"Execution error: {e}")

def main():
    while True:
        print_menu()
        choice = input("Enter choice (1-9, A, Q): ").strip().upper()
        if choice == 'Q':
            print("Exiting Bringup Manager.")
            break
        elif choice == 'A':
            print("\n>>> RUNNING FULL SEQUENCE OF SUBSYSTEM CHECKS <<<\n")
            for name, cmd in PARTS:
                print(f"\n--- Checking: {name} ---")
                run_cmd(cmd)
        elif choice.isdigit() and 1 <= int(choice) <= len(PARTS):
            idx = int(choice) - 1
            run_cmd(PARTS[idx][1])
        else:
            print("Invalid selection. Try again.")

if __name__ == '__main__':
    main()
