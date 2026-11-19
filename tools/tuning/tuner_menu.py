#!/usr/bin/env python3
"""
Master Interactive Tuning & Calibration Launcher for IGVC Rover
Robofest Gujarat 6.0 | ROS 2 Jazzy Jalisco
"""

import sys
import os
import subprocess

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

BANNER = r"""
========================================================================
   ____ ______     ______ ____     ____                         
  |_  _/ ___\ \   / / ___|  _ \   |  _ \ _____   _____ _ __ 
    | || |  _\ \ / / |   | |_) |  | |_) / _ \ \ / / _ \ '__|
    | || |_| |\ V /| |___|  _ <   |  _ < (_) \ V /  __/ |   
   |___\____| \_/  \____|_| \_\  |_| \_\___/ \_/ \___|_|   
                     INTERACTIVE TUNING SUITE
========================================================================
"""

MENU = """
Select an Interactive Tuning Tool:

  [1] Motor Velocity PID & Speed Step-Response Tuner
      - Live Kp, Ki, Kd keyboard tuning (+/- increments)
      - Measured speed & 6-wheel encoder deltas (50 Hz)
      - Real-time ASCII velocity response gauge & overshoot diagnostics
      - Save tuned gains to YAML

  [2] 4-DOF Manipulator Arm Jogger & Gripper Calibrator
      - Individual joint keyboard jogger (Waist, Shoulder, Elbow, Wrist)
      - Gripper open / close toggle & stall current monitoring
      - Posture presets (Home, Approach, Grasp)
      - Save custom postures to YAML presets

  [3] Artificial Potential Field (APF) Motion Planner Tuner
      - Live attractive (k_att) & repulsive (k_rep) potential tuning
      - Influence radius (d0) and max linear/angular speeds
      - Nearest obstacle distance telemetry & escape kick test
      - Save parameters directly to rover_params.yaml

  [4] Quick Live System Sensor & Rate Health Check
      - Verify /scan (10 Hz), /imu/data (100 Hz), /pose (50 Hz)

  [q] Quit

Enter choice [1-4, q]: """


def main():
    while True:
        os.system('clear')
        print(BANNER)
        choice = input(MENU).strip().lower()

        if choice == '1':
            target = os.path.join(SCRIPT_DIR, 'interactive_pid_tuner.py')
            subprocess.run([sys.executable, target])
        elif choice == '2':
            target = os.path.join(SCRIPT_DIR, 'interactive_arm_jogger.py')
            subprocess.run([sys.executable, target])
        elif choice == '3':
            target = os.path.join(SCRIPT_DIR, 'interactive_apf_tuner.py')
            subprocess.run([sys.executable, target])
        elif choice == '4':
            print("\nRunning quick topic rate verification...")
            subprocess.run(['ros2', 'topic', 'hz', '/imu/data', '--window', '20'])
        elif choice in ('q', 'exit', 'quit'):
            print("\nExiting tuning suite. Goodbye!")
            break
        else:
            input("\nInvalid choice. Press Enter to continue...")


if __name__ == '__main__':
    main()
