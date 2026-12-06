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

  [1] GUI tuner (recommended): parameters of every node, geometry and mounts,
      live topic monitor, guided real-rover tuning, profiles, E-stop
      - Needs: python3-pyqt5, ROS 2 Jazzy, the same ROS_DOMAIN_ID as the rover
      - Docs: docs/bringup/TUNING_GUI.md

  [2] 4-DOF Manipulator Joint Jogger & Gripper Calibrator
      - Individual joint keyboard jogger (Waist, Shoulder, Elbow, Wrist)
      - Gripper open / close toggle & stall current monitoring
      - Posture presets (Home, Approach, Grasp)
      - Save custom postures to YAML presets

  [3] 4-DOF Cartesian Inverse Kinematics (IK) & Reachability Tuner
      - Jog end-effector contact point in 3D Cartesian space (X, Y, Z, phi)
      - Real-time closed-form kinematics solver (Appendix 5.6)
      - Reachability envelope / singular boundary check
      - Save calibrated payload pickup target

  [4] (removed 2026-12-06: the APF planner is retired; the old tuner is in archive/2026-12-06/tools/tuning/)

  [5] Quick Live System Sensor & Rate Health Check
      - Verify /scan (10 Hz), /imu/data (100 Hz), /pose (50 Hz)

  [q] Quit

Enter choice [1-5, q]: """


def main():
    while True:
        os.system('clear')
        print(BANNER)
        choice = input(MENU).strip().lower()

        if choice == '1':
            subprocess.run([os.path.join(SCRIPT_DIR, 'igvc_tuner')])
        elif choice == '2':
            target = os.path.join(SCRIPT_DIR, 'interactive_arm_jogger.py')
            subprocess.run([sys.executable, target])
        elif choice == '3':
            target = os.path.join(SCRIPT_DIR, 'interactive_arm_ik_tuner.py')
            subprocess.run([sys.executable, target])
        elif choice == '4':
            input('\nThe APF tuner was archived: APF is retired (rollout planner). Press Enter.')
        elif choice == '5':
            print("\nRunning quick topic rate verification...")
            subprocess.run(['ros2', 'topic', 'hz', '/imu/data', '--window', '20'])
        elif choice in ('q', 'exit', 'quit'):
            print("\nExiting tuning suite. Goodbye!")
            break
        else:
            input("\nInvalid choice. Press Enter to continue...")


if __name__ == '__main__':
    main()
