# Subsystem 06: Robotic Arm & Gripper Bringup

## 1. Subsystem Scope
This stage brings up and calibrates the 4-DOF serial articulated robotic arm and 3-finger gripper:
- 5× MG996R metal-gear digital servos driven via 50 Hz PWM from the Arduino Mega (Servo library, pins 22-26; `/dev/ttyMEGA`).
- Analytical Inverse Kinematics (`arm_ik_solver_node`) providing 3D Cartesian positioning $(x, y, z)$.
- High-level pick-and-place sequencer (`arm_manipulator_node`).
- Safe posture transitions: `POSTURE_HOME`, `POSTURE_READY`, `POSTURE_LOW_REACH`.

---

## 2. Hardware & Electrical Checklist
| Joint | Servo | Motion Range | Home Angle |
| :--- | :--- | :--- | :--- |
| **Joint 1: Waist (Yaw)** | MG996R #1 | $\pm 90^\circ$ ($[-1.57, +1.57]$ rad) | $0.0^\circ$ (Forward) |
| **Joint 2: Shoulder (Pitch)** | MG996R #2 | $-30^\circ \text{ to } +90^\circ$ ($[-0.52, +1.57]$ rad) | $+68.8^\circ$ ($+1.20$ rad) |
| **Joint 3: Elbow (Pitch)** | MG996R #3 | $-120^\circ \text{ to } 0^\circ$ ($[-2.09, 0.0]$ rad) | $-74.5^\circ$ ($-1.30$ rad) |
| **Joint 4: Wrist (Pitch)** | MG996R #4 | $\pm 90^\circ$ ($[-1.57, +1.57]$ rad) | $+5.7^\circ$ ($+0.10$ rad) |
| **Gripper: 3-Finger Claw**| MG996R #5 | Open ($0.0$) to Closed ($1.0$) | Fully Open |

> [!CAUTION]
> Servos draw up to 2.5A peak during high-torque stall. Always power servos from the dedicated 6V / 10A buck converter rail. Never connect servo power lines to the Raspberry Pi 5!

---

## 3. How to Bring Up the Arm in Isolation

### Step 1: Launch the Arm Manipulator & IK Solver
```bash
ros2 launch subsystems/06_arm_manipulator/bringup_arm.launch.py
```
Starts `arm_manipulator_node` and `arm_ik_solver_node`.

### Step 2: Interactive Joint Jogger
In a second terminal:
```bash
python3 subsystems/06_arm_manipulator/test_arm_jogger.py
```
This utility allows safe step-by-step joint movements:
1. Jog Waist left/right.
2. Jog Shoulder up/down.
3. Jog Elbow in/out.
4. Toggle Gripper open/close.
5. Move through pre-programmed postures (Home, Ready, Low Reach).

---

## 4. Pass / Fail Criteria
- **Pass**:
  - Arm smoothly reaches `POSTURE_HOME` without colliding with rover chassis.
  - Gripper opens and closes on command without servo jitter or overheating.
  - IK solver finds valid joint solutions for $x \in [0.20, 0.45]$ m, $z \in [-0.10, 0.25]$ m.
- **Fail**:
  - Servo hums loudly or heats up rapidly: Mechanical linkage binding or servo horn offset. Re-center servo horn before tightening screw.
