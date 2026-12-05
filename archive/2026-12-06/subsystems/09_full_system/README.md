# Subsystem 09: Full System Integration & Staged Commissioning

## 1. Subsystem Scope
This directory contains the master orchestrator and system-wide health audit tools. It is used when all individual subsystems (01 through 08) have passed their isolated bringup checks and the robot is ready for complete integrated autonomous operation.

---

## 2. The 9-Stage Commissioning Protocol
Always bring up subsystems strictly in this numerical order:

```
[01 Power & Serial] ──► [02 Motor Drive] ──► [03 BNO085 IMU]
                                                    │
[06 Robotic Arm]    ◄── [05 Camera Vision] ◄── [04 RPLiDAR 2D]
       │
       ▼
[07 Localization]   ──► [08 APF Planner]   ──► [09 Full Mission Autonomy]
```

1. **Part 01: Power & Serial**: Check voltages, ground continuity, and serial symlinks.
2. **Part 02: Motor Drive**: Elevate wheels on bench; verify encoder direction and 500ms watchdog.
3. **Part 03: BNO085 IMU**: Verify 100 Hz quaternion stream and $< 0.5^\circ$/min stationary drift.
4. **Part 04: RPLiDAR**: Verify 10 Hz 2D scan and Cartesian obstacle clustering.
5. **Part 05: Camera Vision**: Check 15–30 FPS video feed, white line mask, and QR decoding.
6. **Part 06: Robotic Arm**: Confirm Home/Ready postures and 6V servo rail stability.
7. **Part 07: Localization**: Confirm 50 Hz dead reckoning and QR pose snapping.
8. **Part 08: Navigation Planner**: Confirm APF attractive/repulsive force calculation and `/cmd_vel` output.
9. **Part 09: Full Mission**: Launch integrated `rover_bringup.launch.py` and record telemetry rosbag.

---

## 3. How to Run the Staged Bringup Manager

Launch the interactive step-by-step orchestrator:
```bash
python3 subsystems/09_full_system/staged_bringup_manager.py
```
This tool provides a guided menu to test each part sequentially or jump directly to specific subsystem health checks.

---

## 4. One-Click System Health Audit
To verify all 14 active topics and data contracts across the entire running system:
```bash
python3 subsystems/09_full_system/system_health_audit.py
```

---

## 5. Telemetry Rosbag Recording Profile
During outdoor field runs, record all primary sensory and pose topics:
```bash
ros2 bag record -o rosbag_field_run \
  /imu/data \
  /encoder_state \
  /scan \
  /obstacle_list \
  /pose \
  /cmd_vel \
  /qr_detection \
  /checkpoint_correction \
  /slip_ratio
```
