# IGVC Rover: Real-Rover Bring-Up Guide

GUJCOST Robofest 6.0 rover. Raspberry Pi 5 + one Arduino Mega 2560. Ubuntu 24.04, ROS 2 Jazzy.

> **CHANGE 2026-12-17 (owner): 2 Rhino MD20Amp single-channel drivers (one per side, 3 motors in parallel) replace the 6 BTS7960 modules; no logic buck; E-stop through the `SLP` pins (UNVERIFIED on the board).** Sections 3, 4 (E-stop) and the test steps below are updated. Board pinout, `SLP`, the DIP current limit and the `5V` pin are UNVERIFIED (exact page not found). See [WIRING_HARNESS.md](WIRING_HARNESS.md). Appendix and risk lists that mention the BTS7960 in dated history lines were left as they were. Figure 4 is OLD (TODO).
Audience: the owner, and teammates who wire and power the rover for the first time.

**Status (read first).** Nothing in this guide was run on the real rover. Every "expected" value comes from the code, the firmware or a repo document, not from a measurement. The Mega firmware is not bench-verified (firmware README). Every value that the repo does not confirm is marked **ASSUMED**.

**Which source wins.** If two documents disagree, this guide follows: (1) the code and the firmware, (2) `CLAUDE.md`, (3) `docs/BOM_FINAL.md` and `docs/INVENTORY_FINAL.md`, (4) older documents (the archived ESP32-era `archive/2026-12-06/docs/wiring_guide.md` is not a source). All disagreements are listed in Appendix D.

**Owner decisions used here** (cited as "owner decision"):
* The PoC round runs WITHOUT the arm. Launch argument `arm_enabled` defaults to `false`. The arm code is kept.
* There are no wheel encoders. Speed comes from the MicoAir MTF-02P downward optical-flow + ToF sensor (on a Mega UART through a level shifter, MicoLink protocol), fused with the IMU (`speed_source:=flow`). Heading is ALWAYS the BNO085 IMU yaw. A LiDAR landmark fix resets position drift.
* Arm servos are RKI-1248 (6 to 7.4 V rail). The real arm is 3-DOF (waist, shoulder, elbow) + gripper. The simulator still has 4 DOF.
* Side ToF sensors on all 4 sides are planned. They are not wired. Nothing else is said about them here.

**Files used by this guide on other branches.** `docs/real_rover/{README,DEPLOY,BRINGUP_AND_TEST}.md` and `tools/real/check_*.py` exist only on the `real-rover` branch. Read them with `git show origin/real-rover:<path>`. This guide says "real-rover branch" where it uses them.

**Other guides in this folder.** Index and reading order: [README.md](README.md). Setup: [SETUP_DEV_PC.md](SETUP_DEV_PC.md), [SETUP_RASPBERRY_PI.md](SETUP_RASPBERRY_PI.md), [SETUP_FIRMWARE.md](SETUP_FIRMWARE.md). Wiring and harness: [WIRING_HARNESS.md](WIRING_HARNESS.md) (Figures 10 to 13). Daily start and stop: [STARTUP_SHUTDOWN.md](STARTUP_SHUTDOWN.md).

## Contents

1. [System overview](#1-system-overview)
2. [Power](#2-power)
3. [Motor drive](#3-motor-drive)
4. [Sensors and mounting frames](#4-sensors-and-mounting-frames)
5. [E-stop](#5-e-stop)
6. [Serial protocol](#6-serial-protocol)
7. [Localization math](#7-localization-math)
8. [Planner summary](#8-planner-summary)
9. [Software install and build on the Pi](#9-software-install-and-build-on-the-pi)
10. [Step-by-step bring-up procedure](#10-step-by-step-bring-up-procedure)
11. [Troubleshooting](#11-troubleshooting)
12. [Safety checklist and pre-run checklist](#12-safety-checklist-and-pre-run-checklist)
13. [Appendices](#13-appendices)

---

## 1. System overview

![Figure 1: system block diagram](diagrams/01_system_block.svg)

*Figure 1. Solid lines are signals. Dashed lines are power. The arm is dashed because it is off for the PoC.*

How the parts talk:
* The Pi talks to the Mega on ONE USB-serial link (`/dev/ttyMEGA`, 115200 8N1). Every frame type uses it.
* The Mega makes the motor PWM, reads the E-stop pin, the battery divider, the BNO085 (I2C) and the MTF-02P (Serial1).
* The RPLiDAR connects to the Pi USB directly (`/dev/ttyRPLIDAR`, 460800 baud for C1/R2).
* The camera is not bought. Section 4.4 says what to do.

### 1.1 ROS node and topic graph

Only the frozen topics of `CLAUDE.md` section 3 are used. Arm topics are off in the PoC (dotted).

```mermaid
flowchart LR
  MEGA["Mega 2560 firmware"] <-->|"USB frames"| SB["serial_bridge_node"]
  LIDAR["sllidar_node"] -->|"/scan"| LO["lidar_obstacle_node"]
  LIDAR -->|"/scan"| LP["local_planner_node"]
  LIDAR -->|"/scan"| CC["checkpoint_correction_node"]
  CAM["camera driver (not in repo for USB)"] -->|"/camera/image_raw"| CN["camera_node"]
  CAM -->|"/camera/image_raw"| LE["lane_estimator_node"]
  SB -->|"/imu/data"| PE["pose_estimator_node"]
  SB -->|"/imu/data"| SL["slip_detector_node"]
  SB -->|"/battery_voltage"| PE
  SB -->|"/vo_speed (only enable_flow_vo)"| PE
  SB -->|"/vo_speed"| SL
  SB -->|"/encoder_state (estop flag, seq)"| NONE["no autonomy subscriber"]
  PE -->|"/pose"| LP
  PE -->|"/pose"| TSM["task_state_machine_node"]
  PE -->|"/odometry/filtered_own"| DIAG["diagnostics"]
  SL -->|"/slip_ratio"| TSM
  SL -->|"/slip_ratio"| CC
  CC -->|"/checkpoint_correction"| PE
  CN -->|"/qr_detection"| CC
  LE -->|"/lane_offset_v2"| LP
  LE -->|"/lane_tape_points"| LP
  LO -->|"/obstacle_list"| LP
  LO -->|"/obstacle_list"| DYN["dynamic_obstacle_node"]
  DYN -->|"/dynamic_obstacles"| TSM
  TSM -->|"/target_waypoint"| LP
  TSM -->|"/speed_limit"| LP
  TSM -->|"/target_heading"| LP
  TSM -->|"/planner_pause"| LP
  LP -->|"/cmd_vel"| SB
  LP -->|"/cmd_vel"| PE
  EST["operator / test harness"] -->|"/estop"| SB
  EST -->|"/estop"| PE
  TSM -.->|"/arm_cmd (off)"| SB
  SB -.->|"/arm_feedback (off)"| TSM
```

Facts read from the code that differ from the `CLAUDE.md` table:
* Nothing in the autonomy stack subscribes to `/encoder_state` (only the dashboard does). The hardware E-stop flag reaches the planner through `/estop`, which `serial_bridge_node` publishes from that flag (section 5.4).
* `local_planner_node`, `checkpoint_correction_node`, `occupancy_grid_mapping_node` and `lane_estimator_node` also subscribe to `/scan`.
* `slip_detector_node` reads `/cmd_vel`, `/battery_voltage`, `/imu/data` and `/vo_speed`.
* `pose_estimator_node` also publishes the TF `odom -> base_link`.

---

## 2. Power

Full wiring schematic, Mega pin-out, cable table, ground plan: [WIRING_HARNESS.md](WIRING_HARNESS.md) (Figures 10 to 13).

![Figure 2: power tree](diagrams/02_power_tree.svg)

*Figure 2. Power tree. Values from `docs/BOM_FINAL.md` (section 4 to 6) and `docs/INVENTORY_FINAL.md` (section 2).*

### 2.1 What is documented

| Item | Value | Source |
|---|---|---|
| Battery | Pro-Range IFR32650 4S2P LiFePO4, 12.8 V nominal, 12 Ah, 3C = 36 A continuous, 14.6 V full, 10 V cutoff | INVENTORY section 1 |
| BMS | 40 A continuous | BOM section 5 |
| Main fuse | 30 A blade (BOM). The old wiring guide says 40 A. Use 30 A until you decide otherwise; BOM section 4 now says a 50 deg climb needs more (size OPEN) | BOM section 4; wiring guide |
| Branch fuses | 30 A per MD20Amp driver (RECOMMENDED, owner decides), 10 A per motor lead (owner, one per motor; motor 7.5 A max load, stall not stated), 10 A servo buck input. No logic buck, no Pi fuse | owner 2026-12-08 / 2026-12-17; BOM section 4 |
| Wire | 12 AWG battery to bus; 14 AWG to drivers and motors; 16 AWG servo-buck input; 14 AWG servo output | BOM section 4 |
| Pi 5 supply | Own 4-cell battery shield on the Pi (model: owner fills in). Needs 5.1 V, 5 A (25.5 W) per the BOM. NOT on the motor bus | owner 2026-12-08; BOM section 6 |
| Logic 5 V for the drivers | None needed: the MD20Amp makes its own 5 V (`5V` pin, output). Only the E-stop circuit takes a few mA from the left driver. Not the Mega 5 V pin | `WIRING_HARNESS.md` section 3.3 |
| Servo rail | 6.0 V start, up to 7.4 V (RKI-1248 rated 6 to 8.4 V). Add 2200 uF at the buck output | INVENTORY section 2; owner decision |
| Mega | about 100 mA, powered from the Pi USB | BOM section 6 |
| Ground | one star-ground stud near battery minus | wiring guide section 4 |

Rules:
* The Pi must never share the servo rail (servo current steps reset the Pi). Source: INVENTORY section 2.
* Pi 5 fed from the 5 V pins: set `usb_max_current_enable=1` in `config.txt` or USB is limited to 600 mA (BOM section 6; marked unverified there). **ASSUMED**: confirm against the Raspberry Pi documentation.
* The E-stop is a hardware drive disable: it opens the `SLP` path (EN-ESTOP) of both MD20Amp drivers (UNVERIFIED: needs the pin). The battery power stays live. The Pi (own battery shield), the Mega and the sensors stay on. Wiring is **ASSUMED** (Figure 7).
* Add TVS and 2200 uF at the motor bus (BOM section 7.1).

### 2.2 Current budget

| Load | Current | Basis |
|---|---|---|
| 6 motors, flat, typical | 9 A | BOM section 4, **ASSUMED** 1.5 A per motor |
| 6 motors, 30 deg ramp | about 25.7 A | BOM section 4 model [E]: 0.8 A + 6.7 A x torque / 3.923 N.m per motor (Rhino listing numbers) |
| 6 motors, 50 deg ramp | about 36.9 A | same model [E] |
| 6 motors, max load | 6 x 7.5 A = 45 A | INVENTORY: Rhino IG32 listing, "7.5 A max load" |
| 6 motors, stall | **not documented** | IG32 stall current is not stated. The old 12 A per motor / 72 A figure was a model of a different motor (RMCS-5030 analogue) and was removed from the BOM. Measure it (BOM risk 2) |
| Pi 5 + LiDAR + Mega + webcam | 0 A on the motor bus (own battery shield) | owner 2026-12-08 |
| Servos (arm, off in PoC) | stall not stated; realistic peak 7 to 8 A (**ASSUMED**, INVENTORY) | INVENTORY section 2 |
| System, 50 deg ramp | about 37 A on the motor bus | BOM section 4 [E] |

The 45 A max load is above the 36 A (3C) battery rating and above a 30 A fuse, and so is the modelled 50 deg climb (about 40 A, [E]; BOM sections 4 and 5 list the fuse size as OPEN). A fuse and BMS that trip on stall also trip on a long climb at max load. Watch the current with a panel meter (BOM section 7.5).

### 2.3 Battery voltage divider

![Figure 3: battery divider](diagrams/03_battery_divider.svg)

*Figure 3. Divider into Mega pin A1.*

$$V_{adc} = \frac{ADC}{1023}\cdot 5\,\mathrm{V} \qquad V_{bat} = V_{adc}\cdot k \qquad k = \frac{R_1+R_2}{R_2}$$

* Firmware: `PIN_BATTERY_ADC = A1`, `BATTERY_DIVIDER_RATIO = 4.0` (30 k top, 10 k bottom). The firmware averages 8 reads and sends frame `0x03` at 5 Hz.
* 4.0 is a **placeholder** (`config.h`). Measure the real ratio: $k = V_{bat}/V_{pin}$ with a multimeter, edit `config.h`, flash again.
* Resolution: $1\ \text{count} = \frac{5}{1023}\cdot 4 = 19.6\ \mathrm{mV}$.

| $V_{bat}$ | $V_{adc}$ | ADC count |
|---|---|---|
| 14.6 V (full) | 3.65 V | 747 |
| 12.8 V (nominal) | 3.20 V | 655 |
| 10.0 V (cutoff) | 2.50 V | 512 |

---

## 3. Motor drive

> **TODO: Figure 4 shows the OLD BTS7960 channel. Use Figure 10 (sheet 1) of the wiring guide.**

![Figure 4: BTS7960 channel (OLD)](diagrams/04_bts7960_channel.svg)

*Figure 4. OLD design. Do not wire from it.*

### 3.1 What the firmware does (`firmware/mega_controller`)

* The drive is open loop. All motors on one side get the same duty.
* Each side uses ONE `PWM` pin and ONE `DIR` pin of the Mega, each wired straight to ONE MD20Amp driver (no fan-out). The 3 motors of a side are in parallel on that driver. `CLAUDE.md` says "6 channels"; the firmware and the INVENTORY say two drivers. Follow the firmware.
* Owner decision 2026-12-17: ONE driver per side (replaces the 6 BTS7960 of 2026-12-08). 3 x 7.5 A max load = 22.5 A per driver, above the 20 A continuous rating: measure the real current and cool the drivers (`WIRING_HARNESS.md` section 3.2).
* Sign-magnitude: the magnitude of the duty goes to `PWM` (Timer3 / Timer4, 20 kHz), the sign goes to `DIR` (LOW = forward by default, `LEFT_DIR_FORWARD_LEVEL`, `RIGHT_DIR_FORWARD_LEVEL`). On a direction change the PWM goes to 0 first, then `DIR` switches. PWM low = the driver BRAKES (the BTS7960 coasted).

### 3.2 Pin table (all six motors)

| Side | Motor (URDF wheel) | Driver | Mega pin | Signal | Timer output |
|---|---|---|---|---|---|
| Left | front, middle, rear (`wheel_fl`, `wheel_ml`, `wheel_rl`) | `DRV_L` (3 motors in parallel) | 5 | `PWM` | OC3A |
| Left | same | same | 2 | `DIR` | plain digital output |
| Right | front, middle, rear (`wheel_fr`, `wheel_mr`, `wheel_rr`) | `DRV_R` (3 motors in parallel) | 6 | `PWM` | OC4A |
| Right | same | same | 7 | `DIR` | plain digital output |
| all | all | all | not a Mega pin | `SLP`, `5V` (left driver output) | E-stop path only: see Figure 7 |

Do not move motor PWM to pins 44 to 46 (Servo library uses Timer5) or to pins 4 and 13 (Timer0 is `millis()`).

### 3.3 The 20 kHz PWM

The firmware sets Timer3 and Timer4 to mode 10 (phase-correct PWM, TOP = `ICRn`), no prescaler, `TOP = PWM_TOP = 400`. Phase-correct mode counts up and down, so:

$$f_{PWM} = \frac{f_{clk}}{2\,N\,TOP} = \frac{16\ \mathrm{MHz}}{2\cdot 1\cdot 400} = 20\ \mathrm{kHz}$$

The fast-PWM form $f_{PWM} = \frac{f_{clk}}{N\,(1+TOP)}$ does not apply here. With TOP = 400 it would give 39.9 kHz. The MD20Amp maximum is 20 kHz (`config.h`; RMCS-2313 manual and MD20A data sheet, board page not found: UNVERIFIED). Duty resolution is 400 counts: `OCRnx = round(|duty| * 400)`.

### 3.4 Kinematics and speed limits

Skid-steer, track width $W = 0.63\ \mathrm{m}$, wheel radius $r = 0.09\ \mathrm{m}$ (`robot_geometry.yaml`, `geometry_gen.h`):

$$v_L = v - \frac{\omega W}{2} \qquad v_R = v + \frac{\omega W}{2} \qquad \omega_{wheel} = \frac{v_{side}}{r}$$

Motor limit: 60 RPM no-load at 12 V.

$$v_0 = \frac{60}{60}\cdot 2\pi r = 0.565\ \mathrm{m/s} \qquad \omega_{wheel,max} = 6.28\ \mathrm{rad/s}$$

The firmware turns this into a duty per side:

$$d_{side} = \frac{v_{side}}{v_0}$$

If one side would need $|d| > 1$, BOTH sides are divided by the larger one. The turn radius $v/\omega$ is kept, the speed drops.

| Command | Result |
|---|---|
| $v = 0.6$ m/s straight (planner limit) | $d = 0.955$. Only 4.5 % headroom |
| $\omega = 1.4$ rad/s in place (planner limit) | side speed $0.457$ m/s, $d = 0.73$ |
| In-place maximum | $\omega_{max} = 2 v_0 / W = 1.92$ rad/s |
| Battery 12.8 V | no-load speed about $0.74 \cdot 12.8/12 = 0.79$ m/s (firmware `V_FULL_DUTY_M_S`, 12 V). The Mega does NOT compensate for the battery voltage; the Pi motor model does |
| Battery 14.6 V (full) | motors run 22 % above their 12 V rating at 100 % duty (INVENTORY section 5) |

Other firmware limits: duty ramps `MOTOR_ACCEL_SLEW_PER_S` 1.0 (0 to full in 1.0 s) and `MOTOR_DECEL_SLEW_PER_S` 2.0 (full to 0 in 0.5 s); the planner plans stops with `max_decel` 1.0 m/s^2. The E-stop and the watchdog cut at once. `MOTOR_MIN_DUTY = 0.0` (static-friction deadband not measured).

### 3.5 The 500 ms watchdog

* The Mega stops all motor PWM if no valid `0x10` frame arrived in the last 500 ms (`WATCHDOG_TIMEOUT_MS`).
* The Mega also needs a first valid `0x10` after boot and after every E-stop clear before it drives (`have_cmd`).
* `pose_estimator_node` mirrors this: it zeroes its speed command after `cmd_timeout_s = 0.5`.
* Keep publishing `/cmd_vel` at 10 Hz or more in tests (`ros2 topic pub -r 10`), never `--once`.
* Not verified on a board.

### 3.6 One-side motor test numbers

To drive only one side, choose $v = \omega W/2$ so that $v_L = 0$:

| Command | Left side | Right side |
|---|---|---|
| $v = 0.1$, $\omega = +0.306$ | 0 | 0.2 m/s (duty 0.32) |
| $v = 0.1$, $\omega = -0.306$ | 0.2 m/s | 0 |

---

## 4. Sensors and mounting frames

![Figure 9: frames](diagrams/09_frames_mounting.svg)

*Figure 9. Frames and sensor offsets (`robot_geometry.yaml`, `rover.urdf.xacro`).*

### 4.1 BNO085 IMU (heading authority)

![Figure 5: BNO085 I2C](diagrams/05_bno085_i2c.svg)

*Figure 5. BNO085 on the Mega I2C bus.*

* Mega pins: SDA = 20, SCL = 21. Address `0x4A`, alternate `0x4B` (the firmware tries both). I2C runs at 100 kHz with a 25 ms timeout.
* UNVERIFIED (`CLAUDE.md` section 1): the breakout may not be 5 V tolerant on I2C. If it is not, use a level shifter (INVENTORY lists 2). Also check the SRAM budget: `pio run` on 2026-12-06 gave RAM 15.7 % (1290 of 8192 bytes) and flash 7.6 %, so the library fits (compile size only: stack use at run time is not measured).
* Firmware enables rotation vector, gyro and accelerometer at 20 ms (50 Hz). Frame `0x20` is sent at up to 100 Hz by repeating the latest sample. Frame `0x20` is NOT sent if the BNO085 was silent for more than 100 ms.
* Rotation vector type: `config.h` sets `IMU_USE_GAME_ROTATION_VECTOR 0` (full fusion, uses the magnetometer). `docs/mega_protocol.md` agrees (default 0). Try 1 only if the heading jumps near steel (tuning guide section 4).
* The firmware reports the accelerometer WITH gravity. `flow_accel_has_gravity: True` matches. This is read from the code, not tested.
* Mount: flat, rigid, x forward, y left, z up, away from motors and battery cables. The URDF has no rotation for `imu_link`.

### 4.2 RPLiDAR

* USB direct to the Pi. udev (`tools/99-igvc-rover.rules`): CP2102 `10c4:ea60` gives `/dev/ttyRPLIDAR` and `/dev/rplidar`.
* `sllidar_node`: `serial_port /dev/ttyRPLIDAR`, baud 460800 (C1/R2; A1 is 115200, A2 256000), frame `lidar_link`, `scan_frequency 10.0`, `Standard` mode.
* Mount: `lidar_link` at (0.28, 0, 0.30) m, no rotation. The LiDAR sees 230 degrees (`lidar_fov_deg`); the obstacle clusters use `scan_fov_deg` 200 (+-100 degrees). `min_angle_deg` / `max_angle_deg` are not used while `scan_fov_deg` is below 359.
* Range limits: `min_range 0.12`, `max_range 8.0` (`lidar_obstacle_node`).

### 4.3 MTF-02P optical flow + ToF (speed)

![Figure 6: MTF-02P](diagrams/06_mtf02p_level_shifter.svg)

*Figure 6. MTF-02P on Mega `Serial1` through a level shifter.*

What exists today in the repo:

| Part | State |
|---|---|
| Firmware: MicoLink parser (`micolink.h`), msg `0x51`, forwarded as Mega frame `0x04` at most 25 Hz | written, compiles, host-tested, NOT bench-verified |
| `serial_bridge_node`: frame `0x04` to `/vo_speed`, parameter `enable_flow_vo` | written. **Default `false`** |
| `FlowImuFusion` (Kalman filter) in `pose_estimator_node` | written, tested in simulation |
| Launch files and `rover_params.yaml` | NEVER set `enable_flow_vo`. With the launch default `speed_source:=flow` and `enable_flow_vo` false, `/vo_speed` stays silent and the filter runs on the motor model + IMU only |
| `slip_detector_node` | also feeds on `/vo_speed`: with no flow it publishes ratio 0 and `traction_loss` false |
| Pi-side UART driver "not written" (`CLAUDE.md` row, launch comment, DECISIONS) | stale. The bridge IS the driver |

Not written yet: a launch argument for `enable_flow_vo`; a URDF link for the sensor; the real mount position (`flow_pos_x`, `flow_pos_y` stay 0); the sensor datasheet check. To turn the flow on, put this in a COPY of `rover_params.yaml` and start with `params_file:=<copy>`. The bridge reads it only at start, so `ros2 param set` does not work:

```yaml
serial_bridge_node:
  ros__parameters:
    enable_flow_vo: true
```

Sensor facts (INVENTORY, reseller page): 5 V, 40 mA, UART 115200 LVTTL (3.3 V), MicoLink, 50 Hz, ToF 2 cm to 6 m, flow field of view 42 degrees, works above 8 cm, max 7 m/s at 1 m height, needs more than 60 lux. At a 0.12 m mount the max speed is about $7\cdot 0.12 = 0.84$ m/s (**ASSUMED**, linear in height): above the 0.6 m/s limit but thin. Mount higher if you can.

Conversion in the bridge (`micolink_flow.py`). Height $h = r\cos\phi\cos\theta - h_{off}$ (median of the last 5), flow angular rate $\Omega = 0.01\cdot \mathrm{flow\_vel}$ (rad/s), gyro rates $\omega_x,\omega_y,\omega_z$ and mount position $(p_x, p_y)$:

$$v_x = (\Omega_x + \omega_y)\,h + \omega_z p_y \qquad v_y = (\Omega_y - \omega_x)\,h - \omega_z p_x \qquad q = \frac{\mathrm{flow\_quality}}{255}$$

Quality $q = 0$ (ignore) when distance is below 10 mm, height is not positive, or `flow_status` is not in `flow_good_status` (not set = accept all).

UNVERIFIED bench items: sensor baud (`MICOLINK_BAUD`), the 3.3 V TX level and the shifter, byte order, the meaning of `flow_status` and `flow_quality`, axis signs against REP 103 (`flow_sign_x`, `flow_sign_y`, `flow_swap_axes`), and the height offset (`flow_height_offset_m`). The 5 V supply source and the shifter 3.3 V reference are **ASSUMED** (Mega pins).

### 4.4 Camera (to be procured)

* `CLAUDE.md`: not bought; RPi Camera Module 3 Wide recommended (CSI-2). INVENTORY: one FINGERS 722 USB webcam owned, 720p, FOV not published.
* `sensors.launch.py` has `camera_ros` (libcamera, CSI) behind `enable_camera_driver:=true` (default false). There is NO driver node for a USB webcam in the repo. `camera_device_id` in `rover_params.yaml` is not opened by `camera_node`. For a USB webcam you need a node that publishes `/camera/image_raw` (e.g. a `v4l2_camera` or `usb_cam` package: **ASSUMED** to exist for Jazzy, not tested).
* The perception code assumes: 640 x 360, `camera_link` at (0.24, 0, 0.40) m, pitch 0.0 rad (level; 0.08 rad nose down when only ONE camera does the lane, see 4.4a), focal 453.4 px, HFOV 1.229 rad. All **ASSUMED** (78 degree diagonal). Calibrate before trusting lane, sign or QR results (tuning guide section 9).

### 4.4a Downward front camera (second USB webcam, user decision 2026-12-07)

* Why: the main camera (with the one-camera pitch 0.08 rad) sees the ground only 1.15-2.41 m ahead. In a tight bend (radius 1.2-1.5 m) the inner tape is in its blind zone. The second camera looks at the ground just ahead of the nose. The main camera does signs, traffic light and QR only: with `down_camera:=true` `camera_node` runs with `lane_enabled:=false` (no `/lane_offset`, no lane drawing) and nothing that builds the tape map reads it. With `down_camera:=false` the main camera does both, as before.
* Topics (new, user OK): `/camera_down/image_raw` (`sensor_msgs/Image`, 640 x 360, 15 Hz) and `/camera_down/image_raw/compressed` (JPEG copy for the tuning GUI over Wi-Fi, made by the `image_transport` `republish` node when `compress_camera:=true`). In the simulator the camera is also bridged as `/camera_down/camera_info`.
* Mount (all **ASSUMED**, `robot_geometry.yaml` `camera_down_*`): 0.24 m ahead of `base_link` (front top bar, next to the top camera), 0.30 m above the ground, centred, 35 degrees (0.611 rad) nose down, HFOV 1.4 rad (80 degrees, wide webcam, not measured). Low enough that the main camera (0.40 m high, same x) looks over its body. On flat ground (centre column) it sees x = 0.57 m ahead of `base_link` (9 cm beyond the bumper at 0.477 m; half width 0.26 m) to x = 2.16 m (half width 1.36 m); half width about 0.75 m at x = 1.3 m and 1.0 m at x = 1.6 m. A lane 1.76 m wide therefore shows BOTH tapes only at the far end of the view, so `lane_estimator_node` runs with `down_assumed_width` 1.76 m (ASSUMED arena) and shorter minimum tape lengths.
* Launch: `down_camera:=true` in `simulation.launch.py` (default true: the model gets `camera_down_link`, `lane_estimator_node` reads `/camera_down/image_raw`, `local_planner_node` fades tape cells only inside the down camera footprint). On the rover `rover_bringup.launch.py` and `sensors.launch.py` have `down_camera` (default **false** until the camera is fitted) and `down_camera_device` (default `/dev/video_down`).
* Driver: `v4l2_camera` (`ros-jazzy-v4l2-camera`). It is **not installed on the development PC** (checked 2026-12-07), so the real-rover launch path was not run. Install it on the Pi: `sudo apt install ros-jazzy-v4l2-camera ros-jazzy-image-transport-plugins`.
* Two webcams of the same model need udev aliases (by physical USB port) so that `/dev/video_down` is always the down camera. The rule is not written yet. A second USB camera adds load to the Pi USB bus (see [wiring](WIRING_HARNESS.md) section 7).
* Calibrate before use: measure the real height and tilt (phone level), the real HFOV (checkerboard), and set them in the Geometry tab of the tuning GUI.

### 4.5 Frames (REP 103 and REP 105)

| Frame | Parent | Offset (m) | Rotation | Source |
|---|---|---|---|---|
| `odom` | none (there is no `map` frame) | | | |
| `base_link` | `odom` | published by `pose_estimator_node` at 50 Hz | IMU yaw | code |
| `base_footprint` | `base_link` (inverse) | 0, 0, 0 | none | URDF |
| `imu_link` | `base_link` | 0, 0, 0.20 | none | `robot_geometry.yaml` |
| `lidar_link` | `base_link` | 0.28, 0, 0.30 | none | same |
| `camera_link` | `base_link` | 0.24, 0, 0.40 | pitch 0.0 rad (0.08 with one camera) | same |
| `arm_base_link` | `base_link` | 0.275, 0, 0.35 | none | same |
| flow sensor | none | no URDF link. `/vo_speed` is stamped `base_link` | | `serial_bridge_node` |

`base_link` is at ground level under the chassis centre (x forward, y left, z up). Wheels are at x = -0.40, 0, +0.40 m, track 0.63 m. Footprint 0.98 x 0.71 m. The mount values are measurements of the CAD/URDF, not of the real rover: re-measure them (tuning guide section 1).

---

## 5. E-stop

![Figure 7: E-stop loops](diagrams/07_estop_loop.svg)

*Figure 7. E-stop hardware path (switch, EN-ESTOP, NPN inverter to pin 30) and truth table.*

### 5.1 Hardware loop (firmware)

* Default design (2026-12-09, moved to the drivers 2026-12-17, **ASSUMED** wiring): no relay. One single-pole mushroom switch (COM + NC used, healthy = closed) sits between net 5V-DRV (the `5V` output pin of the LEFT driver) and net EN-ESTOP. EN-ESTOP feeds the `SLP` pin of both MD20Amp drivers. A 10 k pull-down (R_PD) holds EN-ESTOP low when the switch opens. Pressed, cut wire or unpowered left driver: both `SLP` pins go low, the drivers sleep (UNVERIFIED: needs an `SLP` pin and that `SLP` low frees the motor), and the Mega cannot override it.
* The Mega still reads the E-stop on pin 30 (firmware unchanged: `INPUT_PULLUP`, LOW = healthy, HIGH = E-stop). Level from an NPN inverter Q1 (2N2222 or BC547 class, ASSUMED part): base from EN-ESTOP through R_B 10 k, emitter GND, collector to pin 30. Healthy: EN-ESTOP 5 V, Q1 on, pin 30 LOW. Pressed, cut or left driver unpowered: Q1 off, pin 30 HIGH.
* With no switch fitted, EN-ESTOP stays low (the drivers sleep) and the Mega stays in E-stop. On the bench without the E-stop fitted, jumper pin 30 to GND (`config.h`) and jumper `SLP` to the driver `5V` pin.
* Limit: the battery power stays live on `VCC` / `MA` / `MB`. If a driver output stage fails shorted, that motor can still run. FALLBACK if the board has no `SLP` pin, and OPTION if the rulebook needs a real power cut (UNVERIFIED): one 12 V automotive relay of 40 A or more in the BUS+ feed of the 2 driver fuses, coil driven from the E-stop through a transistor with a 1N4007 across the coil. Not in the default build, not in the quotation, not drawn. Owner decides.
* On E-stop the Mega zeroes the motor PWM at once, freezes the arm, and sets `estop_active = 1` in frame `0x01`.

### 5.2 Software latch

* The Pi sends frame `0x12`: payload `1` = latch, `0` = clear. Latch frame: `AA 12 01 01 12`. Clear frame: `AA 12 01 00 13`.
* `serial_bridge_node` sends `1` on a `/estop` True and again at 2 Hz while True. It sends `0` three times (0.1 s apart) on a True to False edge.
* **Clear rule.** The latch is held after the pin returns to healthy. It clears only on a `0` frame, and only when the pin has read healthy for 50 ms. The bridge sends nothing before the first `/estop` message and never sends `0` for a False after a False. So to clear: publish `true`, then `false`.

### 5.3 State chart

```mermaid
stateDiagram-v2
  [*] --> LATCHED: boot (no 0x10 yet, pin 30 open = E-stop)
  RUN: RUN (motors follow 0x10)
  LATCHED: LATCHED (PWM 0, arm frozen, estop=1 in 0x01)
  LATCHED --> RUN: frame 0x12 = 0 AND pin 30 healthy 50 ms
  RUN --> LATCHED: pin 30 open
  RUN --> LATCHED: frame 0x12 = 1
  RUN --> STOPPED: no 0x10 for 500 ms
  STOPPED: STOPPED (PWM 0)
  STOPPED --> RUN: valid 0x10
  LATCHED --> LATCHED: new 0x10 ignored, command forgotten
```

The boot state is "no command yet" (`have_cmd = false`) and the pin decides if it is latched. With the switch healthy the Mega boots in STOPPED and starts on the first `0x10`.

### 5.4 How the hardware E-stop reaches the autonomy stack (2026-12-08)

`serial_bridge_node` reads the E-stop byte of Mega frame `0x01` (hardware pin OR software latch) and publishes `/estop` (same topic as the safety source / test harness; no new topic).
**Merge rule: latched if EITHER source is latched.**
* The Mega reports latched: `/estop` True at once, and again every 0.5 s while it stays latched (late subscribers).
* A software False (GUI, test harness) never lifts a hardware latch. While the Mega still reports latched, the bridge re-asserts True at once. It still sends the `0x12 = 0` clear, which the Mega applies only when pin 30 reads healthy.
* `/estop` goes False only when the Mega reports clear and no software True is in force.
* The bridge's own `/estop` messages come back through its subscription; it ignores them, so a hardware latch does not become a software latch that needs its own clear.
* To clear after a button press: release the button, then publish `/estop` False. The Mega clears, reports clear, and the bridge publishes False.

Receivers: `local_planner_node` publishes a zero `/cmd_vel` and plans nothing while `/estop` is True. `task_state_machine_node` pauses: no waypoint advances, no tick counter runs down, and its wall-clock stamps move forward by the pause length on clear. `pose_estimator_node` already listened to `/estop`.
Tests: `tests/test_estop_hardware.py` (a pseudo-terminal plays the Mega). NOT run on a wired board. One thing remains: after a clear, the Mega resumes on the very next `0x10` frame (duty reaches full in 0.25 s). The planner restarts planning at the same moment, so keep a hand on the button for the first run after a clear.

### 5.5 Test (wheels off the ground)

See step (d) in section 10. Pass criterion: the button stops the wheels within one control period, `estop` shows `true`, and the stack does not drive again until the explicit clear.

---

## 6. Serial protocol

![Figure 8: frame layout](diagrams/08_frame_layout.svg)

*Figure 8. Frame layout and a worked example.*

Frame: `[0xAA] [MSG_ID] [LEN] [PAYLOAD x LEN] [CHECKSUM]`. 115200 baud, 8N1, little-endian payloads.

$$\mathrm{CHECKSUM} = \mathrm{MSG\_ID} \oplus \mathrm{LEN} \oplus \mathrm{PAYLOAD}[0] \oplus \dots \oplus \mathrm{PAYLOAD}[\mathrm{LEN}-1]$$

| ID | Direction | Name | Rate | LEN | Payload (struct format) | Wire bytes |
|---|---|---|---|---|---|---|
| `0x01` | Mega to Pi | EncoderState | 50 Hz | 29 | `<6iIB`: 6 x int32 ticks (always 0), uint32 sequence, uint8 estop | 33 |
| `0x02` | Mega to Pi | ArmFeedback v2 | 20 Hz | 34 | `<4fBfHHHBBBI`: 4 x float joint ESTIMATE (rad), uint8 gripper, float grip current (A), uint16 gripper us, ADC raw, ADC zero, uint8 flags, queue pending, waypoints reached, uint32 mega_ms. The 21-byte v1 frame is still accepted | 38 |
| `0x03` | Mega to Pi | BatteryVoltage | 5 Hz | 4 | `<f`: volts | 8 |
| `0x04` | Mega to Pi | FlowSample | at most 25 Hz | 12 | `<IhhBBBB`: distance_mm, flow_vel_x, flow_vel_y (cm/s at 1 m), quality, flow_status, dis_status, strength | 16 |
| `0x10` | Pi to Mega | CmdVel | 10 to 20 Hz | 8 | `<2f`: v (m/s), omega (rad/s) | 12 |
| `0x05` | Mega to Pi | Ultrasonic | about 6 Hz | 10 | `<5H`: range mm (FL, FR, RL, RR, REAR) | 14 |
| `0x11` | Pi to Mega | ArmCommand | event, repeated at 5 Hz (arm on only) | 17 | `<4fB`: 4 x joint target (rad), gripper 0 open / 1 close | 21 |
| `0x13` | Pi to Mega | ArmConfig | each Mega boot and every 5 s (arm on only) | 13 | `<4HHBBB`: ramp rate per joint (mrad/s), gripper rate (us/s), back-off (us), stall (0.05 A), dwell (10 ms) | 17 |
| `0x12` | Pi to Mega | SoftEstop | on change, 2 Hz while latched | 1 | `<B`: 1 latch, 0 clear | 5 |
| `0x20` | Mega to Pi | IMUData | up to 100 Hz | 40 | `<10f`: quaternion w,x,y,z; gyro x,y,z (rad/s); accel x,y,z (m/s^2) | 44 |

Worked example. `/cmd_vel` with $v = 0.30$ m/s, $\omega = 0$:
* `0.30` as float32 is `0x3E99999A`, little-endian bytes `9A 99 99 3E`. `0.0` is `00 00 00 00`.
* $0x10 \oplus 0x08 = 0x18$; $\oplus\,9A = 0x82$; $\oplus\,99 = 0x1B$; $\oplus\,99 = 0x82$; $\oplus\,3E = 0xBC$; four zero bytes keep `0xBC`.
* Frame (12 bytes): `AA 10 08 9A 99 99 3E 00 00 00 00 BC`.

Link budget (`docs/mega_protocol.md`): Mega to Pi 6,340 B/s (58 % with flow) of 11,520 B/s. If you raise the IMU rate, go to 230400 baud on both ends. Receive rules: bad checksum, unknown ID and wrong length frames are dropped, a good frame behind noise survives.

---

## 7. Localization math

Heading is ALWAYS the IMU yaw. Wheel speed or flow gives distance only.

### 7.1 Dead reckoning (50 Hz)

With speed $v$ from the speed filter, step $\Delta t$ (at most 0.2 s), IMU pitch $\phi$ and heading $\theta$:

$$d = v\,\Delta t\,\cos\phi$$

$$x_{k+1} = x_k + d\cos\theta_{k+1} - i_x(\cos\theta_{k+1} - \cos\theta_k)$$

$$y_{k+1} = y_k + d\sin\theta_{k+1} - i_x(\sin\theta_{k+1} - \sin\theta_k)$$

$i_x$ = `icr_x` = 0.04 m (value measured on the Gazebo plant; the real rover needs a floor calibration, effect at most $2\,i_x$). The odom heading is the IMU yaw minus the mean of the first 25 yaw samples, plus `start_yaw` (`yaw_tare_at_start`). It is a frame alignment, not a heading reset.

### 7.2 Motor model (backup speed)

$$v_{model} = k_{gain}\; v_{cmd}\;\frac{V_{batt}}{V_{nom}}\;\frac{1}{1 + k_{turn}\,|\omega_{cmd}|}\quad\text{through a first-order lag } \tau$$

Defaults: `motor_gain` 1.0, `motor_tau` 0.25 s, `nominal_voltage` 12.0 V, `motor_turn_k` 0.0. Battery term only if `use_battery_voltage` is true (launch default false until the divider is measured).

### 7.3 Flow + IMU Kalman filter (`flow_imu_fusion.py`)

State $x = [v,\ b]^T$: forward speed and accelerometer bias along body x.

Predict, with $a_x$ the accelerometer reading (gravity included), $\phi$ the IMU pitch (positive nose down), $g = 9.80665$:

$$v^- = v + (a_x + g\sin\phi - b)\,\Delta t \qquad b^- = b$$

$$P^- = F P F^T + Q,\quad F = \begin{bmatrix}1 & -\Delta t\\ 0 & 1\end{bmatrix},\quad Q = \mathrm{diag}\big((\sigma_a\Delta t)^2,\ \sigma_b^2\Delta t\big)$$

with $\sigma_a = 0.3$ and $\sigma_b = 0.02$. If `flow_accel_has_gravity` is false the $g\sin\phi$ term is dropped.

Update with a scalar measurement $z$ and $H = [1\ 0]$:

$$S = P_{vv} + R \qquad K = \frac{1}{S}\begin{bmatrix}P_{vv}\\ P_{vb}\end{bmatrix} \qquad y = z - v$$

$$v^+ = v + K_0 y \qquad b^+ = \mathrm{clamp}(b + K_1 y,\ \pm 1\ \mathrm{m/s^2})$$

Two measurements are used:

| Measurement | $z$ | $R$ | Gate |
|---|---|---|---|
| Flow | $v_{flow}/s_{flow}$ (quality at least 0.3) | $(\sigma_f / q)^2$, $\sigma_f$ = `flow_sigma` 0.03 m/s | $y^2/S \le 9$ (chi-square) |
| Motor model | $v_{model}$ | $\sigma_m^2$, `flow_model_sigma` 0.12 m/s (flow weighs about 10 times more) | $y^2/S \le 1$, only while a fresh flow exists |

Other rules in the code: flow is marked unhealthy after 1 s of rejections, a flow that does not follow the IMU acceleration over 1 s (more than 0.2 m/s off) or repeats a bit-identical value 6 times, and heals after 1 s of agreement. With no accepted flow for `flow_timeout` (0.3 s) the model + IMU carry the estimate. Stand-still: command about 0 and gyro below 0.1 rad/s for 0.3 s forces $v = 0$. The flow scale $s_{flow}$ starts at `flow_scale_init` (1.0) and is learned within $\pm 0.1$ (or trimmed by $\pm 0.005$ if you set a calibrated start).

### 7.4 Slip ratio

`CLAUDE.md` form:

$$s = \frac{|v_{enc} - v_{imu}|}{v_{enc} + \epsilon}$$

As coded (`slip_detector_node`; there are no encoders, so the "wheel" speed is the motor model and the "ground" speed is the flow):

$$s = \frac{|v_{model} - v_{flow}|}{|v_{model}| + 0.1}$$

Used only when $|v_{model}| \ge 0.05$ and flow quality is at least 0.3. Low-pass filtered with $\tau_s = 0.5$ s. `traction_loss` is true above 0.25. With no flow the ratio is published as 0.

### 7.5 LiDAR landmark reset

* `checkpoint_correction_node` matches `/scan` against a map of static landmarks (`landmark_map.yaml`) every 0.5 s and publishes `/checkpoint_correction` with id 200. Translation only: heading is never changed. `pose_estimator_node` sets $x, y$ and rejects a jump above 3.5 m.
* The fix is blocked while slipping (`/slip_ratio` at or above 0.25, plus 3 s hold), when the scan plane is tilted more than 2.5 degrees, or when the yaw rate is above 0.3 rad/s. Gain 0.5 per fix.
* **`landmark_map.yaml` is the SIMULATOR arena** and `scan_match_enabled` defaults to true. For the first floor runs, set `scan_match_enabled: false` under `checkpoint_correction_node` (tuning guide section 12), until you survey the real landmarks.
* QR codes are a route cue only (LEFT / RIGHT / STRAIGHT). `CLAUDE.md` 4.B was corrected on 2026-12-06: the pose fix is the LiDAR landmark fix.

---

## 8. Planner summary

`local_planner_node` is a sample-and-score rollout planner (10 Hz). What bring-up needs:

| Item | Value | Source |
|---|---|---|
| Footprint | 0.98 x 0.71 m | `robot_geometry.yaml` |
| Speed limit | $v \le 0.6$ m/s (`max_v`), $\lvert\omega\rvert \le 1.4$ rad/s (`max_w`) | code |
| Horizon | 3 s | code |
| Safety margin | 0.07 m (`safety_margin`) | code |
| Goal tolerance | 0.07 m | code |
| Braking assumed | `max_decel` = 1.2 m/s^2 in code, not overridden by `rover_params.yaml`. `CLAUDE.md` and the tuning guide now say 1.2 too. The old value 0.8 was a stale comment in the code | code |
| Lane cue | `/lane_offset_v2`, soft goal shift only. LiDAR keeps the veto | code |
| Obstacle memory | whole run; a point goes only when the LiDAR sees the spot empty | code |

A rollout is rejected if it cannot stop before contact:

$$d_{stop} = \frac{v^2}{2a}$$

| $v$ (m/s) | $d_{stop}$, $a = 1.2$ (in effect) | $d_{stop}$, $a = 0.8$ (old docs, not used) |
|---|---|---|
| 0.6 | 0.150 m | 0.225 m |
| 0.3 | 0.038 m | 0.056 m |

Measure the real stopping distance (tuning guide section 3d). If the real value is longer than the planner assumes, you get contacts.

`rover_params.yaml` still holds retired `apf_*` values and `max_linear_speed` 1.5 m/s. The rollout planner does not read them. Do not tune them.

The full stack **drives by itself** once `/pose` exists (the state machine takes the first waypoint). On master `task_state_machine_node` has `require_route` default `false`: with no `route_file` it drives the built-in SIMULATOR arena course. Give a `route_file` on the rover (the `real-rover` branch sets `require_route` true, so with no route it logs an ERROR and stays IDLE). Do the first runs with the wheels off the ground.

---

## 9. Software install and build on the Pi

Full step-by-step guides: [SETUP_RASPBERRY_PI.md](SETUP_RASPBERRY_PI.md) and [SETUP_FIRMWARE.md](SETUP_FIRMWARE.md). The short version follows.

Full steps: `docs/real_rover/DEPLOY.md` (real-rover branch: `git show origin/real-rover:docs/real_rover/DEPLOY.md`). Short version:

```bash
bash tools/setup_ros2_jazzy.sh                      # ros-jazzy-ros-base, colcon, rosdep (needs sudo)
sudo usermod -aG dialout $USER                      # log out and in again
sudo cp tools/99-igvc-rover.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/ttyMEGA /dev/ttyRPLIDAR
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

* Do not run `tools/setup_udev_rules.sh` on the Pi: it has the development PC path inside (DEPLOY.md).
* udev rules: `10c4:ea60` (CP2102) to `/dev/ttyRPLIDAR`; `1a86:7523` (CH340 clone Mega) and `2341:0042` (original Mega) to `/dev/ttyMEGA`. If a link is missing: `udevadm info -a -n /dev/ttyUSB0 | grep -E "idVendor|idProduct"`.
* On the `real-rover` branch `igvc_simulation` is skipped by `COLCON_IGNORE`. On `master` the simulation package needs Gazebo; skip it on the Pi.
* Build target: 0 errors. The only known warnings are `-Wpedantic` zero-size array in the `sllidar_ros2` vendor SDK.
* `ROS_DOMAIN_ID`: use one fixed value on the Pi and the laptop, for example `export ROS_DOMAIN_ID=10` (**ASSUMED**, any unused 0 to 101; never 43, which the simulator tests use on the development PC; 77 is used for dry runs). Same subnet, multicast allowed. `ROS_LOCALHOST_ONLY=1` keeps traffic on the Pi.
* Flash the Mega from any PC: `cd firmware/mega_controller && pio run && pio run -t upload`.
* Before each commit in the repo: `python3 tools/validation/validate_workspace.py`.
* Do not enable systemd autostart until section 10 passes.

---

## 10. Step-by-step bring-up procedure

Do the steps IN ORDER. Stop at the first failure. A second person holds the E-stop for every motor test. Steps (a) to (i): wheels OFF the ground.

Every terminal:

```bash
source /opt/ros/jazzy/setup.bash && source ~/igvc-rover-master/install/setup.bash
export ROS_DOMAIN_ID=10      # ASSUMED value, same on every machine
```

Exit codes of the `tools/real/` scripts and of the skill checks: 0 = pass, 1 = fail, 2 = inconclusive (real-rover branch scripts: `git show origin/real-rover:tools/real/<name>.py > /tmp/<name>.py`).

```mermaid
flowchart TD
  A["(a) visual and continuity, power OFF"] --> B["(b) power on, motors disconnected"]
  B --> B2["(b2) logic 5 V and PWM fan-out"]
  B2 --> C["(c) Mega flash and serial link"]
  C --> D["(d) hardware E-stop"]
  D --> D2["(d2) /estop True and clear"]
  D2 --> I["(i) motors per side, wheels up"]
  I --> J["(j) teleop"]
  J --> E["(e) IMU"]
  E --> F["(f) LiDAR"]
  F --> F2["(f2) ultrasonics"]
  F2 --> G["(g) flow sensor"]
  G --> H["(h) cameras"]
  H --> K["(k) calibration, (k2) cameras"]
  K --> H2["(h2) sign and light detection"]
  H2 --> L0["(l0) full stack, no route: IDLE"]
  L0 --> L["(l) PoC tests on the floor"]
```

The step letters are old names; the DO-IN-THIS-ORDER list is in section 10.1. Every PASS below is a bench or floor check. **Nothing in this section has been run on the real rover.** A line "Never ran on hardware" marks a step whose command is tested only in the simulator or in unit tests.

### 10.1 Verify each subsystem: order, command, PASS

Stop at the first FAIL. The detailed text of each step follows in (a) to (l).

| # | Subsystem (step) | Exact command or action | PASS | Hardware status |
|---|---|---|---|---|
| 1 | Power and fuses, no motors (a), (b) | Motor fuses (10 A) OUT. Driver fuses and main fuse in. Multimeter on the bus, the driver `VCC` (polarity first: no reverse protection), the Pi shield. | Bus 12.2 to 13.2 V; driver `VCC` the same; Pi 5.1 V; each rail within 0.1 V; nothing warm in 60 s; no short bus to star ground | Never ran on hardware |
| 2 | Driver 5 V and PWM (b2) | [WIRING_HARNESS.md](WIRING_HARNESS.md) section 8 steps 5 and 6: `5V` pin of the left driver, `/cmd_vel` 0.1 at 10 Hz, scope or meter at the driver `PWM` pin | 20 kHz, clean edges, 0 to 5 V; `5V-DRV` about 5 V (UNVERIFIED); `SLP` 5 V with the switch released | Never ran on hardware |
| 3 | Mega link (c), (e) | `ros2 launch tools/bringup/bench.launch.py`, then `ros2 topic hz /encoder_state`, `ros2 topic hz /imu/data`, `ros2 topic hz /battery_voltage` | `/encoder_state` about 50 Hz (ticks 0, `seq` increases); `/imu/data` about 100 Hz (at least 80); `/battery_voltage` about 5 Hz and within 0.1 V of the multimeter | Never ran on hardware |
| 4 | Hardware E-stop (d) | `ros2 topic echo /encoder_state --field estop` while a slow `/cmd_vel` runs; press the button | All wheels coast to a stop at once; `estop` shows `true` (1); EN-ESTOP below 0.8 V (UNVERIFIED); pin 30 HIGH; Pi and Mega stay on; stays latched after release | Never ran on hardware (firmware compiles; protocol tested with a pseudo-terminal) |
| 5 | `/estop` True and clear (d2) | `ros2 topic echo /estop`; press the button; release; `ros2 topic pub -t 1 -w 1 /estop std_msgs/msg/Bool "{data: false}"` | `/estop` True within 0.5 s of the press and again every 0.5 s while latched; after the release plus `false`, `/estop` goes `false` and `estop` field 0; a `false` while the button is pressed does NOT clear it | Never ran on hardware |
| 6 | Motors per side, wheels up (i), (j) | `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"` and the other 4 rows of the table in (i); then teleop (j) | Each of the 6 wheels turns the right way in all 5 tests; side-only tests move only that side; Ctrl-C or LB released stops the wheels within 0.5 s | Never ran on hardware |
| 7 | LiDAR (f) | `ros2 topic hz /scan` | About 10 Hz; a box 1 m ahead appears ahead, 1 m left appears left | Never ran on hardware |
| 8 | Ultrasonics (f2) | `ros2 topic hz /ultrasonic/fl`; `ros2 topic echo /ultrasonic/fl --field range --once`; repeat for `fr`, `rl`, `rr`, `rear` | All 5 topics publish (about 10 Hz); a flat object 0.30 m in front of one sensor reads 0.30 m within 0.03 m (proposed limit); nothing inside 2.5 m reads `inf` | Never ran on hardware |
| 9 | Top camera and down camera (h) | `ros2 topic hz /camera/image_raw`; with `down_camera:=true`: `ros2 topic hz /camera_down/image_raw` and `/camera_down/image_raw/compressed` | At least 10 Hz each (nominal 15 to 30 Hz top, 15 Hz down); the compressed topic publishes; image shows the expected scene | Never ran on hardware |
| 10 | Camera calibration (k2) | `python3 tools/calibration/camera_intrinsics.py --camera bottom` (then `top`), `python3 tools/calibration/camera_mount.py --camera bottom --board-x 1.00` | RMS reprojection error under 0.5 px; ground error under 2 cm | Tested on synthetic images and in the simulator only |
| 11 | Sign and light detection on real signs (h2) | Tuning GUI, Camera tab (annotated image), real STOP, speed and traffic-light props at 2 to 6 m | Each real sign gets a box with the right class and a true distance within 0.3 m of the tape measure; no box on non-signs; grey rejected boxes explain misses | Never ran on a real sign |
| 12 | Full stack, no route (l0) | Params copy with `require_route: true`; `ros2 launch igvc_bringup rover_bringup.launch.py params_file:=<copy>` | Log `IDLE: no route given`; `ros2 topic echo /cmd_vel --once` shows all zeros; the wheels do not move | Never ran on hardware |
| 13 | Floor tests (l) | Tests A to H of step (l) | Numbers of [REAL_ROVER_TUNING_GUIDE.md](../REAL_ROVER_TUNING_GUIDE.md) section 13 | Never ran on hardware |

### (a) Visual and continuity checks, power OFF

* Purpose: find wiring faults before any power.
* Do:
  1. Battery fuse removed. Compare the wiring with Figures 1, 2, 4, 5, 6, 7.
  2. Multimeter, continuity: battery + to bus is NOT connected to ground (no short between bus and star ground). Each driver `VCC` has its fuse (30 A recommended) and each motor lead its 10 A fuse. The harness is built with the [team procedure](WIRING_HARNESS.md#8-team-build-procedure-power-off-until-step-5) and the [wiring card](WIRING_CARD.md). No Mega pin touches the 12.8 V bus.
  3. E-stop path: with the switch released, EN-ESTOP is at 5V-DRV and Q1 pulls pin 30 LOW; with the switch pressed, EN-ESTOP falls and pin 30 is HIGH. Check with the multimeter, driver power on, motor fuses removed.
  4. Divider: R1 + R2 about 40 k between bus and GND; A1 node about 1/4 of the bus voltage.
  5. Motor leads twisted, 0.1 uF across each motor, signal wires 5 cm from motor leads.
* Pass: no short; the E-stop path opens when pressed.
* If it fails: fix the wiring. Do not power on.

### (b) Power on, motors disconnected

* Purpose: check the rails.
* Do: disconnect the motor leads (or open the drive-rail fuses). Insert the main fuse, close the master switch. Measure with the multimeter.
* Expected: bus 12.2 to 13.2 V (LiFePO4 nominal 12.8 V); driver `5V` pin about 5 V (**UNVERIFIED**); Pi 5.1 V from its battery shield; servo buck 6.0 V (arm off: may stay unconnected).
* Pass: every rail within 0.1 V of the target; nothing warm in 60 s.
* If it fails: switch off at once. Check the buck input fuse and polarity. A Pi that reboots under load: check the battery shield (5 A path) and `usb_max_current_enable`.

### (b2) Logic 5 V and PWM fan-out (no motor power)

* Purpose: the E-stop circuit takes its 5 V from the left driver, and each Mega PWM pin drives ONE driver input.
* Do: the 10 A motor fuses stay OUT. Follow [WIRING_HARNESS.md](WIRING_HARNESS.md) section 8 steps 5 and 6. Measure the `5V` pin of the left driver (about 5 V, **UNVERIFIED**) before the orange wire joins the switch. Never join `5V-DRV` to the Mega 5 V pin.
* Pass: `5V-DRV` about 5 V; `SLP` 5 V with the switch released; PWM at the driver `PWM` pin is 20 kHz with clean edges (pins 5 and 2 left, 6 and 7 right).
* If it fails: shorten the signal lead, or ask the owner about one buffer per side (not in the BOM). Never ran on hardware.

### (c) Mega flash and serial link

```bash
cd firmware/mega_controller && pio run && pio run -t upload
python3 tools/real/check_serial_ports.py        # real-rover branch
```

* Expected: `PASS  Mega: /dev/ttyMEGA -> ...` and `PASS  RPLiDAR: /dev/ttyRPLIDAR -> ...`, exit 0.
* Then start the drivers only (nothing drives):

```bash
ros2 launch tools/bringup/bench.launch.py
```

* Expected: `Connected to Arduino Mega on /dev/ttyMEGA`. Check the bridge frames:

```bash
ros2 topic hz /encoder_state
ros2 topic echo /encoder_state --once
```

* Pass: `/encoder_state` about 50 Hz, `ticks` all 0, `seq` increasing.
* If it fails: `ls -l /dev/ttyMEGA`, group `dialout`, USB cable, baud 115200 on both ends. The bridge retries every 2 s.

### (d) E-stop

Motor battery ON, wheels off the ground. Bench only: if no switch is fitted, jumper pin 30 to GND.

```bash
ros2 topic echo /encoder_state --field estop
python3 tools/real/check_estop.py               # real-rover branch
```

* Expected: `PASS start state`, `PASS latch`, `PASS clear`, exit 0.
* Manual test:
  1. Publish a slow command in a second terminal: `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"`. The wheels turn.
  2. Press the E-stop: all wheels stop at once (the drivers sleep: UNVERIFIED; the Mega also zeroes the PWM, which brakes), `estop` shows `true`. EN-ESTOP reads below 0.8 V (UNVERIFIED limit; the board may have an on-board `SLP` pull-up), pin 30 reads HIGH. If a wheel keeps turning, the `SLP` path does not work on this board: use the relay fallback. The Pi and the Mega stay on.
  3. STOP the publisher (Ctrl-C). Release the switch. `estop` stays `true` (latched).
  4. Clear: `ros2 topic pub -t 1 -w 1 /estop std_msgs/msg/Bool "{data: true}"`, then `ros2 topic pub -t 1 -w 1 /estop std_msgs/msg/Bool "{data: false}"`. (`-w 1` waits for one subscriber; `--once` alone can be lost before discovery.) `estop` goes `false`.
  5. Restart the command publisher: the wheels start again.
* Pass: all five points. Exit code 1 with "stays True": the switch is open or pin 30 is not at GND. Exit 2: no `/encoder_state`.
* Note: the real-rover document `BRINGUP_AND_TEST.md` step 3.3 clears with a single `false`. That does not clear a hardware latch (section 5.2). Use true, then false.
* Test the watchdog too: publish at 10 Hz, then Ctrl-C. The wheels must stop within 0.5 s. Not verified on a board.

### (d2) `/estop` True and the clear procedure

`serial_bridge_node` reads the E-stop byte of Mega frame `0x01` (hardware pin OR software latch) and publishes `/estop` (section 5.4). Run the bench drivers plus the planner and state machine only if the wheels are up and a person holds the button.

```bash
ros2 topic echo /estop                       # terminal 1
ros2 topic echo /encoder_state --field estop # terminal 2
```

1. Press the hardware button. Pass: `/estop` shows `true` within 0.5 s and again about every 0.5 s while it stays latched; the field shows 1. If the planner runs, its log says `E-STOP latched: planner holds` and `/cmd_vel` is zero; the state machine log says `E-STOP: mission paused`.
2. Publish a software `false` while the button is still pressed: `ros2 topic pub -t 1 -w 1 /estop std_msgs/msg/Bool "{data: false}"`. Pass: `/estop` goes back to `true` at once (a software False never lifts a hardware latch).
3. Release the button, then publish `false` again. Pass: `/estop` goes `false`, the field shows 0, the planner log says `E-stop cleared: planner resumes`.
4. Software latch: publish `true`, then `false`. Pass: both are followed; `/estop` ends `false`.
5. Never ran on hardware: unit tests with a pseudo-terminal that plays the Mega (`tests/test_estop_hardware.py`) only. After a clear the Mega drives on the very next `0x10`, so keep the planner stopped when you do not want the mission to resume.

### (e) IMU

```bash
python3 tools/real/check_topic_rates.py --window 5 --only /imu/data /battery_voltage     # real-rover branch
python3 .agents/skills/ros2-troubleshooting/scripts/check_imu_gravity.py --topic /imu/data
ros2 topic echo /imu/data --once
```

* Expected: `/imu/data` about 100 Hz (the script minimum is 80 Hz), `/battery_voltage` about 5 Hz. The gravity check passes: +9.81 on +Z with the rover flat and still. Turn the rover by hand 90 degrees to the left: yaw must increase.
* Note: a 2026-11-29 commit message claims 50 to 70 Hz on a board; `DECISIONS.md` marks that claim unverified (no wired board exists). If you see that rate, the script fails at 80 Hz. Frame `0x20` carries 50 Hz of fresh data anyway (reports are enabled at 20 ms). Record the real rate. Open item (Appendix D).
* Compare `ros2 topic echo /battery_voltage --once` with the multimeter. Set `BATTERY_DIVIDER_RATIO` (section 2.3) if it differs by more than 0.1 V.
* If `/imu/data` is silent: SDA 20 / SCL 21, address `0x4A` or `0x4B`, 5 V tolerance, pull-ups. The Mega sends no IMU frame if the BNO085 is silent for more than 100 ms. It restarts the sensor after 500 ms of silence.

### (f) LiDAR

```bash
python3 tools/real/check_topic_rates.py --window 5 --only /scan
ros2 topic echo /scan --once
```

* Expected: `/scan` about 10 Hz. A box 1 m ahead appears ahead in RViz, a box 1 m left appears left.
* If it fails: `ls -l /dev/ttyRPLIDAR`, baud 460800 (C1/R2). `sllidar_node` logs `code: 80008004` for a missing port and restarts every 2 s. Mirrored scan: fix the mount yaw in the URDF or `inverted`. Self-hits: raise `lidar_self_margin`.

### (f2) Ultrasonic ranges

Five sensors on the top plate (Mega pins 32 to 41, `config.h`; the pin map is the Pi-tested one; frame `0x05`). `serial_bridge_node` publishes `sensor_msgs/Range` on `/ultrasonic/fl`, `/ultrasonic/fr`, `/ultrasonic/rl`, `/ultrasonic/rr` and `/ultrasonic/rear` (`enable_ultrasonic`, default true). The distance is the `range` field in metres; `inf` means no echo within the maximum range (a raw value of 0 mm).

```bash
for n in fl fr rl rr rear; do ros2 topic echo /ultrasonic/$n --field range --once; done
ros2 topic hz /ultrasonic/fl
```

* Pass: all 5 topics publish at about 10 Hz (the Mega sweeps the 5 sensors at 10 Hz). Hold a flat object 0.30 m in front of one sensor at a time: that sensor reads 0.30 m within 0.03 m (proposed limit, not from the repo) and the other four do not. Nothing within 2.5 m: `inf`. Minimum range 0.05 m, maximum 2.5 m, field of view 0.5236 rad (from `robot_geometry.yaml`).
* If a topic is missing: `enable_ultrasonic`, wiring of that TRIG / ECHO pair, `ULTRASONIC_ENABLE` in `config.h`. If a range is always `inf`: ECHO level, the 15 ms echo timeout.
* Mount: set the real positions and directions in the tuning GUI, Geometry tab, group `Ultrasonic mounts` (`ultrasonic_*` keys of `robot_geometry.yaml`; the LiDAR tab draws the 5 cones and the ranges). The model has 4 corner sensors with one inset pair and the rear sensor on the centre line; other positions cannot be expressed (see `TUNING_GUI.md`). The pins 32 to 41 are in `config.h` and in `WIRING_HARNESS.md`; the sensor part is not named in the repo. Never ran on hardware.

### (g) Flow sensor

* Wire it (Figure 6). Turn on the flow in a params copy (section 4.3), set `speed_source` to `flow`, and use `serial_bridge_node` with `enable_flow_vo: true`.
* Check the TX with a scope: 115200 baud, 3.3 V.

```bash
ros2 topic hz /vo_speed
ros2 topic echo /vo_speed --once
python3 tools/real/check_topic_rates.py --window 5 --only /vo_speed
```

* Pass: `/vo_speed` at least 5 Hz (script minimum; nominal sensor 50 Hz, the Mega forwards at most 25 Hz). Push the rover forward by hand: `x` positive. Push it left: `y` positive. `z` (quality) above 0.3 on the competition surface (grass, concrete, shade).
* If the signs are wrong: `flow_sign_x`, `flow_sign_y`, `flow_swap_axes`. If `z` is always 0: `flow_good_status`, the sensor height (above 8 cm), the light (above 60 lux).
* Without a working flow sensor leave the flag off: the speed then comes from the motor model + IMU only, and wheel slip is not detected.

### (h) Cameras (top and down)

* Top camera: a driver that publishes `/camera/image_raw` (CSI `camera_ros` with `ros2 launch igvc_bringup sensors.launch.py enable_camera_driver:=true`, **ASSUMED** to work, not run; or a USB webcam with `v4l2_camera`, also **ASSUMED**).
* Down camera (optional, `down_camera:=true`, second USB webcam, driver `v4l2_camera`, device `down_camera_device`, default `/dev/video_down`): publishes `/camera_down/image_raw`. With `compress_camera:=true` (default on the rover) a republisher makes `/camera/image_annotated/compressed` and `/camera_down/image_raw/compressed`. One job per camera: with `down_camera:=true` the top camera does signs, lights and QR only (`lane_enabled:=false`); the lane comes from the down camera (section 4.4a).

```bash
ros2 topic hz /camera/image_raw
ros2 topic hz /camera_down/image_raw                      # only with down_camera:=true
ros2 topic hz /camera_down/image_raw/compressed
ros2 topic hz /camera/image_annotated/compressed
```

* Pass: at least 10 Hz on each (nominal 15 to 30 Hz top, 15 Hz down, 640 x 360). Look at both images in the tuning GUI (tabs Camera and Down camera): the scene is right way up and in focus; the down camera shows the ground ahead of the nose.
* With ONE camera (`down_camera:=false`, the rover default) set `camera_pitch` 0.08 in `robot_geometry.yaml` (section 4.4a).
* Skip lane, sign and QR tests until the cameras are calibrated (steps (k2), (h2), tuning guide section 9). Never ran on hardware.

### (h2) Sign and light detection on real signs

* Purpose: the OpenCV detector (`sign_detect.py`) was fitted to the simulator and to photo sets, never to a real sign. The camera must be calibrated first (k2).
* Do: put a real STOP sign, a speed-limit sign and a traffic light (red, amber, green lit) at their real height. Open the tuning GUI Camera tab (the annotated image `/camera/image_annotated/compressed`). Move the rover or the props from 6 m down to 1 m.
* Pass: each sign gets a box labelled `STOP`, `SPEED` or `LIGHT <colour>` with a score and a true distance within 0.3 m of the tape measure; the speed digits are right; a lit lamp gets the right colour; no box on non-signs (cones, red objects, shirts). A missed sign shows a grey box `x <reason>`: tune the gate in [REAL_ROVER_TUNING_GUIDE.md](../REAL_ROVER_TUNING_GUIDE.md) section 9b.
* Also check the topic: `ros2 topic echo /speed_limit` after a speed sign, and the log line of `task_state_machine_node` for STOP and RED hold.
* Never ran on a real sign. A pass on photos (`tools/validation/signs/eval_datasets.py`) is a sanity check only.

### (i) Motors, wheels off the ground, per side and direction

Use only the drivers (`bench.launch.py`). Start with the drive fuses in and the wheels in the air.

| Test | Command (publish at 10 Hz) | Expected |
|---|---|---|
| Both forward | `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"` | all 6 wheels forward |
| Both backward | `{linear: {x: -0.1}}` | all 6 wheels backward |
| Right side only, forward | `{linear: {x: 0.1}, angular: {z: 0.306}}` | right 3 wheels at about 0.2 m/s, left 3 stopped |
| Left side only, forward | `{linear: {x: 0.1}, angular: {z: -0.306}}` | left 3 wheels, right stopped |
| Spin left | `{angular: {z: 0.5}}` | left side backward, right side forward (counter-clockwise from above) |

* Pass: every wheel turns the right way. If one side is reversed, swap `MA` and `MB` at that driver (or the leads of its 3 motors); if one wheel is reversed, swap that motor's leads. Never swap the Mega wires (`PWM`, `DIR`). Stop with Ctrl-C and check the 500 ms watchdog.
* If a side does not move: check the 10 A motor fuses, the driver fuse, `SLP` (high), `DIR` and `PWM` at the driver (scope: 20 kHz), `FAULT` LED (undervoltage), `OC` LED and the DIP current limit, `VCC` / `GND`.
* Heat: touch the drivers after 2 minutes. Stop if too hot.

### (j) Teleop

```bash
ros2 launch igvc_bringup teleop.launch.py joy_dev_id:=0
```

* Do NOT run teleop with the full stack: both publish `/cmd_vel`.
* Hold LB (enable). Left stick forward = all wheels forward. Releasing LB or pulling the USB cable must stop the motors within 0.5 s.
* The teleop scale is 1.0 m/s (turbo 1.5 m/s), above the 0.74 m/s top speed (`V_FULL_DUTY_M_S`). The Mega scales both sides down to keep the turn radius, so a full stick is not a "1 m/s" command. Buttons 4 and 5 are **ASSUMED** for your gamepad.
* First on the floor: wheels free, then 2 m of open floor, E-stop in hand.

### (k) Calibration

Follow `docs/REAL_ROVER_TUNING_GUIDE.md`, in its order:

| Step | Item | Tool |
|---|---|---|
| 1 | Geometry (`robot_geometry.yaml`) | tape measure; then `python3 tools/geometry/gen_firmware_geometry.py` and flash |
| 2 | Battery divider | multimeter |
| 3 | Motors: direction, `MOTOR_MIN_DUTY`, motor model, stopping distance | `python3 tools/calibration/motor_calibration.py --confirm straight --speeds 0.1 0.2 0.3 --duration 4` (also `step`, `spin`) |
| 4 | IMU: gravity, 90 degree turns, 5 min drift | `check_imu_gravity.py` |
| 5 | Flow scale `flow_scale_init` | `python3 tools/validation/robust/flow_calib.py real --distance 6.0` (real mode needs only ROS, no Gazebo). Three runs, median |
| 6 | Side slip `icr_x` | 2 m radius circle |
| 7 | 20 m closed loop: error under 0.4 m, heading under 3 degrees | tape |
| 8 | Cameras: intrinsics, mount height and pitch, ground check | `camera_intrinsics.py`, `camera_mount.py` (section (k2), or the Calibration tab of the tuning GUI) |
| 9 to 10 | LiDAR, arm | tuning guide |

`tools/bringup/CALIBRATION.md` still describes encoder-tick procedures (wheel radius from ticks). The rover has no encoders. Use the tuning guide for wheel radius (roll one turn) and track width instead.

### (k2) Camera calibration (both cameras, checkerboard)

Why: the lane estimator turns pixels into metres on the ground with a focal length, a height and a pitch. Today these are ASSUMED values (`robot_geometry.yaml`). A 0.02 rad pitch error moves the tape by about 5 to 10 cm. A real webcam also has lens distortion that bends straight tape at the image edge.

**Board.** Print `docs/bringup/checkerboard_9x6_25mm.pdf` (or the `.png`) on A4 landscape at 100 percent. Never use "fit to page". Stick it on a stiff flat board. Measure one square with a ruler: it must be 25 mm. If not, type the real size in `--square`. (To draw it again: `python3 tools/calibration/make_checkerboard.py`.) The board has 10 x 7 squares = 9 x 6 inner corners.

**Where.** Tuning GUI, tab Calibration, four buttons: `Top camera: intrinsics`, `Bottom camera: intrinsics`, `Top camera: mount`, `Bottom camera: mount`. Each shows the live output and a preview with the detected corners. The same scripts run from an SSH terminal (no display needed; the preview is a PNG file `/tmp/igvc_calib_<camera>_<intrinsics|mount>.png` that you can copy with `scp`). The camera driver must run first (`ros2 topic hz /camera/image_raw`, `/camera_down/image_raw`).

**Step 1. Intrinsics, once per camera and per image size.**

```bash
python3 tools/calibration/camera_intrinsics.py --camera bottom      # then --camera top
```

Hold the board by its white edge. Move it slowly: near and far, to all nine image cells including the corners, tilted left, right, up and down by about 30 degrees each way. Keep it still for a moment at each pose. The script keeps 25 sharp, different views, shows the coverage grid, then calibrates. Press Stop to use the views so far (at least 12).

* Pass: `RMS reprojection error` under 0.5 px (under 1.0 px is usable and saved; over 1.0 px nothing is saved). fx and fy within 3 percent. Image centre near the middle.
* It writes `src/igvc_description/config/camera_bottom_intrinsics.yaml` (`camera_top_intrinsics.yaml` for the top camera; camera_info format) and prints the measured horizontal, vertical and diagonal field of view and the lines to paste into `robot_geometry.yaml` (`camera_down_hfov` for the bottom camera; `camera_hfov` and `camera_focal_px` for the top camera). The top `camera_hfov` is also the Gazebo camera: change it only on the real rover.
* Calibrate at the image size the camera runs at (640 x 360 in the simulator, set the real driver to the same).

**Step 2. Mount (height, pitch), after the intrinsics.** Park the rover on a flat floor, motors off. Lay the board flat on the floor in front of the rover, long side (9 corners) across the rover, centred on the centre line, whole board inside the image. Bottom camera: board centre 0.8 to 1.2 m ahead of the mid-axle point. Top camera: 1.5 m or more, where 25 mm squares are too small: print a bigger board and give `--square`. Measure from the middle of the wheel axles (on the ground) forward to the CENTRE of the corner grid.

```bash
python3 tools/calibration/camera_mount.py --camera bottom --board-x 1.00 [--board-y 0.0]
```

* It prints height, pitch, roll and yaw of the camera against `robot_geometry.yaml`, the lines to paste (`camera_down_z`, `camera_down_pitch`, ...), and the ground check.
* Ground check: the corners of the board are projected onto the floor with the lane estimator's own `GroundProjector`. Pass: mean error under 2 cm. It prints three rows: the yaml values with the ideal pinhole (what runs today), the yaml mount with the calibration, and the measured mount with the calibration.
* Check the result with a tape measure (height within 1 cm) and a phone level (pitch within 0.5 degree). x and y are only as good as your board position.
* Roll and yaw are printed, but the lane projector assumes both are 0. If they are more than 1 to 2 degrees, straighten the camera on its bracket and repeat.

**Step 3. Use it.** Paste the printed lines into `robot_geometry.yaml` (Geometry tab or by hand). Set the lane estimator parameter `down_intrinsics_file` (bottom camera) or `intrinsics_file` (top camera) to the full path of the saved YAML (Parameters tab, node `lane_estimator_node`, then restart the node; launch: `--ros-args -p down_intrinsics_file:=/path`). Empty = off (default): nothing changes until you set it. With the file set, the projection uses the measured focal length and image centre and removes the lens distortion. Then repeat the lane check of the tuning guide (two tape strips 1.76 m apart: `/lane_offset_v2` x about 0).

Not verified on the real cameras. The scripts and maths were tested only with synthetic checkerboard images and in the simulator.

### (l0) Full stack without a route: the rover must stay IDLE

* Purpose: with no route the state machine must not drive the built-in SIMULATOR course. The default of `require_route` is `false` (a simulator course exists), so the real rover must set it.
* Do: put `task_state_machine_node: ros__parameters: require_route: true` in a copy of `rover_params.yaml` (no `route_file`), arms off, wheels up. Start `ros2 launch igvc_bringup rover_bringup.launch.py params_file:=<copy>`.
* Pass: the log shows `IDLE: no route given: set route_file; refusing the built-in simulator course` every 10 s; `ros2 topic echo /cmd_vel --once` shows zero linear and angular; the wheels do not turn for 60 s.
* If the wheels turn: `require_route` is not set for `task_state_machine_node`. Press the E-stop. Never ran on hardware.

### (l) PoC tests on the floor

Setup: tape measure, a person at the E-stop, `/speed_limit` at 0.3 m/s for the first runs:

```bash
ros2 topic pub --once /speed_limit std_msgs/msg/Float32 "{data: 0.3}"
```

Give the state machine a route: add `task_state_machine_node: ros__parameters: route_file: "<path>"` to a copy of `rover_params.yaml` (the `poc_bench_*` routes are for the simulated maps; write your own from measured positions). Start the stack with the arm off (default):

```bash
ros2 launch igvc_bringup rover_bringup.launch.py params_file:=<copy>
```

Set `scan_match_enabled: false` under `checkpoint_correction_node` in the copy until you have a real landmark map. The rover starts at the route origin with the IMU yaw zero.

Numbers come from [REAL_ROVER_TUNING_GUIDE.md](../REAL_ROVER_TUNING_GUIDE.md) section 13 (same list). Set `require_route: true` (step l0) and a route of your own.

| Test | Run | Pass | If it fails |
|---|---|---|---|
| A. Straight run, accurate stop | route (0,0) to (10,0); measure the stop point | stop error under 0.15 m | motor model, flow scale, `icr_x`, stopping distance (tuning guide 3 to 6) |
| B. Ramp and terrain | route over the ramp; watch `/slip_ratio` | no stall, no slide-out, runs on | battery voltage under load, lower `/speed_limit`; flow must be on to see slip |
| C. Static obstacle, avoid and resume | cone in the lane; `ros2 topic echo /obstacle_list --once` | no touch of cone or tape; back to lane centre | `/scan` rate and yaw, footprint, margin |
| C2. Blocked nose, reverse-commit | a barrel in the lane centre, nose gap about 0.1 m, rover standing still | log `reverse-commit:` appears after 1.5 s; the rover reverses straight (at most 1.0 m, 3 tries), then passes on ONE side without touching the barrel or the tape | `rev_commit_*` (tuning guide 11c), rear free room |
| D. Traffic signs | show a STOP sign and a speed sign | correct action within 1 m of the sign | cameras calibrated, step (h2), exposure |
| E. Parking | route ends in a bay; heading on `/target_heading` | position under 0.15 m, heading under 5 degrees | IMU yaw offset, test A, `parking_v_cap` |
| F. Bridge staging | a narrow bridge with ramps (`narrow_zones` set from the survey) | log `narrow staging: begins`; stops within 0.2 m of the staging point, turns to the axis, measures; goes on when the offset is under 0.06 m; no wheel on a curb; at most 2 guard retries | `narrow_stage_*`, `narrow_guard_*` (tuning guide 11b), LiDAR sees the curbs |
| G. Bend speed | a marked bend, `/speed_limit` rising | the body stays inside the tape; no lane loss | `max_lat_accel` (tuning guide 11a) |
| H. E-stop and watchdog on the floor | slow run, press the button | wheels stop at once, `/estop` `true`, planner holds; Ctrl-C of the publisher stops the wheels within 0.5 s | steps (d), (d2) |

Never ran on hardware: all of A to H (the bridge, ramp and bend values come from the simulator).

Record every result in the Record table at the end of the tuning guide. Stop everything with the E-stop, then Ctrl-C. Stop only processes you started.

---

## 11. Troubleshooting

Skill scripts (in the repo and in `~/.claude/skills/ros2-troubleshooting/scripts/`):
* `.agents/skills/ros2-troubleshooting/scripts/check_qos_compat.py --topic /scan`
* `.agents/skills/ros2-troubleshooting/scripts/check_tf_tree.py --no-global --base base_link --sensors lidar_link,imu_link,camera_link` (there is no `map` frame and no `laser_frame`)
* `.agents/skills/ros2-troubleshooting/scripts/check_imu_gravity.py --topic /imu/data`
* `.agents/skills/ros2-troubleshooting/scripts/check_odom_direction.py --topic /odometry/filtered_own` (the default `/odom` does not exist here)

Exit 0 = pass, 1 = fail, 2 = inconclusive. A pass applies only to the property checked.

| Symptom | Likely cause | Check | Fix |
|---|---|---|---|
| `/dev/ttyMEGA` missing | udev rule not installed, other USB ID | `udevadm info -a -n /dev/ttyUSB0` | edit `tools/99-igvc-rover.rules`; replug |
| Permission denied on the port | user not in `dialout` | `groups` | `sudo usermod -aG dialout $USER`; log in again |
| `Could not open Arduino Mega port` loops | cable, port in use, wrong port | `ls -l /dev/ttyMEGA` | fix cable; close the serial monitor |
| `/encoder_state` silent | Mega not flashed or in boot loop | serial monitor | flash again; keep `USE_HW_WDT` 0 |
| No motion, `estop` true | pin 30 HIGH (no switch, or EN-ESTOP low) | multimeter on EN-ESTOP and pin 30 | fit switch; jumper pin 30 to GND (bench only) |
| E-stop does not clear | no True to False edge | `ros2 topic echo /estop` | publish `true`, then `false` (5.2) |
| Rover runs away after E-stop release | the Mega resumes on the next `0x10`, planner resumes with the clear | `ros2 topic echo /cmd_vel` | keep a hand on the button after a clear (5.4) |
| Pose drifts while the button is pressed | `/estop` True not seen by `pose_estimator_node` (bridge not running or link down) | `ros2 topic echo /estop` | check the Mega link; the bridge publishes `/estop` from frame `0x01` (5.4) |
| Wheels stop every 0.5 s | `/cmd_vel` below 2 Hz, or `--once` | `ros2 topic hz /cmd_vel` | publish at 10 Hz |
| One side reversed | `MA`/`MB` or motor leads swapped | test (i) | swap `MA` and `MB` at that driver (never the Mega wires) |
| `/imu/data` missing | BNO085 wiring, address, level | `i2cdetect` on a test bench | wire per Figure 5 |
| `/imu/data` about 50 to 70 Hz | TX frames skipped at link load | `ros2 topic hz /imu/data` | Appendix D item; consider 230400 baud |
| Yaw jumps near steel | magnetometer in the rotation vector | tuning guide 4 | try `IMU_USE_GAME_ROTATION_VECTOR 1` |
| Gravity check fails | IMU mounted rotated | `check_imu_gravity.py` | re-mount; fix URDF rotation |
| `/vo_speed` silent | `enable_flow_vo` false (default) | `ros2 param get /serial_bridge_node enable_flow_vo` | params copy with `true` (4.3) |
| `/vo_speed` z always 0 | `flow_good_status`, height below 8 cm, low light | `ros2 topic echo /vo_speed` | adjust mount, parameters |
| Speed sign inverted | sensor axis | push test | `flow_sign_x` or `flow_swap_axes` |
| `/slip_ratio` always 0 | flow off | as above | enable flow |
| `/battery_voltage` wrong | divider ratio placeholder | multimeter | set `BATTERY_DIVIDER_RATIO` |
| `/scan` silent, `80008004` | LiDAR port or baud | `ls -l /dev/ttyRPLIDAR` | 460800 for C1/R2 |
| Node runs but no data | QoS mismatch (BEST_EFFORT vs RELIABLE) | `check_qos_compat.py --topic /scan` | match the QoS |
| TF errors, no `map` | the stack has only `odom -> base_link` | `check_tf_tree.py --no-global ...` | do not require `map` |
| Odometry backwards | flow sign or IMU yaw sign | `check_odom_direction.py --topic /odometry/filtered_own` | fix sign |
| Rover will not move, planner idle | no waypoints, arm wait | node log | set `route_file`; keep `arm_enabled` false |
| LiDAR fix pulls the pose off | simulator landmark map | log `Checkpoint 200 Reset` | `scan_match_enabled: false` |
| Brown-out of the Pi under motor start | shared rail, weak buck | Pi `vcgencmd get_throttled` | separate buck, caps, thicker wire |
| Battery sag, speed low | LiFePO4 at 10 V cutoff, fuse near limit | `/battery_voltage` | charge; check current |
| Teleop and planner fight | two `/cmd_vel` publishers | `ros2 topic info /cmd_vel --verbose` | stop one |
| Both camera and flow publish `/vo_speed` | `use_camera_speed` and flow on together | `ros2 topic info /vo_speed` | use one publisher only |

---

## 12. Safety checklist and pre-run checklist

### 12.1 Rules

* Two people. One holds the E-stop. Never reach into the wheels while powered.
* First runs: wheels off the ground. The full stack drives alone.
* Keep a speed cap (`/speed_limit` 0.3 m/s) until the stop distance is measured.
* Never use `pkill -f` or `killall` on the rover. Kill only the PIDs you started.
* LiFePO4: charge at 14.6 V CC/CV (set the charger CV to 14.4 to 14.6 V, not 16.8 V). Store and charge in a fire bag.
* After a clear the planner resumes at once (5.4): keep a hand on the button.
* No autostart before all tests pass.
* The rulebook E-stop and beacon rules are unverified (BOM section 7.5).

### 12.2 Pre-run checklist (print this)

| # | Check | Done |
|---|---|---|
| 1 | Battery charged (12.8 V or more at rest), fuse fitted, no loose wire | [ ] |
| 2 | E-stop switch fitted (COM + NC), tested (EN-ESTOP drops low and pin 30 goes HIGH when pressed) | [ ] |
| 3 | Pressing the E-stop makes all wheels coast to a stop (tested with wheels up); EN-ESTOP reads below 0.8 V (UNVERIFIED limit) | [ ] |
| 4 | Mega flashed, `/dev/ttyMEGA` present, `/encoder_state` 50 Hz | [ ] |
| 5 | `/imu/data` live, gravity check passed, yaw sign checked | [ ] |
| 6 | `/scan` 10 Hz, scan orientation checked | [ ] |
| 7 | `/battery_voltage` within 0.1 V of the multimeter | [ ] |
| 8 | `/vo_speed` live with the right signs (if flow is used) | [ ] |
| 9 | All 6 wheels checked in both directions, watchdog tested | [ ] |
| 10 | `arm_enabled` is false; arm servos unpowered | [ ] |
| 11 | Route file and start pose set; `scan_match_enabled` decided | [ ] |
| 12 | `/speed_limit` set; clear floor; person at the E-stop | [ ] |
| 13 | `ROS_DOMAIN_ID` set, one `/cmd_vel` publisher only | [ ] |

---

## 13. Appendices

### Appendix A. Mega pin map (`firmware/mega_controller/include/config.h`, PROPOSED, not bench-verified)

| Pin | Function | Notes |
|---|---|---|
| 0, 1 (Serial0) | USB link to the Pi | 115200 8N1 |
| 2 | LEFT_DIR (left driver `DIR`) | plain digital output, LOW = forward |
| 5 | LEFT_PWM (left driver `PWM`), OC3A | 20 kHz |
| 6 | RIGHT_PWM (right driver `PWM`), OC4A | 20 kHz |
| 7 | RIGHT_DIR (right driver `DIR`) | plain digital output, LOW = forward |
| 18 (TX1) | MTF-02P, not connected | `Serial1` |
| 19 (RX1) | MTF-02P TX through a level shifter | `Serial1`, 115200 (**ASSUMED**) |
| 20 (SDA), 21 (SCL) | BNO085, 100 kHz | `0x4A` / `0x4B` |
| 22 | servo waist | arm, off in PoC |
| 23 | servo shoulder | arm |
| 24 | servo elbow | arm |
| 25 | servo wrist | only with `ARM_HAS_WRIST 1` (real arm: no wrist) |
| 26 | servo gripper | arm |
| 30 | E-stop input, NC to GND, `INPUT_PULLUP` | HIGH = E-stop |
| A0 | grip current (ACS712-style, 2 A per V) | UNVERIFIED sensor |
| A1 | battery divider, ratio 4.0 | placeholder |
| 44 to 46 | lose `analogWrite` (Servo library, Timer5) | keep motor PWM off them |
| 4, 13 | Timer0 (`millis`) | keep motor PWM off them |

### Appendix B. Parameters (values tuned on the real rover)

**No value has been tuned on the real rover yet.** The table shows the current default (sim-derived or placeholder) and an empty "Measured" column. Do not read the defaults as real-rover values.

| Parameter | File | Default | Status | Measured |
|---|---|---|---|---|
| `wheel_radius` | `robot_geometry.yaml` | 0.10 m | UNMEASURED | |
| `track_width` | same | 0.63 m | UNMEASURED | |
| `wheelbase` | same (`rover_params.yaml` says 0.720) | 0.754 m | UNMEASURED | |
| `BATTERY_DIVIDER_RATIO` | `config.h` | 4.0 | placeholder | |
| `MOTOR_MIN_DUTY` | `config.h` | 0.0 | UNMEASURED | |
| `MOTOR_ACCEL_SLEW_PER_S` / `MOTOR_DECEL_SLEW_PER_S` | `config.h` | 1.0 / 2.0 | set 2026-12-17 (smooth starts and stops) | |
| `MICOLINK_BAUD` | `config.h` | 115200 | **ASSUMED** | |
| `IMU_USE_GAME_ROTATION_VECTOR` | `config.h` | 0 | choice | |
| `grip_sensor_v_per_a` | `robot_geometry.yaml` (geometry_gen.h) | 0.185 V/A, zero measured at boot | UNVERIFIED (arm off) | |
| `motor_gain` | `pose_estimator_node` | 1.0 | UNMEASURED | |
| `motor_tau` | same | 0.25 s | UNMEASURED | |
| `motor_turn_k` | same | 0.0 | UNMEASURED | |
| `nominal_voltage` | same | 12.0 V | keep | |
| `use_battery_voltage` | launch | false | set true after divider | |
| `flow_scale_init` | same | 1.0 | UNMEASURED | |
| `flow_q_min`, `flow_sigma`, `flow_model_sigma`, `flow_timeout` | same | 0.3, 0.03, 0.12, 0.3 | defaults | |
| `flow_accel_has_gravity` | same | true | read from code | |
| `icr_x` | same | 0.04 m | Gazebo value | |
| `enable_flow_vo`, `flow_sign_x/y`, `flow_swap_axes`, `flow_height_offset_m`, `flow_good_status`, `flow_pos_x/y` | `serial_bridge_node` | false, 1, 1, false, 0.0, unset, 0, 0 | bench items | |
| `lidar_x`, `lidar_z` | `robot_geometry.yaml` | 0.28, 0.30 m | UNMEASURED | |
| `camera_x`, `camera_z`, `camera_pitch` | same | 0.24, 0.40 m, 0.0 rad (0.08 with one camera) | **ASSUMED** | |
| `camera_focal_px`, `camera_hfov` | same | 453.4 px, 1.229 rad | **ASSUMED** | |
| `max_v`, `max_w` | `local_planner_node` | 0.6, 1.4 | below real top speed? | |
| `safety_margin` | same | 0.07 m | keep | |
| `max_decel` | same | 1.2 m/s^2 | docs corrected to 1.2 (2026-12-06) | |
| `scan_match_enabled` | `checkpoint_correction_node` | true | set false until real map | |
| `start_yaw` | `pose_estimator_node` | 0.0 | set at the venue | |

### Appendix C. List of **ASSUMED** values to confirm

1. Two MD20Amp drivers (one per side; owner decision 2026-12-17). Board pinout, `SLP`, DIP limit, `5V` pin: UNVERIFIED. 22.5 A per driver at max load against 20 A continuous: measure. No logic buck.
2. E-stop hardware wiring: switch in the 5V-DRV to EN-ESTOP (`SLP`) path, 10 k pull-down, NPN inverter to pin 30 (Figure 7); fallback: relay in the battery feed if the board has no `SLP` pin (owner decides).
3. MTF-02P: baud 115200, 3.3 V TX and the level shifter, 5 V supply source, level-shifter reference, sensor pin order, axis signs, mount height and position.
4. Camera: which camera, its driver node, the 78 degree diagonal FOV, mount pitch 0.0 rad (0.08 with one camera), 640 x 360.
5. `ROS_DOMAIN_ID=10` and a free Pi network.
6. `usb_max_current_enable=1` needed when the Pi is fed from the 5 V pins.
7. BNO085: 5 V tolerance of the I2C lines, pull-ups present, breakout power pin.
8. BNO085 reports the accelerometer with gravity (`flow_accel_has_gravity` true).
9. R_IS and L_IS current-sense pins left open.
10. Main fuse 30 A (BOM) vs 40 A (wiring guide), size OPEN; 30 A per driver (RECOMMENDED) and 10 A per motor lead (owner); 10 A servo buck input. Pi shield model.
11. Motor typical current 1.5 A each; IG32 stall current unknown.
12. Gamepad buttons 4 and 5 for teleop.
13. `icr_x` 0.04 m, `max_decel` 1.2, camera extrinsics, footprint: all sim- or CAD-derived.
14. A `v4l2_camera` or `usb_cam` package for a USB webcam.

### Appendix D. Contradictions in the repo

**Status 2026-12-06 (after the doc audit).** The doc sync and the audit fixed items 1 to 7, 9 to 13 in the files named (CLAUDE.md, AGENTS.md, COMMANDS.md, mega_protocol.md, DECISIONS.md, CALIBRATION.md, real-rover branch docs). The list below is kept as history. Still open: item 5 (the launch-file comment is code), item 8 (`wheel_base` 0.720 in `rover_params.yaml` is read by no node in `src/`; the geometry truth is `robot_geometry.yaml` `wheelbase` 0.754), item 14 (IMU rate: 50 to 70 Hz is a 2026-11-29 claim that is not verified; the checker minimum is 80 Hz) and item 15 (`CLAUDE.md` now says USB webcam; the repo still has only the CSI driver launch).

1. (Fixed 2026-12-06: the guide is archived in `archive/2026-12-06/docs/wiring_guide.md`.) It was the ESP32 design (GPIO 18/19/22/23, encoders, MG996R, 40 A fuse, 20 Ah). The firmware config uses Mega pins 5/2/6/7, no encoders, RKI-1248. The Mega is the truth.
2. `CLAUDE.md`: 6 RMCS-5030 with 39,524 CPR encoders, 3 BTS7960, 6 PWM channels, MG996R. INVENTORY and DECISIONS: Rhino IG32, no encoder, 4 BTS7960 modules, 2 PWM pairs.
3. (Fixed 2026-12-06 in `CLAUDE.md` 4.C and the tuning guide.) They said braking 0.8 m/s^2. Code: `max_decel` 1.2.
4. `COMMANDS.md` says `speed_source` default `encoders`. The launch default is `flow`, and the node raises an error for `encoders`.
5. `/vo_speed` "driver not written" (`CLAUDE.md`, launch comment, DECISIONS) vs the written bridge path (`enable_flow_vo`).
6. `mega_protocol.md`: default `IMU_USE_GAME_ROTATION_VECTOR=1`. `config.h`: 0.
7. DECISIONS: Mega protocol "bench-verified 2026-11-29". Firmware README: "not bench-tested".
8. `rover_params.yaml` `wheel_base 0.720` vs `robot_geometry.yaml` `wheelbase 0.754`.
9. (Fixed 2026-12-06.) `CLAUDE.md` 4.B and the topic table described a QR checkpoint reset. The code removed it.
10. `CLAUDE.md` table lists `pose_estimator_node` as subscriber of `/encoder_state`. The code does not subscribe.
11. `tools/bringup/CALIBRATION.md` uses encoder ticks. There are no encoders.
12. Real-rover `BRINGUP_AND_TEST.md` step 3.3: single `false` clears the E-stop. The code needs true, then false.
13. Fuses and battery: wiring guide 40 A / 20 Ah; BOM 30 A / 12 Ah; INVENTORY 12 Ah.
14. IMU rate: `check_topic_rates.py` minimum 80 Hz; a 2026-11-29 commit message claims 50 to 70 Hz on a board (DECISIONS marks it unverified).
15. `CLAUDE.md`: camera "RPi Camera Module 3". INVENTORY: a USB webcam is owned. Only the CSI driver is in the repo.

### Appendix E. What this guide could not confirm

No hardware was available. Not run: the Mega firmware on a board, the 20 kHz PWM, the watchdog, the E-stop, the BNO085 rate, the MTF-02P (baud, signs, levels), the MD20Amp drivers (all of them), the camera, any rover launch. The real-rover scripts were not run. SVG files were checked for valid XML only, not rendered.

### Appendix F. Related documents

* This folder: [README.md](README.md), [SETUP_DEV_PC.md](SETUP_DEV_PC.md), [SETUP_RASPBERRY_PI.md](SETUP_RASPBERRY_PI.md), [SETUP_FIRMWARE.md](SETUP_FIRMWARE.md), [STARTUP_SHUTDOWN.md](STARTUP_SHUTDOWN.md), [WIRING_HARNESS.md](WIRING_HARNESS.md)
* New diagrams: [Figure 10](diagrams/10_full_wiring_schematic.svg), [Figure 11](diagrams/11_mega_pinout.svg), [Figure 12](diagrams/12_ground_star.svg), [Figure 13](diagrams/13_usb_topology.svg)
* [Tuning guide](../REAL_ROVER_TUNING_GUIDE.md)
* [Mega protocol](../mega_protocol.md)
* [Wiring harness (current wiring)](WIRING_HARNESS.md). The old ESP32-era guide is archived: [archive/2026-12-06/docs/wiring_guide.md](../../archive/2026-12-06/docs/wiring_guide.md). Do not wire from it.
* [BOM](../BOM_FINAL.md), [Inventory](../INVENTORY_FINAL.md), [Decisions](../DECISIONS.md), [Commands](../COMMANDS.md), [Architecture](../architecture.md)
* [Mega firmware README](../../firmware/mega_controller/README.md), [config.h](../../firmware/mega_controller/include/config.h)
* [udev rules](../../tools/99-igvc-rover.rules), [bench launch](../../tools/bringup/bench.launch.py), [bring-up kit](../../tools/bringup/README.md)
* [Motor calibration tool](../../tools/calibration/motor_calibration.py), [flow calibration](../../tools/validation/robust/flow_calib.py)
* [Troubleshooting skill](../../.agents/skills/ros2-troubleshooting/SKILL.md)
* real-rover branch only: `docs/real_rover/README.md`, `docs/real_rover/DEPLOY.md`, `docs/real_rover/BRINGUP_AND_TEST.md`, `tools/real/check_serial_ports.py`, `tools/real/check_topic_rates.py`, `tools/real/check_estop.py` (read with `git show origin/real-rover:<path>`)
