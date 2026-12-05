# Subsystem 07: Localization & Sensor Fusion Bringup

## 1. Subsystem Scope
This stage brings together Subsystem 02 (Wheel Encoders) and Subsystem 03 (BNO085 IMU) to validate continuous 50 Hz dead reckoning and event-triggered QR checkpoint resets:
- Continuous Dead-Reckoning (50 Hz):
  - Linear velocity $v = \frac{v_L + v_R}{2}$
  - Heading $\theta = \theta_{\text{IMU}}$ (Sole authority from BNO085 sensor hub)
  - State propagation:
    $$x_{k+1} = x_k + v \cdot \Delta t \cdot \cos(\theta), \quad y_{k+1} = y_k + v \cdot \Delta t \cdot \sin(\theta)$$
- Event-Triggered Checkpoint Reset:
  - When Checkpoint QR code is scanned: $(x, y) \leftarrow (x_{\text{tag}}, y_{\text{tag}})$
  - Heading $\theta$ is preserved to prevent visual noise corruption.
- Real-time Terrain Slip Ratio ($s = \frac{\|v_{enc} - v_{imu}\|}{v_{enc} + \epsilon}$).

---

## 2. How to Bring Up Localization in Isolation

### Step 1: Launch the Localization Fusion Stack
```bash
ros2 launch subsystems/07_localization_fusion/bringup_localization.launch.py
```
This launches:
1. `pose_estimator_node`: Publishes continuous fused `/pose` (`geometry_msgs/msg/PoseStamped`) and TF `odom -> base_link` at 50 Hz.
2. `slip_detector_node`: Publishes `/slip_ratio` at 10 Hz.
3. `checkpoint_correction_node`: Translates `/qr_detection` events into `/checkpoint_correction`.

### Step 2: 5-Meter Tape Measure Calibration
Take the rover outdoors onto grass with a 10m tape measure:
```bash
python3 subsystems/07_localization_fusion/test_odometry_tape.py
```
1. Lay down a 5.00 m straight line with tape on turf.
2. Position the rover at 0.00 m and run the script.
3. Rover drives straight until encoders measure 5.00 m.
4. Measure actual physical distance with tape and enter it into the prompt.
5. The script calculates the exact turf correction factor and writes it to your configuration!

### Step 3: Event-Triggered QR Reset Verification
```bash
python3 subsystems/07_localization_fusion/test_checkpoint_reset.py
```
Injects a synthetic checkpoint observation at $(15.0, 5.0)$ and verifies `/pose` snaps instantly to the checkpoint coordinates without perturbing yaw.

---

## 3. Pass / Fail Criteria
- **Pass**:
  - `/pose` publishes at $50 \pm 5$ Hz without jitter.
  - 5-meter drive error on turf is $< 5\%$ after calibration.
  - QR checkpoint correction snaps position with $< 20$ ms latency.
- **Fail**:
  - Pose position drifts while stationary: IMU velocity integration leak. Ensure $v$ is derived purely from encoder tick delta when rover is stopped.
