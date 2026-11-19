# Subsystem 04: RPLiDAR 2D Laser Rangefinder Bringup

## 1. Subsystem Scope
This stage brings up the 2D 360° laser rangefinder (RPLiDAR C1 / M1 / R2) and its downstream polar-to-Cartesian Euclidean clustering pipeline. It validates:
- Low-latency USB communication over `/dev/rplidar` (baud rate 460800 for C1/M1/R2, 256000 for A1/A2/A3).
- Continuous 10 Hz `sensor_msgs/msg/LaserScan` generation.
- Configurable scan angle filtering (`min_angle_deg`, `max_angle_deg`, `scan_fov_deg`) to mask out rover chassis components or restrict scan to forward sector.
- Obstacle clustering outputting `igvc_msgs/msg/ObstacleList` on `/obstacle_list`.

---

## 2. Hardware Checklist
| Item | Specification | Notes |
| :--- | :--- | :--- |
| **Port** | `/dev/rplidar` (aliased to `/dev/ttyUSB*`) | 460800 baud default for C1/M1/R2 |
| **Mounting** | 350 mm above ground level | Must clear the 6 wheels and rocker-bogie arms |
| **Field of View** | 360° full circle or forward ±90° sector | Configurable via ROS parameters |
| **Range Limits** | Min 0.15 m, Max 8.0 m | Filters out optical noise from dusty lenses |

---

## 3. How to Bring Up RPLiDAR in Isolation

### Step 1: Launch the Isolated LiDAR Pipeline
Run the bringup launch file with your desired scan angle limits:
```bash
# Full 360-degree scan (default)
ros2 launch subsystems/04_lidar_rplidar/bringup_lidar.launch.py

# Forward 180-degree sector only (-90 deg to +90 deg)
ros2 launch subsystems/04_lidar_rplidar/bringup_lidar.launch.py min_angle_deg:=-90.0 max_angle_deg:=90.0
```

### Step 2: Test Range Measurements & Obstacle Clustering
In a second terminal:
```bash
python3 subsystems/04_lidar_rplidar/test_lidar_ranges.py
```
This utility will:
1. Verify `/scan` arrives at $10.0 \pm 1.0$ Hz.
2. Confirm valid range returns between 0.15 m and 8.0 m.
3. Verify `/obstacle_list` clusters points and outputs Cartesian obstacle coordinates $(x_c, y_c, r)$.
4. Print the distance and angle to the closest detected object.

---

## 4. Pass / Fail Criteria
- **Pass**:
  - Stable 10 Hz `/scan` output without dropped revolutions.
  - An obstacle placed at 1.0 m measures $1.00 \pm 0.05$ m.
  - Angle filtering masks out points behind or outside specified window.
- **Fail**:
  - `Error: cannot open serial port`: Ensure `/dev/rplidar` udev rule is loaded or change `serial_port:=/dev/ttyUSB0`.
  - Zero points detected: Inspect and clean the optical lens with microfiber cloth.
