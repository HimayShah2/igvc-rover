# Subsystem 05: Camera Vision & Perception Bringup

## 1. Subsystem Scope
This stage brings up the camera hardware (CSI-2 or USB webcam) and the OpenCV-based computer vision perception stack:
- Direct raw video stream on `/camera/image_raw` (15–30 Hz, 640×480).
- White boundary line segmentation (adaptive thresholding & CLAHE for sun/shadow resilience).
- Inverse Perspective Mapping (IPM / Homography) to convert perspective lane pixels to metric ground coordinates.
- Pothole detection (dark elliptical contour detection).
- Traffic sign recognition (STOP, Turn Left, Turn Right, Speed Limits, Parking, Traffic Lights).
- QR code checkpoint decoding on `/qr_detection`.

---

## 2. Hardware Setup & Optical Alignment
| Specification | Recommendation |
| :--- | :--- |
| **Sensor Interface** | Raspberry Pi Camera Module 3 Wide (CSI-2 connector) |
| **Field of View** | 102° diagonal Wide Angle (captures both left & right course lines simultaneously) |
| **Mounting Height** | 450 mm above ground level |
| **Pitch Angle** | Tilted downward $25^\circ$ toward ground plane |
| **Resolution** | $640 \times 480$ @ 20–30 FPS (optimal for 4-core Cortex-A76 CPU) |

---

## 3. How to Bring Up Camera Vision in Isolation

### Step 1: Launch the Camera & Perception Node
```bash
ros2 launch subsystems/05_camera_vision/bringup_camera.launch.py
```
This runs the camera driver and `camera_node`. It publishes the annotated debug feed to `/camera/image_annotated`.

### Step 2: Validate Stream Rate & Perception Topics
In a second terminal:
```bash
python3 subsystems/05_camera_vision/test_camera_stream.py
```
Validates:
1. Frame rate on `/camera/image_raw` is $\ge 15$ FPS.
2. QR decoding latency is $< 100$ ms.
3. Traffic signs trigger cleanly with consensus verification.

### Step 3: Interactive Sunlight & Shadow HSV Tuner
Take the rover outdoors under direct sunlight and run:
```bash
python3 subsystems/05_camera_vision/tune_color_thresholds.py
```
This opens interactive GUI sliders to calibrate white-line and pothole HSV parameters against real grass texture and harsh cast shadows.

---

## 4. Pass / Fail Criteria
- **Pass**:
  - Stable frame rate $\ge 15$ FPS with $< 40\%$ CPU utilization across the 4 cores.
  - White lines detected cleanly under midday sun and tree shadows.
  - QR code decoded within 0.1s when placed within 1.5 meters of camera.
- **Fail**:
  - Frame rate $< 8$ FPS: Reduce resolution from 1080p to $640 \times 480$.
  - False pothole detection on shadows: Tune morphological kernel and minimum contour circularity in `tune_color_thresholds.py`.
