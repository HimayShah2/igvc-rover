# Camera Recommendations for RPi 5 — IGVC Rover

## Requirements
- **Minimum resolution**: 640×480 (competition doesn't need 4K)
- **Minimum FPS**: 15 fps (target 30 fps for QR detection reliability)
- **Field of View**: >60° horizontal (wider = better for decision zone signs)
- **Interface**: USB 2.0/3.0 or RPi CSI-2 (via ribbon cable)
- **Budget**: ₹500 – ₹3,000

## Recommended Options (Ranked)

### Option 1: Raspberry Pi Camera Module 3 (CSI-2) ⭐ RECOMMENDED
- **Price**: ₹2,500 – ₹3,500
- **Resolution**: 11.9 MP (4608×2592), 1080p video
- **FPS**: 30fps at 1080p, 120fps at 720p
- **FoV**: 66° (standard) or 102° (wide)
- **Autofocus**: Yes (HDR support)
- **Why**: Native CSI-2 = zero CPU overhead for capture, excellent Linux/ROS support, `libcamera` stack on RPi 5 is mature
- **ROS driver**: `camera_ros` package (uses libcamera), or `v4l2_camera`
- **Buy wide version**: 102° FoV is better for decision zone signs

### Option 2: Raspberry Pi Camera Module 2 (CSI-2)
- **Price**: ₹1,800 – ₹2,500
- **Resolution**: 8 MP (3280×2464)
- **FPS**: 30fps at 1080p
- **FoV**: 62.2°
- **Autofocus**: No (fixed focus)
- **Why**: Cheaper, well-tested, same CSI-2 benefits
- **Caveat**: Fixed focus — might blur at very close QR reads (<15cm)

### Option 3: Logitech C270 (USB)
- **Price**: ₹800 – ₹1,200
- **Resolution**: 720p
- **FPS**: 30fps
- **FoV**: 60°
- **Why**: Cheapest reliable option, USB plug-and-play, well-supported by `v4l2_camera`
- **Caveat**: Lower resolution, USB bandwidth shared with the LiDAR and the Mega

### Option 4: Logitech C920/C922 (USB)
- **Price**: ₹5,000 – ₹7,000
- **Resolution**: 1080p
- **FPS**: 30fps at 1080p
- **FoV**: 78°
- **Why**: Best USB webcam, wide FoV, good autofocus
- **Caveat**: Overkill for competition, expensive

## Decision Matrix

| Feature | RPi Cam 3 Wide | RPi Cam 2 | Logitech C270 | Logitech C920 |
|---------|---------------|-----------|---------------|---------------|
| Price (₹) | 3,000 | 2,000 | 1,000 | 6,000 |
| FoV | 102° | 62° | 60° | 78° |
| CPU overhead | Low (CSI) | Low (CSI) | Medium (USB) | Medium (USB) |
| Autofocus | Yes | No | No | Yes |
| ROS support | Good | Excellent | Excellent | Good |
| **Score** | **9/10** | **7/10** | **6/10** | **7/10** |

## Recommendation
**Buy the RPi Camera Module 3 (Wide)** — the 102° FoV is critical for seeing decision zone signs without having to rotate, and CSI-2 frees up USB bandwidth for the LiDAR and the Mega. The autofocus handles both QR codes at close range and signs at 2-3m distance.

If budget is very tight, the **Logitech C270** at ₹1,000 is a functional fallback.

## ROS 2 Driver Setup (for RPi Camera Module 3)

```bash
# Install camera_ros package (uses libcamera)
sudo apt install ros-jazzy-camera-ros

# Or use v4l2_camera
sudo apt install ros-jazzy-v4l2-camera

# Test
ros2 run camera_ros camera_node
ros2 topic echo /camera/image_raw
```

## ROS 2 Driver Setup (for USB Webcam)

```bash
# Install v4l2_camera
sudo apt install ros-jazzy-v4l2-camera

# Launch
ros2 run v4l2_camera v4l2_camera_node --ros-args -p video_device:="/dev/video0"
```

> **Status 2026-12-06.** This is a 2026-11 recommendation. The camera actually in the 2026-12-01 quotation is a FINGERS 722 USB webcam (720p, field of view NOT published; see `docs/INVENTORY_FINAL.md`). The RPi Camera Module 3 Wide is not bought. A USB webcam needs a driver (`v4l2_camera` or `usb_cam`): the repo has the CSI launch (`camera_ros`, `enable_camera_driver`) and the USB launch for the top camera (`top_camera_usb`, `v4l2_camera`; not run on hardware). Measure the real field of view before changing `camera_hfov` in `robot_geometry.yaml`.

> **Checked 2026-12-06 (doc audit).** `apt-cache policy` on the development PC (amd64) lists `ros-jazzy-camera-ros` 0.8.1, `ros-jazzy-v4l2-camera` 0.7.3 and `ros-jazzy-usb-cam` 0.8.1: the three driver packages exist for Jazzy. Not checked: arm64 (the Pi), and that any of them works with the FINGERS 722. The prices, fields of view, resolutions and scores above are retail-listing figures from the 2026-11 recommendation, not measurements and not repo facts.
