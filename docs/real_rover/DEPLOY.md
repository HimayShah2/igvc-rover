# Deploy on the Raspberry Pi 5

Target: Raspberry Pi 5, Ubuntu 24.04 LTS (aarch64), ROS 2 Jazzy. Nothing here was run on a Pi (ASSUMED to work as written).

## 1. ROS 2 Jazzy

The repo script installs `ros-jazzy-ros-base`, `colcon` and `rosdep` (it needs `sudo`):
```bash
bash tools/setup_ros2_jazzy.sh
```
Or follow the official ROS 2 Jazzy install page for Ubuntu 24.04.

## 2. Packages that the workspace needs

Read from the `package.xml` files, the launch files and the Python imports of the real packages.
```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-base python3-colcon-common-extensions python3-rosdep \
  ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher ros-jazzy-xacro \
  ros-jazzy-tf2-ros ros-jazzy-sensor-msgs-py ros-jazzy-cv-bridge \
  ros-jazzy-joy ros-jazzy-teleop-twist-joy \
  ros-jazzy-image-transport ros-jazzy-image-transport-plugins \
  ros-jazzy-rosidl-default-generators ros-jazzy-rosidl-default-runtime \
  python3-numpy python3-opencv python3-yaml python3-serial python3-pyzbar libzbar0
```
`rover_bringup.launch.py` starts `camera_annotated_compress` (image_transport `republish`) by default (`compress_camera:=true`): the two `image-transport` packages above are needed for it (seen running on the development PC; the apt names on arm64 are ASSUMED).

Optional:
* `ros-jazzy-rviz2`: only for a screen on the Pi or a remote viewer. `igvc_description/package.xml` lists it as a dependency. `colcon build` does not need it. `rosdep install` does. (ASSUMED: the build works without it.)
* `ros-jazzy-camera-ros`: the CSI camera driver (`enable_camera_driver:=true` of `sensors.launch.py`, not forwarded by `rover_bringup.launch.py`). ASSUMED to exist as an apt package for Jazzy on arm64. If it does not, build `camera_ros` from source with `libcamera`. The camera is not bought yet (CLAUDE.md section 1): a USB camera needs another driver node that publishes `/camera/image_raw`.
* `sllidar_ros2` and `bno08x_ros2_driver` are in `src/` (built with the workspace). `bno08x_driver` is the default `imu_source` since 2026-12-15: the BNO085 is wired to the Pi I2C bus 1 (pins 3, 5; `sudo raspi-config` I2C on; check `i2cdetect -y 1` shows 4a), rotation vector WITH magnetometer (owner 2026-12-15), magnetic field published. `serial` (BNO085 on the Mega) needs firmware built with `-DIMU_ENABLE=1`. The MTF-02P is on the Pi UART: add `dtparam=uart0=on` to /boot/firmware/config.txt, reboot, device `/dev/ttyAMA0` (`rover_params.yaml` `flow_port`, `enable_flow_vo` true).
* Pi 5 serial and I2C notes (from the Raspberry Pi and Adafruit docs; NOT yet checked on this Pi):
  * The serial console must NOT run on GPIO14/15, or it corrupts the MTF data: `sudo raspi-config` > Interface > Serial Port: login shell NO, hardware port YES. Check with `pinctrl get 14-15` (both must show the UART function, `TXD0`/`RXD0`) and `cat /proc/cmdline` (no `console=ttyAMA0`).
  * On a Pi 5, `/dev/serial0` points to `ttyAMA10`, the 3-pin debug header. It is NOT the MTF port. Always use `/dev/ttyAMA0`.
  * The Pi I2C hardware handles the BNO085 clock stretching badly (Adafruit). If the `bno08x_driver` log shows timeouts or CRC errors, or `/imu/data` drops below 100 Hz, add `dtparam=i2c_arm_baudrate=400000` to `/boot/firmware/config.txt` and reboot. Then check `i2cdetect -y 1` (4a) and watch the driver log for some minutes. If errors stay, the fallbacks are the `i2c-gpio` overlay or the BNO085 UART interface.
* Mega auto-reset: opening `/dev/ttyMEGA` resets the Mega (DTR). `serial_bridge_node` then waits `mega_boot_wait_s` (2.0 s) before it sends or reads, flushes the boot bytes and re-sends a held software E-stop. Never open the Mega port with a second program while the bridge runs.
* Install only `tools/99-igvc-rover.rules` (Mega, incl. CH340 clones, and the RPLiDAR) and `tools/60-igvc-cameras.rules`.
* `adafruit_bno08x` (pip) is only for `imu_source:=i2c` (not the default). Not needed.
* `ultralytics` and `scipy` in `requirements.txt`: not imported by the real packages (checked by grep). Skip them on the Pi. No CUDA.

Check what rosdep finds missing:
```bash
sudo rosdep init   # once; skip if already done
rosdep update
rosdep install --from-paths src --ignore-src -r -y --skip-keys="igvc_simulation"
```
(`igvc_simulation` is ignored by `COLCON_IGNORE`, so rosdep does not read it either.)

## 3. Serial permissions and udev

The user must be in the `dialout` group:
```bash
sudo usermod -aG dialout $USER     # log out and in again
```
The udev rules are in `tools/99-igvc-rover.rules`. They make:
* `/dev/ttyRPLIDAR` and `/dev/rplidar` for a CP2102 USB-serial chip (10c4:ea60), the RPLiDAR.
* `/dev/ttyMEGA` for a CH340 clone Mega (1a86:7523) or an original Mega 2560 (2341:0042).

Install them (`tools/setup_udev_rules.sh` does the same three commands from its own folder, no fixed path; it needs `sudo`):
```bash
sudo cp tools/99-igvc-rover.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/ttyMEGA /dev/ttyRPLIDAR
```
If a link is missing, read the real IDs with `udevadm info -a -n /dev/ttyUSB0 | grep -E "idVendor|idProduct"` and edit the rule. (ASSUMED: your Mega clone uses one of the two IDs above. `rover_bringup.launch.py` also looks into `/dev/serial/by-id` if `/dev/ttyMEGA` is missing.) The older `tools/bringup/99-igvc-rover.rules` was deleted on 2026-12-16.

### 3b. USB webcams: udev aliases and the `usb_cam` (`mjpeg2rgb`) driver

Hardware tested 2026-12-16: **Owl Lite** (`0c45:6300`, `SN0001`) = TOP (`/dev/video_top`, `/camera/image_raw` for signs/lights/QR); **FINGERS 722** (`32e6:9221`, `20260109002`) = BOTTOM (`/dev/video_down`, `/camera_down/image_raw` for lane/zone tape). The CSI path (`camera_ros`, `enable_camera_driver:=true`) is untouched.

`sensors.launch.py` uses **`ros-jazzy-usb-cam`** with `pixel_format:=mjpeg2rgb` (not `v4l2_camera`):
- `ros-jazzy-v4l2-camera` 0.7.3 crashes on `MJPG` + `output_encoding: 'rgb8'` (`cv_bridge::Exception`).
- Under `YUYV`, Owl Lite has no `640x360` mode and silently falls back to 4:3 `640x480`, which crops left/right FOV (~9.1 Hz).
- With `usb_cam` `mjpeg2rgb`, both cameras deliver true **`640x360 rgb8 @ 15.0 Hz`** with full 16:9 FOV.
- **Brightness pitfall:** `usb_cam` defaults `brightness` to `50`, which severely overexposes both cameras. `sensors.launch.py` explicitly sets `brightness: 0` (Owl Lite) and `brightness: -16` (FINGERS 722).
- On Linux 6.8+, UVC renamed `exposure_auto` / `white_balance_temperature_auto` / `focus_auto` to `auto_exposure` / `white_balance_automatic` / `focus_automatic_continuous`. `usb_cam` prints harmless `unknown control` warnings for the old names and leaves the camera's hardware auto-exposure and auto white balance enabled.

1. Install the driver:
   ```bash
   sudo apt install ros-jazzy-usb-cam v4l-utils ros-jazzy-image-transport-plugins
   ```
2. Install `tools/60-igvc-cameras.rules` (already populated with the Owl Lite and FINGERS 722 IDs/serials):
   ```bash
   sudo cp tools/60-igvc-cameras.rules /etc/udev/rules.d/
   sudo udevadm control --reload-rules && sudo udevadm trigger --subsystem-match=video4linux
   ls -l /dev/video_top /dev/video_down
   v4l2-ctl -d /dev/video_top --list-formats-ext     # the size and rate the camera really offers
   ```
   The user must be in the `video` group (`sudo usermod -aG video $USER`, log in again).
3. Turn the cameras on at launch (all of this is OFF by default):
   ```bash
   # top USB webcam (instead of the CSI camera): usb_cam on /camera/image_raw, device /dev/video_top
   ros2 launch igvc_bringup rover_bringup.launch.py route_file:=... top_camera_usb:=true
   # bottom (lane) webcam: down_camera:=true starts usb_cam on /camera_down/image_raw (device /dev/video_down, argument down_camera_device)
   ros2 launch igvc_bringup rover_bringup.launch.py route_file:=... top_camera_usb:=true down_camera:=true
   ```
   Check: `python3 tools/real/check_topic_rates.py --window 5 --only /camera/image_raw` (and `/camera_down/image_raw`).
   Two USB webcams share the Pi USB bus with the LiDAR and the Mega. Raw 640x360 rgb8 at 15 Hz is about 10 MB/s per camera. Do not run them at 720p.
   NOT run on hardware, and `ros-jazzy-v4l2-camera` is not installed on the development PC: the two driver launch entries were only parsed (`--show-args`, `ros2 launch ... --print`), never started.

## 4. Clone and build

```bash
git clone -b real-rover https://github.com/HimayShah2/igvc-rover.git ~/igvc-rover && cd ~/igvc-rover
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```
Build result on the development PC (x86_64) when this branch was made: 9 packages, 0 errors (a rebuild on 2026-12-06 also finished 9 packages). The warnings seen then: `-Wpedantic` "zero-size array" in the `sllidar_ros2` vendor SDK. A build on the Pi was not done.
`igvc_simulation` is skipped because of `src/igvc_simulation/COLCON_IGNORE`.

Add to `~/.bashrc`:
```bash
source /opt/ros/jazzy/setup.bash
source ~/igvc-rover/install/setup.bash
```

## 5. Mega firmware

Firmware is in `firmware/mega_controller/` (PlatformIO). See [its README](../../firmware/mega_controller/README.md).
```bash
cd firmware/mega_controller && pio run && pio run -t upload
```
Flash from any PC with the Mega on USB. The Pi does not need PlatformIO at run time. The pin map in `include/config.h` is PROPOSED and the firmware is not bench-verified (README of the firmware). Do the wiring check against [the wiring harness guide](../bringup/WIRING_HARNESS.md) first.

## 6. Network and `ROS_DOMAIN_ID`

* One rover on a network: use a fixed domain, for example `export ROS_DOMAIN_ID=10` in `~/.bashrc` on the Pi and on the laptop (ASSUMED value; any 0-101 that nobody else uses). Never use 43 (the simulator test domain on the development PC); 77 is used by the tuning GUI self-test.
* Same subnet for Pi and laptop, UDP multicast allowed (Wi-Fi access points often block it). To keep traffic on the Pi only: `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. (`ROS_LOCALHOST_ONLY=1` still works in Jazzy but prints a deprecation warning, seen on 2026-12-06.)
* Check from the laptop: `ros2 topic list` shows `/scan` when the rover runs.

### 6b. Ubuntu Server on the Pi, GUI on the laptop (Mode A)

The Pi can run Ubuntu Server 24.04 (no desktop, no display). All nodes of the rover stack run headless: `rviz` is off, the camera annotation goes to topics, not windows. Install ROS 2 Jazzy base on the Pi (`ros-jazzy-ros-base`, not desktop) plus the packages in section 2. The tuning GUI (PySide6, `tools/tuning`) runs on the team laptop: this is Mode A in [TUNING_GUI.md section 4b](../bringup/TUNING_GUI.md).
1. Same `ROS_DOMAIN_ID` on both (for example 10, ASSUMED) in `~/.bashrc` on the Pi and the laptop. The laptop needs ROS 2 Jazzy as well (Ubuntu 24.04 laptop) and the sourced `install/setup.bash` of this workspace, because the GUI reads the `igvc_msgs` types.
2. Same subnet, UDP multicast allowed. Wi-Fi access points often block multicast: then use `ROS_STATIC_PEERS` on both sides (laptop: the Pi IP; Pi: the laptop IP). Test with `ros2 multicast receive` on the Pi and `ros2 multicast send` on the laptop.
3. Use the `/compressed` image topics from the laptop: `/camera/image_annotated/compressed` (JPEG, about 0.3 MB/s, `compress_camera` is `true` by default) and `/camera_down/image_raw/compressed` (when `down_camera:=true`). Never view the raw `/camera/image_annotated` over Wi-Fi (about 7 MB/s). The compressed topics need `ros-jazzy-image-transport-plugins` on the Pi (laptop for decode as well).
4. The GUI can start and stop nodes only on the machine where it runs. Start the rover stack on the Pi by ssh (or the systemd unit in section 8), the GUI only for tuning, calibration and viewing.
Status: Mode A over a real network, Pi with Ubuntu Server, and the Wi-Fi bandwidth were NOT tested on hardware. The topics and the compressed copy were measured in the simulator only.

## 7. Start the stack

```bash
ros2 launch igvc_bringup rover_bringup.launch.py route_file:=/home/pi/routes/venue_a.yaml
```
Without `route_file` the state machine stays IDLE (ERROR in the log) and the rover does not move: see [ROUTE_AND_MAP.md](ROUTE_AND_MAP.md).
Arguments seen in `ros2 launch igvc_bringup rover_bringup.launch.py --show-args` on this branch (2026-12-06):
| Argument | Default | Meaning |
|---|---|---|
| `arm_enabled` | `false` | `true` only when the arm is fitted |
| `imu_source` | `bno08x_driver` | `bno08x_driver` (BNO085 on the Pi I2C, default), `i2c` (Python node), `serial` (BNO085 through the Mega, needs `IMU_ENABLE 1` firmware) |
| `speed_source` | `flow` | `flow` or `fused`. There are no wheel encoders. `flow` without a flow sensor runs on the motor model + IMU only |
| `params_file` | `igvc_bringup/config/rover_params.yaml` | node parameters |
| `checkpoint_file` | empty | unused (QR codes only select the route) |
| `route_file` | empty | YAML route for the venue. Required: empty = IDLE |
| `scan_match_enabled` | `false` | LiDAR landmark fix. Only with a surveyed `landmark_map` |
| `landmark_map` | `igvc_bringup/config/landmark_map.yaml` (empty template) | landmark map of the real venue |
| `use_battery_voltage` | `false` | set `true` after the battery divider is measured |
| `use_camera_speed` | `false` | `visual_odometry_node` |
| `movers_enabled` | `true` | moving-obstacle node and the planner mover logic (default on since 2026-12-23). `false` switches it off |
| `down_camera` | `false` | second (bottom) USB webcam for the lane: see section 3b |
| `top_camera_usb` / `top_camera_device` | `false` / `/dev/video_top` | top camera as a USB webcam (v4l2_camera) |
| `down_camera_device` | `/dev/video_down` | device of the bottom camera |

The included launch files add more arguments, and launch arguments are global, so they work on the command line of `rover_bringup.launch.py` too: `enable_lidar` (default `true`, `sllidar_ros2` on `/dev/ttyRPLIDAR`, 460800 baud; `enable_lidar:=false` was run and starts no `sllidar_node`), `enable_camera_driver` (default `false`, `camera_ros`, the CSI camera only), `compress_camera` (default `true`), `camera_jpeg_quality` (default `80`), `use_sim_time` (default `false`) and `rviz`. `rviz` is listed, but `rover_bringup.launch.py` passes `rviz:=false` to `display.launch.py` as a fixed value, so `rviz:=true` has no effect here.

WARNING: the full stack drives the rover by itself as soon as `/pose` exists (the state machine takes the first waypoint). Do the first runs with the wheels off the ground. See `BRINGUP_AND_TEST.md`.

## 8. Autostart with systemd (optional)

Do not enable it before all tests in `BRINGUP_AND_TEST.md` pass. A rover that starts driving at boot is a hazard. Unit text (ASSUMED, not tested; change `User`, paths and domain):
```ini
# /etc/systemd/system/igvc-rover.service
[Unit]
Description=IGVC rover ROS 2 stack
After=network-online.target
Wants=network-online.target

[Service]
User=pi
Environment=ROS_DOMAIN_ID=10
ExecStart=/bin/bash -lc 'source /opt/ros/jazzy/setup.bash && source /home/pi/igvc-rover/install/setup.bash && exec ros2 launch igvc_bringup rover_bringup.launch.py route_file:=/home/pi/routes/venue_a.yaml'
Restart=on-failure
RestartSec=3
KillSignal=SIGINT
TimeoutStopSec=15

[Install]
WantedBy=multi-user.target
```
```bash
sudo systemctl daemon-reload
sudo systemctl enable --now igvc-rover.service    # start now and at boot
journalctl -u igvc-rover.service -f               # logs
sudo systemctl disable --now igvc-rover.service   # undo
```
The Mega stops the motors by itself if no `/cmd_vel` frame comes for 500 ms (watchdog, CLAUDE.md section 5). That is not verified on the board.
