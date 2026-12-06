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
* `sllidar_ros2` and `bno08x_ros2_driver` are in `src/` (built with the workspace). `bno08x_driver` is only used with `imu_source:=bno08x_driver`. The default is `serial` (BNO085 on the Mega).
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
If a link is missing, read the real IDs with `udevadm info -a -n /dev/ttyUSB0 | grep -E "idVendor|idProduct"` and edit the rule. (ASSUMED: your Mega clone uses one of the two IDs above. `rover_bringup.launch.py` also looks into `/dev/serial/by-id` if `/dev/ttyMEGA` is missing.) `tools/bringup/99-igvc-rover.rules` is an older rule file with a placeholder serial number: not needed.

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

## 7. Start the stack

```bash
ros2 launch igvc_bringup rover_bringup.launch.py route_file:=/home/pi/routes/venue_a.yaml
```
Without `route_file` the state machine stays IDLE (ERROR in the log) and the rover does not move: see [ROUTE_AND_MAP.md](ROUTE_AND_MAP.md).
Arguments seen in `ros2 launch igvc_bringup rover_bringup.launch.py --show-args` on this branch (2026-12-06):
| Argument | Default | Meaning |
|---|---|---|
| `arm_enabled` | `false` | `true` only when the arm is fitted |
| `imu_source` | `serial` | `serial` (BNO085 through the Mega), `bno08x_driver`, `i2c` |
| `speed_source` | `flow` | `flow` or `fused`. There are no wheel encoders. `flow` without a flow sensor runs on the motor model + IMU only |
| `params_file` | `igvc_bringup/config/rover_params.yaml` | node parameters |
| `checkpoint_file` | empty | unused (QR codes only select the route) |
| `route_file` | empty | YAML route for the venue. Required: empty = IDLE |
| `scan_match_enabled` | `false` | LiDAR landmark fix. Only with a surveyed `landmark_map` |
| `landmark_map` | `igvc_bringup/config/landmark_map.yaml` (empty template) | landmark map of the real venue |
| `use_battery_voltage` | `false` | set `true` after the battery divider is measured |
| `use_camera_speed` | `false` | `visual_odometry_node` |

The included launch files add more arguments, and launch arguments are global, so they work on the command line of `rover_bringup.launch.py` too: `enable_lidar` (default `true`, `sllidar_ros2` on `/dev/ttyRPLIDAR`, 460800 baud; `enable_lidar:=false` was run and starts no `sllidar_node`), `enable_camera_driver` (default `false`, `camera_ros`), `compress_camera` (default `true`), `camera_jpeg_quality` (default `80`), `use_sim_time` (default `false`) and `rviz`. `rviz` is listed, but `rover_bringup.launch.py` passes `rviz:=false` to `display.launch.py` as a fixed value, so `rviz:=true` has no effect here.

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
