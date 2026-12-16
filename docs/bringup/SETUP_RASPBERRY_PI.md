# Setup: Raspberry Pi 5 (from a blank card to a built workspace)

Goal: a Pi 5 that runs Ubuntu 24.04 and ROS 2 Jazzy, has the rover workspace built, sees the Mega and the RPLiDAR by fixed names, and shares a ROS domain with the laptop.

**Status.** NOTHING in this guide was run on a Pi. The ROS and build steps come from `docs/real_rover/DEPLOY.md` (real-rover branch: `git show origin/real-rover:docs/real_rover/DEPLOY.md`) and from `tools/`. The OS imaging, SSH, time sync and thermal steps are NOT documented in the repo: they are short standard steps, marked **ASSUMED**. The package names are not checked for arm64.

Related: [guide index](README.md), [Mega firmware](SETUP_FIRMWARE.md), [wiring](WIRING_HARNESS.md), [startup and shutdown](STARTUP_SHUTDOWN.md), [bring-up guide](BRINGUP_GUIDE.md) section 9 and 10.

## 1. Target

| Item | Value | Source |
|---|---|---|
| Board | Raspberry Pi 5, 16 GB RAM, aarch64. No CUDA, no GPU code | `CLAUDE.md` section 1 |
| OS | Ubuntu 24.04.5 LTS (Noble), Python 3.12 | `CLAUDE.md` section 1 |
| ROS 2 | Jazzy, `ros-jazzy-*` packages only | `CLAUDE.md` Rule B |
| Branch | `real-rover` (simulation package ignored) | `docs/real_rover/README.md` |
| Rover supply | 5.1 V buck into the Pi 5 V pins | `docs/BOM_FINAL.md` section 6 |

## 2. Image the card (ASSUMED, not documented)

1. On a PC, use Raspberry Pi Imager. Choose Raspberry Pi 5, then Ubuntu Server 24.04 LTS (64-bit). **ASSUMED**: the repo does not say server or desktop. A server image has no display and keeps the CPU free.
2. In the Imager settings set a host name, a user, a password, Wi-Fi if needed, and enable SSH. (Standard Imager feature. **ASSUMED**.)
3. Card size: not documented. A 64 GB A2 card is named in `docs/BOM_FINAL.md` section 7.3 as an estimate (Rs 600, not counted).
4. Put the card in the Pi and power it. For the first boot use the official USB-C supply on the bench, not the rover buck (**ASSUMED**: removes one unknown).

## 3. First boot, network, SSH (ASSUMED)

```bash
ssh <user>@<pi-host-or-ip>
sudo apt update && sudo apt full-upgrade -y
sudo reboot
```

* Use a fixed IP or a host name on the rover network. Same subnet as the laptop (`docs/real_rover/DEPLOY.md` section 6).
* UDP multicast must be allowed. Many Wi-Fi access points block it. If discovery fails between the laptop and the Pi, use a cable or a router with multicast on.

## 4. Pi 5 power settings (ASSUMED, unverified in the repo)

* The BOM feeds the Pi from the 5 V pins. With that, the Pi 5 limits USB current to 600 mA unless `usb_max_current_enable=1` is set in `config.txt`. The BOM marks this unverified. On Ubuntu the file is usually `/boot/firmware/config.txt` (**ASSUMED**). Confirm against the Raspberry Pi documentation before you rely on it.
* The RPLiDAR and the Mega run from the Pi USB (BOM section 6). Check the supply with `vcgencmd get_throttled` (used in the bring-up guide, section 11). If the command is missing: **ASSUMED** to come from an extra package.
* Thermal: `docs/INVENTORY_FINAL.md` lists a Pi 5 active cooler as an item to buy. No temperature limit or fan setting is in the repo.
* Swap: not documented. Nothing in the repo needs it.

## 5. Time sync (ASSUMED)

Not documented in the repo. The nodes use the wall clock (`use_sim_time` is not set in the real launch files, `docs/real_rover/README.md`). Bag files and logs from the Pi and the laptop are easier to compare with equal clocks. Ubuntu runs a time service by default. Check it:

```bash
timedatectl status
```

A rover in a field without internet has no time source. Whether that matters is **ASSUMED** to be unimportant for the PoC (all stamps come from the Pi itself).

## 6. ROS 2 Jazzy

```bash
cd ~ && git clone <repo-url> igvc-rover && cd igvc-rover
git switch real-rover
bash tools/setup_ros2_jazzy.sh          # ros-jazzy-ros-base, colcon, rosdep. Needs sudo
```

Or follow the official ROS 2 Jazzy page for Ubuntu 24.04 (arm64). Then the packages the real workspace needs (`docs/real_rover/DEPLOY.md` section 2, read from the `package.xml` files, the launch files and the imports). `ros-jazzy-image-transport` and `ros-jazzy-compressed-image-transport` are `exec_depend` of `igvc_bringup` since 2026-12-06: `sensors.launch.py` starts the JPEG republisher by default (`compress_camera:=true`); without them that node is expected to fail to start (inferred from the launch file, not run; pass `compress_camera:=false` to skip it). The two package names were checked on the development PC only, not on arm64:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-base python3-colcon-common-extensions python3-rosdep \
  ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher ros-jazzy-xacro \
  ros-jazzy-tf2-ros ros-jazzy-sensor-msgs-py ros-jazzy-cv-bridge \
  ros-jazzy-joy ros-jazzy-teleop-twist-joy \
  ros-jazzy-image-transport ros-jazzy-compressed-image-transport \
  ros-jazzy-rosidl-default-generators ros-jazzy-rosidl-default-runtime \
  python3-numpy python3-opencv python3-yaml python3-serial python3-pyzbar libzbar0
```

Optional:
* `ros-jazzy-rviz2`: only for a screen on the Pi. `igvc_description/package.xml` lists it, so `rosdep install` wants it. `colcon build` does not need it (**ASSUMED**).
* `ros-jazzy-camera-ros` (CSI camera, `docs/camera_recommendations.md`) or `ros-jazzy-v4l2-camera` (USB webcam; also the driver of the second, downward webcam: `sensors.launch.py` `down_camera:=true`). The three driver packages (`camera_ros`, `v4l2_camera`, `usb_cam`) exist in the Jazzy apt index on amd64 (2026-12-06); arm64 is not checked, and `camera_ros` is not installed on the development PC.
* `ultralytics`, `scipy`: not imported by the real packages (grep result in DEPLOY.md). Skip them.
* Do not run `pip install -r requirements.txt` on the system Python: Ubuntu 24.04 refuses it (externally managed).

Check what rosdep finds missing:

```bash
sudo rosdep init       # once
rosdep update
rosdep install --from-paths src --ignore-src -r -y --skip-keys="igvc_simulation"
```

## 7. Serial devices: udev and groups

```bash
sudo usermod -aG dialout $USER           # log out and in again
sudo cp tools/99-igvc-rover.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/ttyMEGA /dev/ttyRPLIDAR
```

The rules (`tools/99-igvc-rover.rules`):

| Device | USB ID | Alias |
|---|---|---|
| RPLiDAR (CP2102) | `10c4:ea60` | `/dev/ttyRPLIDAR`, `/dev/rplidar` |
| Mega clone (CH340) | `1a86:7523` | `/dev/ttyMEGA` |
| Original Mega 2560 | `2341:0042` | `/dev/ttyMEGA` |

* All three rules also set `MODE:="0777"`, so the `dialout` group is a second safety.
* Do NOT run `tools/setup_udev_rules.sh` on the Pi. It copies from `/home/himayspc/igvc-rover-master/...`, a path of the development PC.
* The older `tools/bringup/99-igvc-rover.rules` (placeholder serial) was deleted on 2026-12-16. Install only `tools/99-igvc-rover.rules`.
* If an alias is missing, read the real IDs: `udevadm info -a -n /dev/ttyUSB0 | grep -E "idVendor|idProduct"`, then edit the rule. Your Mega clone using one of the two IDs above is **ASSUMED**. `rover_bringup.launch.py` also looks into `/dev/serial/by-id` when `/dev/ttyMEGA` is missing.
* Check with the real-rover script (needs no ROS): `python3 tools/real/check_serial_ports.py` (on the real-rover branch, exit 0 = both found).

## 8. Build

On the `real-rover` branch `src/igvc_simulation/COLCON_IGNORE` makes colcon skip the simulation package (no Gazebo on the Pi).

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Expected: no errors. The only known warnings are `-Wpedantic` "zero-size array" in the `sllidar_ros2` vendor SDK. A build on the Pi was not done. On the development PC (x86_64) the real-rover branch built 9 packages with 0 errors (`DEPLOY.md`).

If you must build `master` on the Pi: `colcon build --symlink-install --packages-skip igvc_simulation` (**ASSUMED**: no real package depends on it, per `docs/real_rover/README.md`). Prefer `real-rover` (it ignores the simulation package and sets the real-rover parameter defaults). On `master`, `rover_bringup.launch.py` starts no `rviz2` (it passes `rviz:=false` to `display.launch.py`).

Add to `~/.bashrc`:

```bash
source /opt/ros/jazzy/setup.bash
source ~/igvc-rover/install/setup.bash
export ROS_DOMAIN_ID=10
```

Path note: `DEPLOY.md` uses `~/igvc-rover`. The bring-up guide examples use `~/igvc-rover-master`. Use one path and fix every command and the systemd unit to match.

## 9. ROS domain and network

* `export ROS_DOMAIN_ID=10` on the Pi AND on the laptop. The value 10 is **ASSUMED** (any free 0 to 101). Never use 43 (the simulator tests on the development PC). 77 is used for dry runs.
* `ROS_LOCALHOST_ONLY=1` keeps all traffic on the Pi. Jazzy also knows `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.
* Check from the laptop with the rover running: `ros2 topic list` shows `/scan`.

## 10. Smoke test (no motion)

Wheels off the ground, motor battery OFF, Mega on USB:

```bash
python3 tools/real/check_serial_ports.py          # real-rover branch
ros2 launch tools/bringup/bench.launch.py         # drivers only, nothing drives
```

In a second terminal: `ros2 topic hz /encoder_state` (about 50 Hz) and `ros2 topic hz /scan` (about 10 Hz). Full steps: bring-up guide section 10.

## 11. Autostart with systemd (optional, not before every test passes)

A rover that starts driving at boot is a hazard: the full stack drives by itself as soon as `/pose` exists. Do not enable this before section 10 of the bring-up guide passes. The unit below is from `DEPLOY.md` section 8 (**ASSUMED**, never tested). Change `User`, the path and the domain.

```ini
# /etc/systemd/system/igvc-rover.service
[Unit]
Description=IGVC rover ROS 2 stack
After=network-online.target
Wants=network-online.target

[Service]
User=pi
Environment=ROS_DOMAIN_ID=10
ExecStart=/bin/bash -lc 'source /opt/ros/jazzy/setup.bash && source /home/pi/igvc-rover/install/setup.bash && exec ros2 launch igvc_bringup rover_bringup.launch.py'
Restart=on-failure
RestartSec=3
KillSignal=SIGINT
TimeoutStopSec=15

[Install]
WantedBy=multi-user.target
```

```bash
sudo systemctl daemon-reload
sudo systemctl enable --now igvc-rover.service
journalctl -u igvc-rover.service -f
sudo systemctl disable --now igvc-rover.service
```

* `DEPLOY.md` uses `User=pi`. An Ubuntu image has the user you chose in the Imager. The user must be in `dialout` (or rely on the rule mode 0777).
* `Restart=on-failure` restarts the stack after a crash, which re-arms the planner. Think before you use it near people. **ASSUMED** to be acceptable only with the E-stop within reach.
* The Mega stops the motors by itself after 500 ms without `/cmd_vel` (watchdog, not verified on a board).

## 12. Not confirmed

* Every command on a Pi. The arm64 package names.
* Imaging, SSH, time sync, `config.txt` path and thermal limits (not in the repo).
* That the Mega clone uses one of the two USB IDs in the rule.
