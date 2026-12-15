# Deploy day checklist (real rover, branch `real-rover`)

One page, in order. Each step links to the full procedure. Tick each box. Stop at the first step that fails and fix it before you go on.
Status of this branch: all code was tested in the simulator and in unit tests only. **Nothing has run on the real rover yet.** Treat every value marked ASSUMED or UNMEASURED as a guess until you measure it.

## A. Before you leave (laptop + Pi)

- [ ] Pi 5: Ubuntu Server 24.04 (64-bit), ROS 2 Jazzy base, workspace packages: [DEPLOY.md sections 1-2](DEPLOY.md).
- [ ] Laptop: Ubuntu 24.04 + ROS 2 Jazzy + this repo built (the tuning GUI runs here, Mode A): [DEPLOY.md 6b](DEPLOY.md).
- [ ] `git clone -b real-rover ...`, `colcon build --symlink-install` on the Pi and on the laptop: [DEPLOY.md section 4](DEPLOY.md). Expect 0 errors (`igvc_simulation` is skipped).
- [ ] Shortcut for the two items above and below: `bash tools/real/install_rover.sh` (packages incl. v4l2_camera, udev, groups, build, `~/.bashrc`). Then `rover_help`.
- [ ] Same `ROS_DOMAIN_ID` (for example 10) in `~/.bashrc` on both. Your own router or phone hotspot (multicast must work).
- [ ] Mega firmware flashed: [DEPLOY.md section 5](DEPLOY.md).
- [ ] Print `docs/bringup/checkerboard_9x6_25mm.pdf` at 100 %. Measure one square: 25 mm. Stick it on a flat board. For the top camera a larger board (50 mm squares) works better beyond 1.5 m.
- [ ] Route file for the venue written: [ROUTE_AND_MAP.md](ROUTE_AND_MAP.md). Without `route_file` the rover stays IDLE (safe, but it will not drive).

## B. At the venue: hardware (power off first)

- [ ] Wiring check against [WIRING_HARNESS.md](../bringup/WIRING_HARNESS.md). Separate servo rail is not needed (arm off for the PoC).
- [ ] Two USB webcams: mark TOP (signs, lights, QR) and BOTTOM (lane). Bottom camera at the front, about 0.30 m high, about 35 deg down (ASSUMED mount; calibration measures the real one).
- [ ] udev aliases `/dev/video_top`, `/dev/video_down`, `/dev/rplidar`, Mega port: [DEPLOY.md 3 and 3b](DEPLOY.md). Check with `ls -l /dev/video_* /dev/rplidar`.
- [ ] Wheels OFF the ground for every first test.

## C. Bring-up tests (wheels off the ground)

Follow [BRINGUP_AND_TEST.md](BRINGUP_AND_TEST.md) sections 0-7 in order:
- [ ] Hardware E-stop press and release (section 1). After a press: release the switch, then `ros2 topic pub --once /estop std_msgs/msg/Bool "{data: false}"`. A software `false` cannot clear a hardware latch. Keep a hand on the switch: the rover moves again at once after a clear.
- [ ] Bridge, IMU, battery (section 2): `ros2 topic hz /imu/data` about 100 Hz.
- [ ] E-stop round trip (section 3): `/estop` goes `true` when the switch is pressed.
- [ ] LiDAR (section 4): `ros2 topic hz /scan` about 10 Hz.
- [ ] LOOK AT THE FIELD FIRST. No guide line is painted on the 2026 map: keep `lane_enabled:=false` (the default) and `down_camera:=false`. If the boxes (NAV STOP, PARK) have a clear painted border, set `zone_detect:=true` and tune the colour in the GUI (or `learn_colour` service, [ROUTE_AND_MAP.md section 6](ROUTE_AND_MAP.md)); the bottom camera then runs for zone edges only.
- [ ] Route and map: `route_file:=tools/real/routes/competition_2026_route.yaml map_file:=tools/real/routes/competition_2026_map.yaml` (ASSUMED from the drawing: walk the field with a tape measure and fix the numbers). Rover on the START centre facing +x.
- [ ] On site, measure the zones with a tape (START, NAV STOP, ramp, uneven patch, static box, PARK, field edges) and edit the route and the map YAML to the real numbers. If the field differs a lot from the drawing, run with `map_file:=none` (the value `none`, also `off`, turns the soft walls AND the boundary off: the planner then uses waypoints + LiDAR + ultrasonics only).
- [ ] Start offset: if the rover is not on the START box centre, measure where it is (tape, route frame, +x ahead, +y left) and pass `start_x:=<m> start_y:=<m> start_yaw:=<rad>` (default 0 0 0). They set the initial pose, so the route and the map stay correct. `rover_start` reads `IGVC_START_X`, `IGVC_START_Y`, `IGVC_START_YAW`.
- [ ] Top camera device: use `/dev/video_top` only after the udev alias exists (`ls -l /dev/video_top`; the rules from the Pi have NO video alias, see `tools/99-igvc-rover.rules`), else `top_camera_device:=/dev/v4l/by-id/usb-...-video-index0`.
- [ ] Cameras (section 5): `top_camera_usb:=true down_camera:=true`; `ros2 topic hz /camera/image_raw` and `/camera_down/image_raw`. In the GUI: the camera views (compressed topics only over Wi-Fi).
- [ ] Camera calibration, both cameras (section 5c, GUI Calibration tab): intrinsics RMS under 0.5 px, mount ground error under 2 cm. Paste the printed values into `robot_geometry.yaml`, set `down_intrinsics_file`, rebuild/restart.
- [ ] Sign and light colours on the real signs in the real light (section 5d): watch the annotated camera view in the GUI; tune `sign_red_min_val`, `light_*`. Real-photo tests show weak digit reading (20/30/50): check the speed signs here.
- [ ] Teleop (section 6), then the full stack with NO route (section 7): node list, `/pose` 50 Hz, the rover must NOT move.

## D. Floor tests (one person at the E-stop)

[BRINGUP_AND_TEST.md section 9](BRINGUP_AND_TEST.md), low speed first (`/speed_limit` 0.3):
- [ ] A. Straight run and stop accuracy.
- [ ] B. Ramp / bridge: the rover stops at a staging point about 1.2 m before the ramp, turns to face it, measures for up to 4 s, then drives straight up. It cannot steer on the ramp: if it is off-centre, press E-stop and re-place it.
- [ ] C. Static obstacle: passes without touching cone or tape. When the nose is blocked it reverses about 0.7 m first (log `reverse-commit:`).
- [ ] D. Traffic signs: STOP halt, speed limit on `/speed_limit`, red light hold / green resume. A red hold ends after 60 s without green; red is then ignored for 20 s.
- [ ] E. Parking bays.

## E. PoC run settings (defaults on this branch)

`arm_enabled false`, `movers_enabled false`, `scan_match_enabled false` (no landmark fix: the pose drifts; nothing corrects it during a run), `down_camera false` (set `true` once the bottom camera is fitted and calibrated), `top_camera_usb false` (set `true` for the USB top webcam), `compress_camera true`, `speed_source flow`.
Start: `ros2 launch igvc_bringup rover_bringup.launch.py route_file:=<route.yaml> top_camera_usb:=true down_camera:=true` (on the Pi, over ssh). What it starts: [LAUNCH_TREE.md](LAUNCH_TREE.md). GUI on the laptop for viewing and tuning only.

## F. Known limits (from the simulator)

- The LiDAR (0.15 m high) sees the 8 cm bridge curbs only on flat ground, not on the ramp or deck.
- Turning on a ramp does not work; all lateral correction happens before the ramp.
- Sign detection is tuned on the simulator; real photos: STOP found about 80 %, speed digits 34-43 %. Tune on the real signs.
- No wheel encoders: speed comes from the flow sensor + IMU (+ motor model). `enable_flow_vo` is off until the flow sensor axes are bench-checked.
