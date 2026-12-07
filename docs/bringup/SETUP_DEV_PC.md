# Setup: Development PC (simulator, tests, docs)

Goal: from a clean Ubuntu 24.04 PC to a running Gazebo simulation, a green `validate_workspace.py` and a green `pytest`.

**Status.** The package names in section 3 were checked against the packages installed on the owner's development PC (`dpkg -S`, `dpkg -l`). The steps on a clean PC were NOT run from zero. The repo has no single setup script for a development PC: `tools/setup_ros2_jazzy.sh` installs only `ros-jazzy-ros-base`. Where a step comes from a guess it is marked **ASSUMED**.

Related: [guide index](README.md), [Pi setup](SETUP_RASPBERRY_PI.md), [startup and shutdown](STARTUP_SHUTDOWN.md).

## 1. What you need

| Item | Value | Source |
|---|---|---|
| OS | Ubuntu 24.04 LTS (Noble), Python 3.12 | `CLAUDE.md` section 1 |
| ROS 2 | Jazzy Jalisco | `docs/DECISIONS.md` |
| Simulator | Gazebo Harmonic (`gz sim` 8.x) | `docs/COMMANDS.md`, `docs/DECISIONS.md` |
| CPU / GPU | no GPU code in the repo. A GPU only makes the Gazebo window faster | `CLAUDE.md` Rule A |
| Disk, RAM | not documented (**ASSUMED**: 20 GB free, 8 GB RAM) | |
| Free CPU | run ONE Gazebo suite at a time: parallel simulations starve the CPU and give false failures | `docs/DECISIONS.md` |

## 2. ROS 2 Jazzy

Option A: the repo script. It adds the ROS apt repository and installs `ros-jazzy-ros-base`, `colcon` and `rosdep`. It needs `sudo`. It appends `source /opt/ros/jazzy/setup.bash` to `~/.bashrc` every time you run it, so run it once.

```bash
bash tools/setup_ros2_jazzy.sh
```

Option B: follow the official ROS 2 Jazzy install page for Ubuntu 24.04 (the script does the same steps).

For a development PC use the desktop variant, because the simulator tools use `rviz2` and `tf2_tools`:

```bash
sudo apt install -y ros-jazzy-desktop
```

(`ros-jazzy-desktop` is installed on the owner's PC. That it contains every tool below is **ASSUMED**: step 3 lists the packages by name anyway.)

## 3. Packages the repo uses

Names read from the `package.xml` files and the launch files, and checked with `dpkg -S` on the development PC.

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher ros-jazzy-xacro \
  ros-jazzy-tf2-ros ros-jazzy-tf2-tools ros-jazzy-sensor-msgs-py ros-jazzy-cv-bridge \
  ros-jazzy-rviz2 ros-jazzy-joy ros-jazzy-teleop-twist-joy \
  ros-jazzy-image-transport ros-jazzy-compressed-image-transport \
  ros-jazzy-rosidl-default-generators ros-jazzy-rosidl-default-runtime \
  python3-colcon-common-extensions python3-rosdep python3-pytest \
  python3-numpy python3-opencv python3-yaml python3-serial python3-pyzbar libzbar0 python3-matplotlib \
  g++
```

What each group is for:

| Packages | Used by | Evidence |
|---|---|---|
| `ros-jazzy-ros-gz` (meta package: `ros_gz_sim`, `ros_gz_bridge`, `ros_gz_image`, `ros_gz_interfaces`) and the `ros-jazzy-gz-*-vendor` packages it pulls in | `igvc_simulation/launch/simulation.launch.py` uses `ros_gz_sim` and `ros_gz_bridge` | `dpkg -S` on `ros_gz_sim` and `ros_gz_bridge`; `gz sim --versions` prints 8.x |
| `ros-jazzy-gz-transport-vendor`, `ros-jazzy-gz-msgs-vendor` | the Python modules `gz.transport13` and `gz.msgs10` that `tools/validation/robust/harness.py` imports. They are on `PYTHONPATH` only after you source `/opt/ros/jazzy/setup.bash` | `dpkg -S` on the `gz_transport_vendor` python path |
| `robot_state_publisher`, `joint_state_publisher`, `xacro` | `igvc_description` (URDF) | `package.xml`, launch files |
| `rviz2` | `igvc_description` dependency, `rviz:=true`, `visual_simulation.launch.py` | `package.xml` |
| `joy`, `teleop_twist_joy` | `teleop.launch.py` | launch file |
| `image_transport`, `compressed_image_transport` | `republish` node of the `compress_camera` argument (`exec_depend` of `igvc_bringup` and `igvc_simulation`) | `package.xml`; installed on the development PC (`dpkg -l`) |
| `tf2_tools` | `ros2 run tf2_tools view_frames` (`docs/COMMANDS.md`) | |
| `cv_bridge`, `sensor_msgs_py`, `tf2_ros` | perception and localization nodes | imports, `package.xml` |
| `python3-pyzbar`, `libzbar0` | QR decoding in `camera_node` | `docs/real_rover/DEPLOY.md` (real-rover branch) |
| `python3-matplotlib` | S9 failure report plots (`s9_failure_report.py`) | import in the script |
| `python3-pytest` | `python3 -m pytest` | |
| `g++` | host test of the firmware frame layer (`tests/test_mega_firmware_protocol.py`) | firmware README |

Not installed by apt, not needed for the simulator:
* `ros-jazzy-camera-ros`: CSI camera driver, only for the real rover. Not found on the development PC (**ASSUMED** available for arm64: see the Pi setup).
* `ffmpeg`: not needed. `s9_batch.py` writes its video with OpenCV (`make_video`).

Then initialise rosdep once (only needed for `rosdep install`):

```bash
sudo rosdep init      # skip if /etc/ros/rosdep/sources.list.d/20-default.list exists
rosdep update
```

## 4. Python packages: apt first, pip only if you must

Ubuntu 24.04 marks the system Python as externally managed (`/usr/lib/python3.12/EXTERNALLY-MANAGED` exists on the development PC). A plain `pip install -r requirements.txt` is refused. Use the apt packages in step 3.

`requirements.txt` lists numpy, opencv-python-headless, pyzbar, pyserial, transforms3d, ultralytics, scipy, pyyaml and rich. The header says "for Raspberry Pi 5". Facts from a grep of `src`, `tools` and `tests`:
* `scipy`, `transforms3d`, `ultralytics`, `rich` are NOT imported anywhere in the repo.
* `numpy`, `cv2`, `yaml`, `serial`, `pyzbar` are covered by the apt packages in step 3.
* Do not install `opencv-python-headless` from pip next to `ros-jazzy-cv-bridge`: a second `cv2` can shadow the apt one (**ASSUMED** risk, not tested).

If you still want pip, use a venv with system packages and do not touch the system Python:

```bash
python3 -m venv --system-site-packages ~/igvc-venv && . ~/igvc-venv/bin/activate
pip install -r requirements.txt     # ASSUMED to work; ultralytics is large and unused
```

## 5. Clone and build

```bash
git clone <repo-url> ~/igvc-rover-master && cd ~/igvc-rover-master
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

* The repo uses `~/igvc-rover-master` in its commands (`docs/COMMANDS.md`). Any path works.
* Packages built: `igvc_msgs`, `igvc_description`, `igvc_localization`, `igvc_perception`, `igvc_planning`, `igvc_control`, `igvc_simulation`, `igvc_bringup`, `bno08x_ros2_driver`, `sllidar_ros2`. `sllidar_ros2` shows `-Wpedantic` "zero-size array" warnings from the vendor SDK. They are known.
* One package and the workspace packages it depends on: `colcon build --symlink-install --packages-up-to igvc_planning` (`--packages-select` alone does not build the dependencies, `docs/COMMANDS.md` section 2).
* With `--symlink-install` Python edits need no rebuild. Rebuild after you add a file or node, change `setup.py`, `package.xml`, a `.msg` file, or an installed launch, URDF or world file (`docs/COMMANDS.md` section 2).
* A broken build: `rm -rf build install log && colcon build --symlink-install`.

Every new terminal:

```bash
cd ~/igvc-rover-master
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

## 6. Checks (run these first)

```bash
python3 tools/validation/validate_workspace.py        # static rules, zero errors before every commit
python3 tools/validation/validate_workspace.py --strict-firmware
python3 -m pytest -q tests                            # unit tests
python3 -m pytest -q tests -k flow                    # only tests whose name has "flow"
```

* `validate_workspace.py` is static. It does not start Gazebo.
* Do not run `pytest` while a simulator suite is running on the same PC unless you know the test needs no Gazebo: the suites share domain 43 and the Gazebo lock (`docs/DECISIONS.md`).
* Optional git hook that runs the workspace check on every commit: `cp tools/validation/pre-commit .git/hooks/pre-commit && chmod +x .git/hooks/pre-commit`.

## 7. First simulator run

Full autonomy stack with the Gazebo window (`docs/COMMANDS.md` section 4):

```bash
ros2 launch igvc_simulation simulation.launch.py
```

Launch arguments (`name:=value`), read from `simulation.launch.py`: `gui` (default true), `start_stack` (true), `world_file`, `rviz` (false), `sim_flow` (default TRUE), `arm_enabled` (false), `movers_enabled` (false: moving-obstacle logic off; pass `true` for the mover tests; the robust harness `tools/validation/robust/` reads the environment variable `IGVC_MOVERS_ENABLED`, default `false`), `use_camera_speed` (false), `compress_camera` (false in the simulator), `camera_jpeg_quality` (80).

```bash
ros2 launch igvc_simulation simulation.launch.py gui:=false            # no window
ros2 launch igvc_simulation simulation.launch.py rviz:=true
ros2 launch igvc_simulation simulation.launch.py sim_flow:=false      # no simulated flow sensor
ros2 launch igvc_simulation visual_simulation.launch.py                # RViz cockpit, see docs/VISUAL_SIMULATION_GUIDE.md
```

Open a given arena stage in the 3D window (`--help` lists the stages; `tools/README.md` has the table):

```bash
./tools/run_gazebo_gui.sh stage1
./tools/run_gazebo_gui.sh stage1 --no-stack     # inspect the world, the autonomy does not move the rover
```

If the Gazebo window crashes under a Wayland session, the script sets `QT_QPA_PLATFORM=xcb` for you. `--software-gl` is the last resort (the script notes it can crash on some GPUs).

What you should see (from the code and the docs, not re-measured today): a Gazebo window with the arena, `ros2 node list` showing the stack nodes, `ros2 topic hz /scan` near 10 Hz, `/pose` near 50 Hz. Details and the stop procedure: [STARTUP_SHUTDOWN.md](STARTUP_SHUTDOWN.md).

Stop: `Ctrl+C` in the launch terminal, then check that nothing is left (STARTUP_SHUTDOWN part A.3).

Do not use `ROS_DOMAIN_ID=43` for a manual run. The automatic tests use domain 43 and a Gazebo partition `robust_tests` (`IGVC_TEST_DOMAIN`, `IGVC_GZ_PARTITION`).

## 8. Stage tests, S9 mission and the PoC bench

All scripts are in `tools/validation/robust/`. Each starts and stops its own Gazebo. Run ONE at a time. Source the workspace first.

```bash
python3 tools/validation/robust/s1_navigation.py                        # 12 navigation cases
python3 tools/validation/robust/s1_navigation.py "narrow bridge"       # one case
python3 tools/validation/robust/s6_estop_watchdog.py                    # 500 ms watchdog, E-stop latch
python3 tools/validation/robust/s9_envs.py --check                      # all variant worlds build, no Gazebo
python3 tools/validation/robust/s9_mission.py                           # one full mission, default arena
python3 tools/validation/robust/s9_envs.py --out /tmp/s9_envs e00 e05   # some env variants, headless
python3 tools/validation/robust/s9_envs.py --gui e12                    # watch one env
python3 tools/validation/robust/s9_batch.py e00 e01 --out /tmp/s9_batch # unattended batch with screenshots and video
```

PoC benchmark (6 maps, no arm, no payload zone: the PoC acceptance, `tools/validation/robust/poc_bench.py` docstring):

```bash
python3 tools/sim/poc_maps.py --check                                   # map legality numbers, no Gazebo
python3 tools/validation/robust/poc_bench.py 1 --headless               # map 1, no GUI, no screenshots
python3 tools/validation/robust/poc_bench.py all                        # all 6 maps, GUI and screenshots
python3 tools/validation/robust/poc_bench.py --judge DIR                # judge an old run again, no Gazebo
```

Facts about the PoC bench:
* Default output: `/tmp/claude-1000/poc_bench` (`--out DIR` changes it). The folder name has the owner's user id inside. The script creates the folders itself. Per map: `mN/judge.txt`, plus `summary.txt`. Verdict = all rows PASS.
* It takes the lock `/tmp/claude-1000/gz.lock` itself. The main `README.md` example uses `flock /tmp/gz.lock`, a different file. Callers only exclude each other when they use the SAME lock file: to share the lock with `poc_bench.py`, run other suites under `flock /tmp/claude-1000/gz.lock` (create the folder first on a PC with another user id).
* Before a run it regenerates `src/igvc_simulation/worlds/poc_bench_N.sdf` and `src/igvc_bringup/config/poc_routes/poc_bench_N*.yaml`. That can show up in `git status`.
* The GUI run takes screenshots with `gz service`. It needs `gz` on `PATH` (source the ROS setup files).
* Environment variables for every test: `IGVC_SIM_GUI=1` (show the window), `IGVC_TEST_SPEED_SOURCE=flow`, `IGVC_TEST_DOMAIN`, `IGVC_GZ_PARTITION`, `IGVC_SIM_REALISTIC_NOISE=1` (`docs/COMMANDS.md` section 7).
* A full S9 run takes several minutes per env. Use the short stage tests while you edit.

## 9. Typical edit loop (from `docs/COMMANDS.md` section 11)

1. Edit the file.
2. `colcon build --symlink-install` if the change needs it, then `source install/setup.bash`.
3. `python3 -m pytest -q tests`.
4. Run the one stage test that covers the change.
5. `python3 tools/validation/validate_workspace.py`, then commit.

## 10. Not confirmed

* A run from a clean PC (apt line, build time, disk need).
* That `ros-jazzy-desktop` contains every package of step 3 (the explicit list is safe).
* That the PoC bench and S9 pass on a PC other than the owner's. The harness code has paths with the owner's user id (`/tmp/claude-1000/...`).
