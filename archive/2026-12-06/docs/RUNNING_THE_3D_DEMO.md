# Running the 3D demo (S1 navigation)

This demo runs the S1 navigation scenario in the Gazebo Harmonic 3D arena and lets you watch the rover drive. It uses three terminals. All results from this setup are simulation only (headless Gazebo); nothing has run on the RPi 5 or on hardware.

## Three-terminal procedure

Terminal 1 starts physics and sensors headless:

```bash
cd ~/igvc-rover-master && source /opt/ros/jazzy/setup.bash && source install/setup.bash && LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe MESA_GL_VERSION_OVERRIDE=3.3 ros2 launch igvc_simulation simulation.launch.py gui:=false start_stack:=false
```

Terminal 2 opens the viewer only:

```bash
QT_QPA_PLATFORM=xcb gz sim -g
```

Terminal 3 runs the stack and the goal:

```bash
cd ~/igvc-rover-master && ./tools/run_s1_visual.sh lane
```

Other modes for terminal 3 are `obstacles`, `turn`, or two numbers `<gx> <gy>` for a goal position:

```bash
cd ~/igvc-rover-master && ./tools/run_s1_visual.sh obstacles
```

```bash
cd ~/igvc-rover-master && ./tools/run_s1_visual.sh turn
```

```bash
cd ~/igvc-rover-master && ./tools/run_s1_visual.sh <gx> <gy>
```

Press Ctrl-C in terminal 3 to stop the nodes.

## Repeat procedure

1. Press Ctrl-C in terminal 3.
2. Reset the rover to the start pose:

```bash
gz service -s /world/igvc_arena/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 --req 'name: "igvc_rover" position {x: 0 y: 0 z: 0.15} orientation {w: 1}'
```

3. Start `run_s1_visual.sh` again in terminal 3.

The pose estimator dead-reckons and does not know about a teleport, so always reset the rover before a new run.

## Duplicate-publisher check

Old nodes from earlier launches on the same ROS domain create duplicate publishers and make the rover behave wrongly. Before a run, check that the `/clock` publisher count is 1:

```bash
source /opt/ros/jazzy/setup.bash
```

```bash
ros2 topic info /clock
```

If the publisher count is more than 1, stop the stale nodes and restart the launch.

## Why headless server plus viewer

- In the first 3D window the LiDAR returned the minimum range on every ray, so the planner thought the rover was boxed in and reversed.
- Headless sensors give valid scans, so physics and sensors run headless in terminal 1.
- The viewer runs alone in terminal 2 and only renders the scene.
