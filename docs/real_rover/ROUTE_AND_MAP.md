# Route and landmark map for the real rover

The simulator course must never drive the real rover. On this branch `task_state_machine_node` has `require_route: true`.
With no route it logs `no route given: set route_file; refusing the built-in simulator course`, stays IDLE, publishes no waypoint and sends a zero `/cmd_vel`.
The LiDAR landmark fix is OFF (`scan_match_enabled` false) and `config/landmark_map.yaml` is an empty template.

## 1. Frame

* Origin: the rover `base_link` at the start line. +x = the rover heading at the start, +y = left (REP 103). Units: metres.
* Put the rover on the start line before launch. The IMU yaw is zeroed at start (`yaw_tare_at_start`, `start_yaw` 0).
* Measure every point with a tape measure from the start line, in this frame. Odometry drifts: place waypoints on the lane, not far off it.

## 2. Route file format

A YAML file. The key `waypoints` holds a list. Each entry is `[x, y, "description"]`. The code (`task_state_machine_node`, parameter `route_file`) reads exactly this: `float(x)`, `float(y)`, `str(description)`.

```yaml
waypoints:
  - [2.0, 0.0, "Leg 1"]
  - [6.0, 0.0, "Leg 2 turn left"]
  - [6.0, 4.0, "Bridge Entry"]
  - [12.0, 4.0, "Decision Zone Entry"]
  - [16.0, 1.0, "Parking Approach 1 yaw=-90"]
  - [16.0, -1.0, "Parking Bay 1 yaw=-90"]
  - [16.0, -3.0, "Parking Exit 1"]
  - [0.0, 0.0, "CP0: Return Home Origin"]
```

The description is plain text, but the node looks for these words in it. Use them only when you mean them:

| Word in the description | Effect |
|---|---|
| `Bridge Entry`, `Tunnel Entry`, `Decision Zone Entry`, `Parking Approach`, `Payload Approach`, `Payload Station` | the rover must be aligned to the heading first (turn on the spot at the waypoint) |
| `Decision Zone Entry` | the QR route (LEFT / RIGHT) is read near here; the decision-zone logic starts |
| `Parking Bay` | the parking routine runs at this waypoint |
| `yaw=<degrees>` | wanted heading at this waypoint in the odom frame (for example `yaw=-90`) |
| `Home` | last waypoint, no pass-through |
| `Payload Station` | pick-up stop. Dropped when `arm_enabled` is false (default) |
| `Branch` | internal, used by the decision branches: do not use it |

Keep `)` and `]` out of descriptions if you also use the old simulator tools. The route is NOT checked against the real venue by any tool: look at the numbers twice.
UNVERIFIED on a real rover: the file loader ran only in the launch test (`/tmp` route, no motion).

## 3. Where to put it and how to pass it

* Put it OUTSIDE the repo or in a folder you keep, for example `/home/pi/routes/venue_a.yaml`. Do not put it in `src/igvc_bringup/config/` (the build copies that folder).
* Pass it as a launch argument:
  ```bash
  ros2 launch igvc_bringup rover_bringup.launch.py route_file:=/home/pi/routes/venue_a.yaml
  ```
* The node parameter `waypoints_json` (a JSON list, or `b64:` / `json:` prefix) wins over the file. `rover_bringup.launch.py` has NO argument for it: it can only be set in a parameter file. `route_file` is the way to use.
* If the path is wrong the node stops at start with a Python error (file not found). That is on purpose.

## 4. LiDAR landmark fix (off until surveyed)

The fix snaps x and y to a map of fixed objects. A wrong map moves the pose to a wrong place, so it stays off until you survey the venue.
The map format and the survey steps are in the header of `src/igvc_bringup/config/landmark_map.yaml` (an empty template):

* `segments: [[x0, y0, x1, y1], ...]` one entry per wall face, counter-clockwise (outward normal is `(dy, -dx)`).
* `circles: [[x, y, radius], ...]` one entry per post.
* At least 3 well-spread features, not all parallel.

Do NOT use `tools/geometry/gen_landmark_map.py`: it builds the map from a Gazebo world.

To enable, after the survey:

```bash
ros2 launch igvc_bringup rover_bringup.launch.py \
  route_file:=/home/pi/routes/venue_a.yaml \
  scan_match_enabled:=true landmark_map:=/home/pi/maps/venue_a_landmarks.yaml
```

Check:
* The log of `checkpoint_correction_node` says `LiDAR landmark fix ON: N faces, M poles from <your file>`.
* With an empty map the node still starts; it then has no features and gives no fix. Do not enable the fix with the empty template.
* Push the rover by hand along a wall: `/pose` must not jump. A jump means a wrong survey. Turn the fix off again.
* The node logs nothing when the fix is off. Check with `ros2 param get /checkpoint_correction_node scan_match_enabled`.

## 5. What is still simulator data on this branch

The tuning values fitted in Gazebo are marked `UNMEASURED` in `src/igvc_bringup/config/rover_params.yaml`. Measure them with [REAL_ROVER_TUNING_GUIDE.md](../REAL_ROVER_TUNING_GUIDE.md).

`planner_traversable_zones` is `[0, 0, 0, 0]` on this branch (off). The node default is the simulator bridge and ramp rectangle. Set a real rectangle in `rover_params.yaml` only after you measure the venue ramp. With all zeros the state machine sends nothing and the planner keeps its own zeros.

The camera lane code, lane width (`lane_half_width` 0.88 m is the simulator tape spacing), `qr_code_side_m` and the camera mount are also simulator values: see the `UNMEASURED` marks in `rover_params.yaml`.
