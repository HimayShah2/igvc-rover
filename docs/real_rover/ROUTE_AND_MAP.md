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
| `dwell=<s>` | after reaching the waypoint, stand still `<s>` seconds (state `WP_HOLD`, planner paused, zero `/cmd_vel`, E-stop aware), then go on. Example: `Nav Stop dwell=4`. Added 2026-12-15 |
| `depth=<m>` | box depth along the heading for the optional zone-edge stop (`zone_detect:=true`): the stop point is edge + depth / 2. Default 2.0 (NAV STOP) and 2.5 (Parking Bay) |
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

## 6. Competition map 2026 (NO guide line): route, boundary and soft map

ASSUMED: all numbers are taken from the owner's drawing (12 x 8 m active field), not surveyed. Files in `tools/real/routes/`:

* `competition_2026_route.yaml`: the route in the format of section 2. Frame: odom = the START box centre (drawing 1.5 m, 1.5 m), +x = drawing +x. Put the rover at the START centre facing +x. Route frame = drawing metres minus (1.5, 1.5). The NAV STOP waypoint has `dwell=4` (ASSUMED 3-5 s). The STOP sign (drawing 7.0, 7.7) is handled by the camera (`camera_node` sign read, one hold, then the existing re-read block / 15 s cooldown); the route only passes beside it.
* `competition_2026_map.yaml`: the venue map for `local_planner_node` (launch argument `map_file`). It holds the arena `boundary` (the HARD cut, `boundary_margin_m` 0.10 m) and SOFT walls: arena edge, zone outlines (START, 01 NAV STOP, ramp sides, uneven patch sides, 05 PARK) and corridor edges of the S route, with openings at the zone entries. Soft walls only subtract `soft_map_w` (0.25) x 0..1 from an arc score: the LiDAR clearance term is worth 0.7 and more, and LiDAR and ultrasonics keep the hard veto. The static box 02 is NOT in the map on purpose (LiDAR and ultrasonics find it live), and the detour lane around it has no soft wall. Edit the segments on site; `tests/test_soft_map.py` checks that every waypoint is still reachable with all soft walls treated as impassable.
* Lane / tape logic is OFF (`lane_enabled` default false): no `lane_estimator_node`, no lane cue, no tape map, no tape wall, `lane_score_w` = `lane_score_hw` = 0. Navigation = waypoints + LiDAR + ultrasonics + IMU. `scan_match_enabled` stays false (only the static box is tall; there are no walls to match).
* `scan_tilt_gate_deg` (rover_params.yaml, 3.0): while |pitch| or |roll| is above it the LiDAR scan is ignored, so ramp ends and the 30 mm uneven blocks make no phantom obstacles. The ramp is only about 2.7 deg: do not set the gate below that.

Launch (the `rover_start` helper does this when `IGVC_MAP_FILE` is set):

```bash
ros2 launch igvc_bringup rover_bringup.launch.py \
  route_file:=tools/real/routes/competition_2026_route.yaml map_file:=tools/real/routes/competition_2026_map.yaml \
  top_camera_usb:=true down_camera:=false lane_enabled:=false
```

Optional zone-edge stop (default OFF, NEEDS OWNER OK because of the new topics `/zone_edge` and `/zone_edge_arm`): `zone_detect:=true` starts the bottom camera for zone detection only (never a lane or a wall) and `zone_edge_node`. Within 3 m of a `Nav Stop` or `Parking Bay` waypoint the node looks for a tape / mat edge across the floor (colour range `zone_hsv_low` / `zone_hsv_high`, or contrast against the floor when none is set). When the entry edge is seen, the state machine moves that waypoint to edge + depth / 2 along the heading (only if that is less than `zone_max_shift_m` 1.5 m from the route point). Nothing seen = the normal waypoint stop. Learn the colour: put the marker in view and call `ros2 service call /zone_edge_node/learn_colour std_srvs/srv/Trigger`; the log prints the range to copy into the params file. NOT run on a real camera; the stop before the FAR edge is not implemented.

## 7. Competition field in Gazebo, single-axis pose fixes, start sweep (2026-12-15, branch sim-competition)

* World: `python3 tools/sim/competition_world.py` writes `src/igvc_simulation/worlds/competition_2026.sdf` (world frame = route frame, no walls, yellow 5 cm tape outlines for START / NAV STOP / PARK, box 02, ramp 1.2 m up + 0.8 m top + 1.2 m down (ASSUMED split), 4 uneven blocks of 30 mm, STOP sign 0.60 m octagon on a pole, face centre 1.0 m, turned at the approach).
* Bench: `python3 tools/validation/robust/comp_bench.py centre p44 m44 r5 l5 unknown [--setup none|zr|zrl]` (Gazebo GUI, screenshots, judge, stall detector 60 s). `comp_table.py` makes the table. `scan_hits.py` and `landmark_offline.py` show what the LiDAR sees and how the landmark match behaves.
* `pose_fix_node` (igvc_localization): zone-edge fixes (`/zone_edge`, needs `zone_edge_node always_armed:=true`) and ramp-foot fix (IMU pitch rise). One axis only, never the heading, gate 0.8 m, blocked while `/slip_ratio` is bad. It publishes `/checkpoint_correction` with NEW checkpoint ids 210 (edge, x), 211 (edge, y), 212 (ramp, x), 213 (ramp, y); `pose_estimator_node` applies only that axis. THE OWNER MUST OK this id range. Edge and ramp positions are the `fix_edges` / `ramp_feet` keys of the map YAML.
* LiDAR landmarks: `competition_2026_landmarks.yaml` (STOP pole; static box only as `optional_*`, `scan_match_use_optional` false). `scan_match_slip_block` (default false = old code) blocks landmark fixes while slipping.
* Planner fix found by this bench: with `scan_tilt_gate_deg` the planner held still forever on the ramp slope (scan watchdog); a tilt-gated scan now feeds the watchdog (`scan_alive`).

## Axis fixes, zone edge and blocked waypoints (2026-12-15, owner OK)

* Launch arg `axis_fixes` (default `true`, `rover_bringup.launch.py`): starts `pose_fix_node` (ids 210-214 on `/checkpoint_correction`, gate 0.8 m, heading never touched) and arms `zone_edge_node` for the whole mission (`always_armed`). It needs the BOTTOM CAMERA FITTED (`axis_fixes` starts its driver like `down_camera`) and the venue map in `map_file` (keys `fix_edges`, `ramp_feet`). Without the bottom camera use `axis_fixes:=false`.
* Measure on site (values in `rover_params.yaml`): `flow_scale_init` (Gazebo 1.03, NOT copied; file value 1.0), `ramp_lead_m` (Gazebo 0.05, NOT copied; file value 0.0). Yellow HSV `zone_hsv_low/high`, `zone_row_fraction`, `zone_min_rows` are sim-tuned: retune on site.
* Planner scan watchdog: a tilt-gated scan still counts as alive, so the rover drives on the ramp with the LiDAR ignored and the ultrasonics still active.
* Blocked waypoint (`waypoint_clear.py`): ONLY when the rover is stuck (< `wp_stuck_m` 0.15 m progress to the current waypoint for `wp_stuck_s` 5 s), the CURRENT waypoint, if inside the clearance zone of a live LiDAR cluster slides along the route to the nearest free point (`wp_slide_max_m` 1.0), or a via point is skipped. NAV STOP / dwell / PARK / payload / decision-zone / entry targets and the last waypoint are never moved: the node logs and holds. Ultrasonic hits are not on a topic, so only LiDAR clusters count.

## Blocked route, alternate branch and finish zone (Blocks 5 / 6, 2026-12-23, branch dev-block56)

Two optional top-level keys of the route YAML. The `waypoints:` list is unchanged (the planner corridor, mover zones and the benches still
read only that list). A route without these keys behaves exactly as before.

```yaml
waypoints:
  - [2.0, 0.0, "Main 1"]
  - [5.0, 0.0, "Main 2"]
  - [10.0, 0.0, "Main 3"]
  - [11.2, 0.0, "Task end dwell=2"]
alternates:                       # Block 5: used only after a CONFIRMED block
  - name: North bypass
    alt_for: "Main 2"             # or replaces: ["Main 2", ...]  (main waypoints the branch replaces)
    rejoin: "Main 3"              # optional, default = the main waypoint after the last replaced one (the same destination)
    waypoints:
      - [2.3, 0.0, "Alt N0 back to the gap"]
      - [2.3, 2.5, "Alt N1"]
      - [6.0, 2.5, "Alt N2"]
      - [9.7, 2.5, "Alt N3"]
finish_zone:                      # Block 6: appended after the last waypoint
  rect: [-0.6, -3.3, 1.2, -1.7]   # or corners: [[x, y] x 4] (convex)
  target: [0.3, -2.5]             # stop point (optional third number = yaw deg, logged only); default = zone centre
  via:                            # optional return route; none = grid route over the map (route_block_map_file) + LiDAR memory
    - [11.4, -1.4, "Return 1"]
```

* A block is CONFIRMED when the LiDAR corridor check (`igvc_planning/route_block.py`) finds no legal gap for the footprint (width from
  robot_geometry.yaml + 2 x 0.07 m) inside `route_block_corridor_half_m` of the leg to the current target, for `route_block_persist_s` (3 s)
  over `route_block_min_scans` (5) scans, with the barrier point static within `route_block_static_m` (a mover crossing never confirms;
  /dynamic_obstacles tracks are removed first). Suspected = speed cap `route_block_suspect_speed_mps`.
* Then the alternate whose segment contains the blocked leg is spliced in; with none, a grid route (`grid_path.plan_route`, horizon up to
  `route_block_grid_max_half_m`) over the LiDAR memory and the venue-map walls is inserted (`Grid detour k`). Every decision is logged by
  task_state_machine_node: `ROUTE BLOCKED`, `ALTERNATE`, `GRID FALLBACK`.
* Finish: the rover slows (`finish_speed_mps`) inside `finish_slow_radius_m` and stops when every footprint corner (estimated pose) is
  `finish_margin_m` inside the zone and the target is at most `finish_stop_tol_m` ahead (`igvc_planning/finish_zone.py`); log line `FINISH`.
* Names in `alternates` / `via` must not contain the reserved words `yaw=`, `dwell=`, `Home`, `Branch`, `Entry`, `Payload`, `Decision`,
  `Parking`, `Bridge`, `Tunnel` (the loader refuses them).
* Test field: `tools/sim/block56_world.py`, bench `tools/validation/robust/block56_bench.py barrier open`.
