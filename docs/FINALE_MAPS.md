# Grand finale test maps

**Everything here is ASSUMED.** No arena layout is published. The maps are invented from the official brief below.
Generator: `tools/sim/finale_maps.py`. Bench and judge: `tools/validation/robust/finale_bench.py`. Tests: `tests/test_finale_maps.py`.

## Source of the map list: official grand finale brief (owner, 2026-12-25), verbatim

> Mission: Autonomous Urban Mobility Challenge
> The IGV must:
>  Navigate through an urban-style arena.
>  Follow traffic regulations.
>  Detect and avoid dynamic obstacles.
>  Perform intelligent route selection.
>  Complete the mission safely within the specified time.
> Advanced Challenge TasksCommentHighlight
> 1. Autonomous Navigation
> The vehicle shall:
>  Navigate underpass, ramp and narrow bridge
>  Negotiate sharp curves.
>  Cross intersections.
> 2. Intelligent Traffic Management
> The vehicle shall:
>  Detect traffic lights.
>  Recognize traffic signs.
>  Respond appropriately.
> 3. Dynamic Obstacle Avoidance
> The vehicle shall:
>  Detect moving obstacles.
>  Stop when necessary.
>  Re-plan the path.
>  Continue safely.
> 4. Smart Decision Zone
> The vehicle shall:
>  Reach an intersection.
>  Scan QR code / AprilTag/ symbolic signboard.
>  Select the correct route autonomously.
> 5. Grasp an Object
> The vehicle shall:
>  Approach a static object en-route
>  Grasp the object with adequate force & form closure (without slippage).
>  Proceed further in the arena with the grasped object till the end
> 6. Precision Parking Challenge
> The vehicle shall:
>  Detect the assigned parking slot.
>  Park completely within the designated boundary.
>  Avoid contact with surrounding objects.
> 7. Emergency Response Zone (Advanced)
> The vehicle shall:
>  Detect a blocked route.
>  Select an alternate path.
>  Reach the destination autonomously.
> 8. Return Mission
> After completing all assigned tasks, the vehicle shall:
>  Return to the designated finish zone.
>  Stop accurately within the marked area.
> Arena Design
> The arena may include:
>  Multiple road intersections
>  Traffic signals
>  Zebra crossings
>  Lane markings
>  Tunnel/underpass
>  Narrow passage
>  Speed breaker
>  Inclined ramp
>  QR/AprilTag decision zones
>  Static and dynamic obstacles
> Arena dimensions shall remain broadly similar to Robofest Gujarat 5.0 with additional
> modular challenge zones

The Gujarat 5.0 arena size is not in the repository. About 40 m is ASSUMED.

## Maps

| Case | Task | Content | Default layout |
|---|---|---|---|
| F1 | 1 | tunnel, underpass, passage, 1.2 m bridge, 15 deg ramp, S-bends 90 / 120 deg, 4-way and T junction | grid |
| F1S | 1 | 35 deg ramp (seeds 25-50). **May exceed the rover: the judge reports FAIL as a physical limit** | arterial |
| F2 | 2 | speed limit, speed breaker, traffic light at a junction, STOP with zebra; day and dim | grid |
| F3 | 3 | three movers on straights, each at a zebra, 0.12-0.35 m/s | arterial |
| F4qr / tag / sign / conflict / corrupt | 4 | expected LEFT by QR / RIGHT by AprilTag / LEFT by sign / LEFT by QR over sign / RIGHT by fallback; day and dim | ring |
| F5 | 5 | two objects on pedestals en route, then a speed breaker and a junction (arm on for this map only) | arterial |
| F6a / b / c | 6 | P sign and marked bay at 0 / 90 / -45 deg | grid |
| F7 | 7 | barrier closes the road; bypass round a block | grid |
| F8 | 8 | out, U-turn, back into the finish zone between posts | organic |
| F9 | all | five avenues joined by U-turns with every task zone, ends in the finish zone (about 300 m path, box about 50 x 45 m; arm off, so the objects are only passed) | grid |

Sizes (from the ideation report): underpass 3.05 x 1.22 x 2.44 m, passage 3.05 x 1.22 m (0.6 m walls), tunnel 4.57 x 1.22 x 1.52 m.
ASSUMED: bridge deck 2 m long, 0.15 m high, 0.55 m rails; ramp 0.25 m high and 1.5 m wide; speed breaker 6 cm x 35 cm (rounded); soft
perimeter wall 0.40 m high, 3 cm thick, inner face on the hard boundary; STOP line 0.2 m before the signal pole; signal cycle red 10 s,
green 20 s, amber 3 s, starting red when the rover comes within 6 m. Rover dimensions are read from `robot_geometry.yaml`.

## The road network (all ASSUMED)

Pictures of every base map and one seed per family: [`finale_maps_topdown/`](finale_maps_topdown/) (made by
`python3 tools/sim/render_topdown.py WORLD.sdf OUT.png`, from the SDF geometry, no Gazebo).

* Every street has **two lanes** of 1.6 m (seeds 1.4-1.8 m). Left-hand traffic: the route drives in the middle of the **left** lane.
  Signs and signals stand on the left pavement.
* Edge lines and a dashed centre line (0.7 m paint, 0.4 m gap) run along every street and open only in junction boxes. The arterial main
  road has a double solid yellow centre line.
* Streets meet at junctions; the route crosses them with zebras on the legs at the task junctions. A street that ends without a junction
  has a red end-of-road barrier. Every family except arterial has a perimeter road.
* Kerbs: 10 cm, open at junctions, zebras, lay-bys and the parking bay. **They are below the LiDAR plane (0.30 m): the LiDAR does not see
  them.** The rover knows them only from the venue map (`segments`, soft walls); the judge counts a kerb as a solid.
* Buildings: 3-8 m x 3-6 m, 2-6 m high, 0.6-1.5 m behind the kerb line. Asphalt is dark, pavement light grey, lots coloured by family.
* The payload station is a lay-by; the parking bays are off the street (F6a in a lay-by).
* Two cross streets that would end facing each other are joined by a gentle S; no street stops within 4 m of its junction.
* The judge and the generator use one corridor rule: footprint width + 0.10 m each side. `build()` raises an error when a solid that is
  not a deliberate obstacle is in that corridor of the driven line or of a straight waypoint leg, when something hangs lower than 0.65 m
  over it, or when an obstacle leaves no legal gap.

## Layout families (`--layout`, or drawn by seed; any case can use any family)

| Family | Network | Between the start and the task zones | On the lots |
|---|---|---|---|
| grid | orthogonal streets, rectangular blocks, perimeter road | two corners round a block | buildings |
| ring | roundabout with six spokes, cross streets, perimeter road | the roundabout (clockwise) | buildings |
| organic | curved streets, T junctions, dead ends, irregular perimeter road | street bends | buildings |
| arterial | one main road, side streets ending in barriers, no perimeter road | T junctions on the main road | buildings |
| open | wide-spaced paths with painted lines, no kerbs | gentle bends with drums beside them | drums |
| loop | one long oval with a few cross links | wide bends | tyre stacks |
| park | winding paths, curved perimeter path, painted edges | path bends | trees and hedges |
| warehouse | crossing aisles, painted lines, no kerbs | crossing aisles and two corners | rows of racks |

The task zones (tunnel, signal, bay and so on) are the same in every family. F1 puts the five elements on five different streets.
F4 and F7 go round real blocks. F8 returns in the other lane of the start street.

## Seeds (`--seed N --variants K`)

The same seed gives the same world. A seed draws: layout family, lane width, element order (F1, F2, F9), ramp angle 12-20 deg, parking
angle +-10 deg (not F6a), movers, lighting, weather, and the items below. Items are checked with a grid search (footprint half width + 3 cm).
An item that would close the route is removed and listed as `NOT PLACED` in the route file and in the printed output. So is an item with
no legal place. A route that stays blocked is printed as `ROUTE BLOCKED`. None is dropped silently.

| Item | Probability | Count | Size range |
|---|---|---|---|
| kerb_bump | 0.6 | 1-2 | 8-20 cm x 40-100 cm x 2-4 cm |
| friction_patch | 0.6 | 1-2 | 0.8-1.6 m, mu 0.3-0.5 or 1.1-1.4 |
| cross_slope | 0.4 | 1 | 1.6 x 1.3 m, 1.0-1.6 deg |
| manhole | 0.6 | 1-3 | radius 15-30 cm, 8 mm |
| pothole | 0.5 | 1-3 | radius 12-25 cm: dark patch with a 12 mm edge (the ground plane cannot be cut: no real dip) |
| puddle | 0.5 | 1-2 | radius 25-55 cm, shiny, mu 0.4-0.6 |
| debris | 0.6 | 2-6 | 2-8 cm, 8-25 mm high |
| road_arrow / road_text | 0.7 / 0.5 | 1-3 / 1-2 | painted arrow, painted SLOW |
| shadow_patch | 0.6 | 2-5 | 0.5-2.0 m darker patch |
| clutter_box / barrel / pole | 0.5 / 0.4 / 0.3 | 1-2 / 1 / 1 | 20-40 cm box, 24-44 cm barrel, 9 cm pole; 0.25-0.45 m beyond its own radius off the centre line |
| cone_group | 0.5 | 1-2 | 2-4 cones |
| lane_closure | 0.35 | 1 | 0.8-1.8 m of barriers on one side from 25 cm off the route |
| parked_car | 0.8 | 2-6 | 0.8-1.3 x 0.40-0.55 x 0.35-0.55 m beyond the kerb |
| bollards / bin / bus_shelter | 0.6 / 0.6 / 0.4 | 1-3 / 1-3 / 1 | 10 cm bollards, 24-40 cm bins, 1.4 m shelter |
| lamp_post / tree | 0.8 / 0.7 | 3-7 | 1.8-2.6 m pole; trunk 9-18 cm |
| person_standing | 0.8 | 2-5 | radius 15-22 cm, 1.4-1.8 m |
| red_object / reversed_sign / off_route_qr | 0.6 / 0.6 / 0.6 | 1-2 / 1-2 / 1 | distractors: not a payload, facing away, not on the route |
| hanging_board / gantry | 0.5 / 0.4 | 1-2 / 1 | above the rover: camera only |
| pedestrian_crossing | 0.5 | 1-2 | person walking across a zebra at 0.10-0.35 m/s |

Only clutter_box, clutter_barrel, clutter_pole, cone_group and lane_closure stand in the road, each with a legal gap. The other solid
items stand on pavements or lots.

All are things a real street or hall can hold and the rover code was not written for.

## Lighting (`--lighting`)

`day warm dim morning noon evening harsh overcast indoor mixed clouds`. `morning`, `evening` and `harsh` have a low sun and long
shadows (signs get a specular glare in seeds). `indoor` has white ceiling lamps, `mixed` warm and cool lamps (light pools, at most 12).
`clouds` changes the sun every 8 s with the gz `light_config` service during a bench run; the effect on the image is small, because
ambient light dominates in the ogre renderer. The tunnel and underpass roofs shade the camera. Exposure swings come from the noise relay.

## Weather (`--weather`): emulated, not rendered

`clear rain_light rain rain_heavy fog fog_dense rain+fog`.

**Gazebo particles and SDF fog do not work in this setup.** The worlds render with `ogre`, because `ogre2` crashed under software
rendering here. A test world with a dense particle emitter gave an identical camera image and LiDAR scan with and without it, and
gz-rendering 8 has no fog API. So:

* the world changes the sky and sun, and in rain the ground: darker, shinier, friction 0.75 / 0.65 / 0.55;
* `igvc_simulation/sim_noise.py` adds the rest to the sensor data (env `IGVC_SIM_WEATHER`):

| Weather | LiDAR | Camera |
|---|---|---|
| rain_light / rain / rain_heavy | +0.5 / 2 / 5 % lost beams, +0.2 / 0.6 / 1.5 % false returns under 2 m | 60 / 150 / 350 streaks, veil 5 / 10 / 20 % |
| fog / fog_dense | returns progressively lost beyond 8 / 5 m, +0.1 / 0.4 % false returns | grey veil 25 / 50 %, strongest at the top |

This has no depth (a near object is veiled like a far one in the same image row), no drops on the lens and no wet reflections.

**Observed (2026-12-25, one 40 s headless start of F3 each):** in `clear` the rover drove about 9 m. In `rain+fog` it stayed within 1 m
of the start and kept starting detours. The LiDAR scans there held about two single false returns within 2 m, where nothing stands.
The likely cause (not isolated by a test) is that the planner acts on single returns. This is a finding about the rover code; the rain
level itself is ASSUMED and has not been compared with a real RPLiDAR in rain.

**Observed (one 60 s headless start of F9):** the route loaded with its alternate, and the narrow zones and map were set. Inside the
1.22 m underpass the blocked-route check reported `ROUTE BLOCKED` although nothing blocks it, found no alternate for that leg and
drove on. The likely cause (not tested) is that the check treats LiDAR wall clusters as circles. This is rover code, not changed here.

## Sensor noise (`--noise low|nominal|high`, default nominal)

`low` = the values used before these maps. Nothing goes below it. Set by `IGVC_SIM_NOISE`.

| Source | low / nominal / high | Why realistic |
|---|---|---|
| LiDAR range std | 1.5 / 2 / 3 cm | RPLiDAR class accuracy |
| LiDAR lost beams, false returns | 0 / 1 %, 0.1 % / 4 %, 0.4 % | dark or shiny surfaces, sunlight |
| Camera noise, exposure swing, motion blur | .007, 0, 0 / .012, 15 %, 3 px / .022, 35 %, 6 px | cheap webcam in changing light |
| Gyro std, bias, drift (rad/s) | .0002, 0, 0 / .001, .002, .0002 / .003, .006, .0008 | MEMS IMU |
| Accelerometer std (m/s^2) | .017 / .03 / .06 | vibration |
| Flow noise, dropouts, quality | .02, 2 %, .8 / .03, 5 %, .75 / .05, 12 %, .65 | optical flow on weak floor texture |

**Not modelled:** drift of the IMU orientation (yaw) itself, rolling shutter, lens dirt, real holes in the floor.

## Commands

```bash
source /opt/ros/jazzy/setup.bash; colcon build --symlink-install; source install/setup.bash
python3 tools/sim/finale_maps.py                                   # write the base worlds and routes into the repo
python3 tools/validation/robust/finale_bench.py F2 F4              # GUI + screenshots
python3 tools/validation/robust/finale_bench.py all --seed 1 --variants 3 --noise high --headless
python3 tools/validation/robust/finale_bench.py F9 --layout park --weather fog --lighting evening
python3 tools/validation/robust/finale_bench.py --judge /tmp/claude-1000/finale_bench/finale_F2_nominal
```

In the base set (no `--seed`, no `--lighting`) F2 and F4 also run once in `dim`.

Results: `<out>/<case>[_sNN]_<noise>[_layout][_lighting][_weather]/judge.txt`, and `<out>/summary.json` with seed, noise, layout, lighting, weather and verdicts.
Judge limits: completed; 2 cm footprint gap to every solid and mover; inside the boundary; on the ramp and bridge; no red-light crossing;
a halt of 1.5 s at STOP; the right decision branch; bypass driven; footprint inside the bay and finish zone; in F5 every object on the
rover at the end. The F5 check is on position only: it does not measure grip force or small slip.

## Dataset

Every run writes one, unless `--no-data`. Default place `~/igvc-finale-data/<time>/` (`--data DIR`); never inside the repository.

```
<run>/<case>_<noise>/
  manifest.json     case, seed, layout, lighting, weather, noise, git commit, verdicts
  finale_*.sdf      the exact world
  targets.json      every sign / light / board pose, all solids, movers and payloads
  bag/              rosbag2 (mcap): /scan /imu/data /vo_speed /cmd_vel /pose /odometry/filtered_own /qr_detection
                    /target_waypoint /speed_limit /estop /obstacle_list /planner_pause /battery_voltage /clock /tf_static
  frames/*.jpg      top camera at 2 Hz (sim time); the raw stream is not in the bag (size)
  frames.csv        frame time, file, rover ground-truth pose, traffic-light phase
  ground_truth.csv  rover ground truth and estimate at 10 Hz
  objects.csv       movers and payloads at 10 Hz (only maps that have them)
  events.csv, judge.txt
  labels.csv        file, class, u0, v0, u1, v1, distance_m
```

* Replay: `ros2 bag play <run>/<case>_<noise>/bag --clock`. Start the node under test with `use_sim_time:=true`.
  For camera code, read `frames/` with `frames.csv`.
* Labels: pixel boxes of 640x360 images. Classes: `stop_sign speed_30 traffic_light_red|amber|green parking_sign qr qr_damaged apriltag
  arrow_sign dynamic_obstacle pedestrian payload`. A box is written only when the object faces the camera (within 70 deg), is within
  12 m, is at least 8 px, is at least half inside the image and is not hidden. They are projected from ground truth with the camera of
  `robot_geometry.yaml` (no lens distortion). Weather veil is not considered: a label can be hard to see in dense fog.
* Relabel: `python3 tools/validation/robust/finale_labels.py <run>/<case>_<noise>`.
