# Deployment launch tree (branch `real-rover`)

One command starts the rover. Everything below it comes from `src/igvc_bringup/launch/rover_bringup.launch.py` and the files it includes. Checked on 2026-12-08 on the development PC by reading the launch files and by one start of the launch (domain 91, no hardware attached, 20 s): 14 processes started (list in section 3). Not yet started on the Raspberry Pi.

## 1. The deployment command

Run on the Pi (over ssh), after the checks in [DEPLOY_DAY_CHECKLIST.md](DEPLOY_DAY_CHECKLIST.md):
```bash
ros2 launch igvc_bringup rover_bringup.launch.py route_file:=/home/pi/routes/venue.yaml top_camera_usb:=true down_camera:=true
```
* `route_file` is required: without it the state machine stays IDLE and the rover does not move (`require_route: true` on this branch).
* `top_camera_usb:=true` starts the USB driver of the TOP camera (signs, lights, QR). `down_camera:=true` starts the BOTTOM camera (lane). Both need `ros-jazzy-v4l2-camera` on the Pi: **if that package is missing, the WHOLE launch stops with "package 'v4l2_camera' not found" and nothing starts** (seen on the development PC, where it is not installed). Install it first ([DEPLOY.md section 3b](DEPLOY.md)).
* With ONE camera only: leave out `down_camera:=true` and set `camera_pitch` back to 0.08 (the top camera then also reads the lane).
* The tuning GUI runs on the laptop, not in this launch ([DEPLOY.md section 6b](DEPLOY.md)).

## 2. Tree

```
rover_bringup.launch.py
├── display.launch.py  (igvc_description)            rviz:=false, with_arm:=<arm_enabled>, with_down_camera:=<down_camera>
│   ├── robot_state_publisher                         URDF from xacro -> /tf_static, /robot_description
│   └── joint_state_publisher
├── serial_bridge_node        (igvc_control)          Mega USB serial: /cmd_vel -> motors, /imu/data, /battery_voltage, /encoder_state,
│                                                     ultrasonics, /estop (hardware latch), /vo_speed only with enable_flow_vo
├── arm_ik_solver_node        (igvc_control)          ONLY if arm_enabled:=true (default false)
├── sensors.launch.py  (igvc_bringup)
│   ├── bno08x_driver         (bno08x_driver)         ONLY if imu_source:=bno08x_driver (default serial: the IMU comes through the Mega)
│   ├── bno085_i2c_node       (igvc_localization)     ONLY if imu_source:=i2c
│   ├── sllidar_node          (sllidar_ros2)          /scan; if enable_lidar:=true (default true), /dev/ttyRPLIDAR
│   ├── camera_driver_node    (camera_ros)            ONLY if enable_camera_driver:=true (CSI top camera)
│   ├── /camera/camera_driver_node (v4l2_camera)      ONLY if top_camera_usb:=true -> /camera/image_raw  (device top_camera_device, /dev/video_top)
│   ├── /camera_down/camera_down_driver (v4l2_camera) ONLY if down_camera:=true    -> /camera_down/image_raw (device down_camera_device, /dev/video_down)
│   ├── camera_down_compress  (image_transport republish)  ONLY if compress_camera and down_camera -> /camera_down/image_raw/compressed
│   ├── camera_node           (igvc_perception)       signs, traffic light, QR on the top camera; lane_enabled is false when down_camera:=true
│   ├── camera_annotated_compress (image_transport republish)  if compress_camera:=true (default) -> /camera/image_annotated/compressed
│   ├── lidar_obstacle_node   (igvc_perception)       /scan -> /obstacle_list
│   └── dynamic_obstacle_node (igvc_perception)       ONLY if movers_enabled:=true (default false)
├── pose_estimator_node       (igvc_localization)     /pose, /odometry/filtered_own (IMU heading + flow/motor-model speed)
├── checkpoint_correction_node (igvc_localization)    LiDAR landmark fix; idle unless scan_match_enabled:=true (default false)
├── slip_detector_node        (igvc_localization)     /slip_ratio
├── local_planner_node        (igvc_planning)         /cmd_vel; tape_view_down and movers_enabled follow the launch arguments
├── lane_estimator_node       (igvc_perception)       /lane_offset_v2, /lane_tape_points; reads /camera_down/image_raw when down_camera:=true
├── visual_odometry_node      (igvc_perception)       ONLY if use_camera_speed:=true (default false)
├── task_state_machine_node   (igvc_planning)         route, signs, parking; needs route_file
└── occupancy_grid_mapping_node (igvc_localization)
```

## 3. Processes seen in the probe start (defaults + a route file)

`robot_state_publisher`, `joint_state_publisher`, `serial_bridge_node`, `sllidar_node`, `camera_node`, `republish` (camera_annotated_compress), `lidar_obstacle_node`, `pose_estimator_node`, `checkpoint_correction_node`, `slip_detector_node`, `occupancy_grid_mapping_node`, `lane_estimator_node`, `local_planner_node`, `task_state_machine_node` = 14.
On the development PC `sllidar_node` exited with code 255 (`code: 80008004`) and was restarted: there is no LiDAR attached. On the rover expect it to stay up.
With `top_camera_usb:=true down_camera:=true` (v4l2_camera installed) add 3: the two `v4l2_camera_node` drivers and `camera_down_compress` = 17.

## 4. Quick health check after the start

```bash
ros2 node list                       # the processes above
ros2 topic hz /imu/data              # ~100 Hz (Mega)
ros2 topic hz /scan                  # ~10 Hz
ros2 topic hz /camera/image_raw      # top camera
ros2 topic hz /camera_down/image_raw # bottom camera
ros2 topic hz /pose                  # 50 Hz
ros2 topic echo /estop --once        # false when the E-stop switch is released and cleared
```
Full verification steps: [BRINGUP_AND_TEST.md](BRINGUP_AND_TEST.md) and `docs/bringup/BRINGUP_GUIDE.md` section 10.1.
