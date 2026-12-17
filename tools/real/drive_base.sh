#!/bin/bash
# Start ONLY the drive base for calibration runs: BNO085 driver (Pi I2C, chip-down mount) + serial_bridge_node (Mega).
# No planner, no LiDAR, no cameras: nothing moves until a /cmd_vel arrives (motor_calibration.py, teleop).
# Usage (on the Pi, terminal 1):   bash ~/igvc-rover/tools/real/drive_base.sh            (flow sensor off)
#                                  FLOW=1 bash ~/igvc-rover/tools/real/drive_base.sh     (also /vo_speed from the MTF-02P)
#                                  GAME_RV=1 bash ~/igvc-rover/tools/real/drive_base.sh  (IMU without magnetometer, A/B test)
# Ctrl-C stops both. Then, in terminal 2:  cd ~/igvc-rover && python3 tools/calibration/motor_calibration.py --confirm ...
source /opt/ros/jazzy/setup.bash
source "$HOME/igvc-rover/install/setup.bash"
REPO="$HOME/igvc-rover"
MEGA="${MEGA_PORT:-/dev/ttyMEGA}"
[ -e "$MEGA" ] || MEGA=$(ls /dev/serial/by-id/*1a86* /dev/serial/by-id/*Arduino* 2>/dev/null | head -1)
[ -n "$MEGA" ] && [ -e "$MEGA" ] || { echo "no Mega port found"; exit 2; }
if fuser "$MEGA" >/dev/null 2>&1; then echo "$MEGA is in use (another bridge or launch running?): stop it first"; exit 2; fi
FLOW_ARGS="-p enable_flow_vo:=false"
# GAME_RV=1: BNO085 Game Rotation Vector (gyro + accel, no magnetometer) for the IMU A/B test; default = Rotation Vector with magnetometer
IMU_RV="-p game_rotation_vector:=false"
[ "${GAME_RV:-0}" = "1" ] && IMU_RV="-p game_rotation_vector:=true"
[ "${FLOW:-0}" = "1" ] && FLOW_ARGS="-p enable_flow_vo:=true -p flow_port:=/dev/ttyAMA0"
setsid ros2 run bno08x_driver bno08x_driver --ros-args -r /imu:=/imu/data -p frame_id:=imu_link -p i2c.enabled:=true -p i2c.bus:=/dev/i2c-1 \
  -p "i2c.address:='0x4A'" -p publish.imu.enabled:=true -p publish.imu.rate:=100 -p publish.magnetic_field.enabled:=false \
  -p mount_roll:=3.141592653589793 -p mount_pitch:=0.064 -p mount_yaw:=0.0 $IMU_RV &
P1=$!
setsid ros2 run igvc_control serial_bridge_node --ros-args --params-file "$REPO/src/igvc_bringup/config/rover_params.yaml" -p port:="$MEGA" $FLOW_ARGS &
P2=$!
stop() { kill -INT -- -$P2 -$P1 2>/dev/null; sleep 2; kill -9 -- -$P2 -$P1 2>/dev/null; echo "drive base stopped"; exit 0; }
trap stop INT TERM
echo "drive base running (IMU + bridge on $MEGA). Ctrl-C to stop."
wait
