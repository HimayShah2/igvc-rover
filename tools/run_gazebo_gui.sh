#!/usr/bin/env bash
# =============================================================================
# IGVC Autonomous Rover — Unified Gazebo Harmonic 3D GUI Launcher
# Opens igvc_arena.sdf in Gazebo Harmonic 3D GUI and optionally teleports
# igvc_rover directly to any competition stage landmark.
# =============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

STAGE="start"
VISUAL_MODE=false
START_STACK=true
USE_RVIZ=""
USE_COCKPIT=false
SOFTWARE_GL=false

print_usage() {
    cat <<'EOF'
Usage: ./tools/run_gazebo_gui.sh [STAGE] [OPTIONS]

Stages (teleports igvc_rover after Gazebo loads; default: start):
  start      | all            (0.0,   0.0,  yaw=0.00)  Start gate (origin)
  stage1     | lane | carpet  (0.0,   0.0,  yaw=0.00)  Carpet lane + cone_1 + left turn
  stage2     | obstacles      (5.5,   0.0,  yaw=0.00)  Static cones, barrel_1, crate_1
  stage3a    | bridge         (13.5, -2.5,  yaw=0.00)  Narrow bridge (10ft x 4ft) w/ curbs
  stage3b    | ramp           (18.25,-2.5,  yaw=0.00)  Inclined ramp up/plateau/down
  stage3c    | tunnel         (24.1, -2.6,  yaw=0.00)  15ft enclosed tunnel
  stage4     | decision       (26.2,  4.1,  yaw=0.00)  Decision signpost (qr_branch_left) & CP04
  cp02                        (11.0,  3.8,  yaw=0.00)  Checkpoint 02 QR post
  stop       | sign           (22.7,  1.5,  yaw=0.00)  Octagonal red STOP sign
  signal     | traffic        (25.2,  3.0,  yaw=0.00)  3-lens traffic signal
  stage5     | dynamic        (14.5,  0.0,  yaw=0.00)  Moving dynamic_obstacle patrol zone
  stage6     | arm | grasp    (34.55, 0.0,  yaw=0.00)  Payload pedestal & canister
  stage7     | parking        (39.5, -5.0,  yaw=0.00)  Precision parking bay (4 pylons)
  terrain    | rough          (29.8, -2.0,  yaw=0.00)  Rough bump patch & slick tile zone
  underpass                   (44.5,  0.0,  yaw=0.00)  Underpass + L/R turn signs

Options:
  --visual         Launch visual_simulation.launch.py (adds RViz2 cockpit & HUD markers)
  --rviz           Enable RViz2 alongside Gazebo
  --no-rviz        Disable RViz2
  --cockpit        Enable 4-quadrant OpenCV live vision dashboard (implies --visual)
  --no-stack       Launch Gazebo world + sensors only without autonomy nodes
  --software-gl    Force Mesa software rendering (llvmpipe) if GPU driver crashes
  --list           Print stage table and exit
  -h, --help       Show this help message
EOF
}

resolve_stage_pose() {
    case "$1" in
        start|all|default|overview)
            STAGE_NAME="Start Gate"
            POSE_X="0.0" ; POSE_Y="0.0" ; POSE_Z="0.15" ; POSE_YAW="0.0"
            ;;
        stage1|lane|carpet)
            STAGE_NAME="Stage 1: Lane Following & Carpet"
            POSE_X="0.0" ; POSE_Y="0.0" ; POSE_Z="0.15" ; POSE_YAW="0.0"
            ;;
        stage2|obstacles)
            STAGE_NAME="Stage 2: Static Obstacles (Cones/Barrels/Crate)"
            POSE_X="5.5" ; POSE_Y="0.0" ; POSE_Z="0.15" ; POSE_YAW="0.0"
            ;;
        stage3a|bridge)
            STAGE_NAME="Stage 3a: Narrow Bridge"
            POSE_X="13.5" ; POSE_Y="-2.5" ; POSE_Z="0.15" ; POSE_YAW="0.0"
            ;;
        stage3b|ramp)
            STAGE_NAME="Stage 3b: Inclined Ramp"
            POSE_X="18.25" ; POSE_Y="-2.5" ; POSE_Z="0.15" ; POSE_YAW="0.0"
            ;;
        stage3c|tunnel)
            STAGE_NAME="Stage 3c: 15ft Tunnel"
            POSE_X="24.1" ; POSE_Y="-2.6" ; POSE_Z="0.15" ; POSE_YAW="0.0"
            ;;
        stage4|decision)
            STAGE_NAME="Stage 4: Smart Decision Zone & CP04"
            POSE_X="26.2" ; POSE_Y="4.1" ; POSE_Z="0.15" ; POSE_YAW="0.0"
            ;;
        cp02)
            STAGE_NAME="Stage 4a: Checkpoint 02 QR Post"
            POSE_X="11.0" ; POSE_Y="3.8" ; POSE_Z="0.15" ; POSE_YAW="0.0"
            ;;
        stop|sign)
            STAGE_NAME="Stage 4b: Red STOP Sign"
            POSE_X="22.7" ; POSE_Y="1.5" ; POSE_Z="0.15" ; POSE_YAW="0.0"
            ;;
        signal|traffic)
            STAGE_NAME="Traffic Signal (3-Lens)"
            POSE_X="25.2" ; POSE_Y="3.0" ; POSE_Z="0.15" ; POSE_YAW="0.0"
            ;;
        stage5|dynamic)
            STAGE_NAME="Stage 5: Dynamic Moving Obstacle"
            POSE_X="14.5" ; POSE_Y="0.0" ; POSE_Z="0.15" ; POSE_YAW="0.0"
            ;;
        stage6|arm|grasp)
            STAGE_NAME="Stage 6: 4-DOF Arm Pickup Pedestal"
            POSE_X="34.55" ; POSE_Y="0.0" ; POSE_Z="0.15" ; POSE_YAW="0.0"
            ;;
        stage7|parking)
            STAGE_NAME="Stage 7: Precision Parking Bay"
            POSE_X="39.5" ; POSE_Y="-5.0" ; POSE_Z="0.15" ; POSE_YAW="0.0"
            ;;
        terrain|rough)
            STAGE_NAME="Terrain: Rough Patch & Slick Tile Zone"
            POSE_X="29.8" ; POSE_Y="-2.0" ; POSE_Z="0.15" ; POSE_YAW="0.0"
            ;;
        underpass)
            STAGE_NAME="Underpass & Turn Signs"
            POSE_X="44.5" ; POSE_Y="0.0" ; POSE_Z="0.15" ; POSE_YAW="0.0"
            ;;
        *)
            echo "Unknown stage '$1'. Run with --list to see valid stages." >&2
            exit 1
            ;;
    esac
}

for arg in "$@"; do
    case "$arg" in
        -h|--help)
            print_usage
            exit 0
            ;;
        --list)
            print_usage
            exit 0
            ;;
        --visual)
            VISUAL_MODE=true
            ;;
        --rviz)
            USE_RVIZ="true"
            ;;
        --no-rviz)
            USE_RVIZ="false"
            ;;
        --cockpit)
            VISUAL_MODE=true
            USE_COCKPIT=true
            ;;
        --no-stack)
            START_STACK=false
            ;;
        --software-gl)
            SOFTWARE_GL=true
            ;;
        -*)
            echo "Unknown option: $arg" >&2
            print_usage >&2
            exit 1
            ;;
        *)
            STAGE="${arg,,}"
            ;;
    esac
done

resolve_stage_pose "$STAGE"

cd "$WORKSPACE_DIR"

if [ ! -f "/opt/ros/jazzy/setup.bash" ]; then
    echo "Error: ROS 2 Jazzy not found at /opt/ros/jazzy/setup.bash" >&2
    exit 1
fi

set +u
source /opt/ros/jazzy/setup.bash
if [ ! -f "$WORKSPACE_DIR/install/setup.bash" ]; then
    echo "Workspace overlay missing. Building workspace..."
    colcon build --symlink-install
fi
source "$WORKSPACE_DIR/install/setup.bash"
set -u

# Gazebo Harmonic's Qt/Ogre2 GUI segfaults under a Wayland session on this machine (Intel Arrow Lake); XWayland (xcb) works.
# Do not combine with --software-gl unless the GPU driver itself fails: llvmpipe crashes at render-engine load here.
if [ -z "${QT_QPA_PLATFORM:-}" ] && [ -n "${WAYLAND_DISPLAY:-}" ]; then
    export QT_QPA_PLATFORM=xcb
fi

if [ "$SOFTWARE_GL" = true ]; then
    export GALLIUM_DRIVER=llvmpipe
    export LIBGL_ALWAYS_SOFTWARE=1
    export MESA_GL_VERSION_OVERRIDE=3.3
fi

LAUNCH_FILE="simulation.launch.py"
if [ "$VISUAL_MODE" = true ]; then
    LAUNCH_FILE="visual_simulation.launch.py"
fi

LAUNCH_ARGS=("gui:=true" "start_stack:=${START_STACK}")
if [ -n "$USE_RVIZ" ]; then
    LAUNCH_ARGS+=("rviz:=${USE_RVIZ}")
fi
if [ "$VISUAL_MODE" = true ]; then
    LAUNCH_ARGS+=("cockpit:=${USE_COCKPIT}")
fi

echo "==========================================================================="
echo "  IGVC ROVER — 3D GAZEBO HARMONIC GUI LAUNCHER"
echo "==========================================================================="
echo "  Workspace : $WORKSPACE_DIR"
echo "  Launch    : igvc_simulation/$LAUNCH_FILE ${LAUNCH_ARGS[*]}"
echo "  Stage     : $STAGE_NAME ($STAGE)"
echo "  Spawn     : x=$POSE_X, y=$POSE_Y, z=$POSE_Z, yaw=$POSE_YAW rad"
echo "==========================================================================="

TELEPORT_PID=""
cleanup() {
    if [ -n "$TELEPORT_PID" ] && kill -0 "$TELEPORT_PID" 2>/dev/null; then
        kill "$TELEPORT_PID" 2>/dev/null || true
    fi
}
trap cleanup EXIT INT TERM

# Reposition igvc_rover after Gazebo spawns it when a non-origin stage is requested
if [ "$POSE_X" != "0.0" ] || [ "$POSE_Y" != "0.0" ] || [ "$POSE_YAW" != "0.0" ]; then
    (
        read -r QZ QW < <(python3 -c "import math; y=${POSE_YAW}; print(f'{math.sin(y/2):.6f} {math.cos(y/2):.6f}')")
        REQ="name: \"igvc_rover\", position: {x: ${POSE_X}, y: ${POSE_Y}, z: ${POSE_Z}}, orientation: {z: ${QZ}, w: ${QW}}"

        echo "[run_gazebo_gui] Waiting up to 35s for Gazebo world to spawn igvc_rover..."
        for _ in $(seq 1 35); do
            if gz model -m igvc_rover -p >/dev/null 2>&1; then
                break
            fi
            sleep 1
        done

        sleep 1
        for _ in 1 2 3; do
            OUT="$(gz service -s /world/igvc_arena/set_pose \
                --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
                --timeout 5000 --req "$REQ" 2>/dev/null || true)"
            if echo "$OUT" | grep -qi "true"; then
                echo "[run_gazebo_gui] Rover positioned at $STAGE_NAME ($POSE_X, $POSE_Y, $POSE_Z)"
                break
            fi
            sleep 1
        done

        if [ "$START_STACK" = true ]; then
            ros2 topic pub --once /checkpoint_correction igvc_msgs/msg/CheckpointCorrection \
                "{checkpoint_id: 99, x: ${POSE_X}, y: ${POSE_Y}}" >/dev/null 2>&1 || true
        fi
    ) &
    TELEPORT_PID=$!
fi

ros2 launch igvc_simulation "$LAUNCH_FILE" "${LAUNCH_ARGS[@]}"
