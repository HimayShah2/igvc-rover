import base64
import collections
import json
import math
import re
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from igvc_planning.imu_gate import ImuGate
from enum import Enum
from geometry_msgs.msg import Point, PointStamped, PoseStamped, Twist
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger
from igvc_msgs.msg import ObstacleList, SlipRatio, ArmCommand, ArmFeedback, QRDetection
from igvc_msgs.srv import SolveIK
from igvc_planning.grasp_plan import (world_to_rover, PayloadTrack, PoseHistory, range_sigma_m, approach_command, arm_to_world, world_to_arm, reach_poses,
                                      build_stages, ReachRunner, approach_plan, at_stage_goal, StageTarget, payload_gone, STOW, HOLDING_AREA, PickLedger, wait_for_more, more_search_command, YawRate,
                                      choose_approach, PEDESTAL_R, lidar_to_world, ObstacleMemory)
from igvc_perception.arm_view import payload_visibility
from igvc_planning.qr_route import parse_route, route_applies
from igvc_planning.decision_zone import DecisionVoter, parse_tag_routes, apriltag_id, sign_side, QR, APRILTAG, SIGN
from igvc_planning.traffic_rules import RULE_DEFAULTS, SIGNAL, Confirmer, Rule, CLASSES, param_key, classify, match_pole_detail, read_bearing, speed_cap_mps, to_world, tracked_pole_range, parking_slot
from igvc_planning.waypoint_clear import StuckTracker, resolve_waypoint
from igvc_planning.route_recovery import RouteRecovery, load_route_data   # Block 5 / 6 (blocked route, finish zone)
from igvc_planning import arm_waypoint_grasp as awg
from igvc_planning import payload_lidar as pl      # payload range from the LiDAR, camera bearing only (owner 2026-12-23)      # fixed-pose waypoint grab (owner decisions 2026-12-23)
from igvc_planning.grasp_plan import geo, ARM_BASE_X, ARM_BASE_Z, ARM_DOF, WRIST_FIXED   # robot_geometry.yaml loader (falls back to the default without igvc_description)


def crossed_waypoint(prev_xy, wp_xy, rover_xy, lateral_max, radius):
    """True when the rover is past the line through the waypoint perpendicular to the leg (prev -> waypoint),
    within lateral_max of the leg line and within radius of the waypoint. A zero-length leg gives False."""
    lx, ly = wp_xy[0] - prev_xy[0], wp_xy[1] - prev_xy[1]
    n = math.hypot(lx, ly)
    if n < 1e-6:
        return False
    dx, dy = rover_xy[0] - wp_xy[0], rover_xy[1] - wp_xy[1]
    along = (dx * lx + dy * ly) / n
    lateral = abs(dx * ly - dy * lx) / n
    return along > 0.0 and lateral <= lateral_max and math.hypot(dx, dy) <= radius


def route_source(wp_json, route_file, require_route):
    """Where the waypoints come from (pure). 'json' = waypoints_json, 'file' = route_file, 'builtin' = the simulator arena table,
    'refused' = nothing given and require_route is set (real rover: the built-in table is the Gazebo course and must not drive)."""
    if str(wp_json).strip():
        return 'json'
    if str(route_file).strip():
        return 'file'
    return 'refused' if require_route else 'builtin'


def drop_payload_station(waypoints):
    """Arm off: the pick-bay stop (and its turn on the spot to face west) is dropped. The rover then drives from the payload
    approach straight to the post-pick waypoint, past the pedestal (1.0 m away), instead of parking 0.8 m from it (S9, 2026-12-05)."""
    return [w for w in waypoints if 'Payload Station' not in str(w[2])]


def grasp_location_ok(rover_xy, station_xy, station_radius_m, z_arm, base_z, height_m, arm_base_z, z_tol_m):
    """Gate 4: the target must sit where the payload is expected. The rover must be within station_radius_m of the payload
    station waypoint, and the target z (arm_base_link frame) within z_tol_m of the expected centre height
    (base_z + height_m / 2 - arm_base_z). Returns (ok, reason)."""
    dist = math.hypot(rover_xy[0] - station_xy[0], rover_xy[1] - station_xy[1])
    if dist > station_radius_m:
        return False, f'rover {dist:.2f} m from the payload station (limit {station_radius_m:.2f} m)'
    want_z = base_z + 0.5 * height_m - arm_base_z
    if abs(z_arm - want_z) > z_tol_m:
        return False, f'target z {z_arm:.3f} m in arm frame, expected {want_z:.3f} m +-{z_tol_m:.2f} m'
    return True, ''


def payload_trigger(hits, now, window_s, min_hits, rng, trigger_range_m, rover_station_dist, station_radius_m):
    """Early grasp trigger. hits = receive times (s) of recent /payload_target messages; rng = range sqrt(x^2 + y^2) of the latest one
    (None = no target yet). True when at least min_hits targets arrived in the last window_s seconds, the latest one is within
    trigger_range_m, and the rover is within station_radius_m of the 'Payload Station' waypoint."""
    if rng is None or rover_station_dist is None:
        return False
    recent = sum(1 for t in hits if 0.0 <= now - t <= window_s)
    return recent >= int(min_hits) and rng <= trigger_range_m and rover_station_dist <= station_radius_m


def current_pose_ok(node):
    return getattr(node, 'current_pose', None) is not None


class CompetitionState(Enum):
    INIT = 0
    IDLE = 98                      # require_route is set and no route was given: nothing is published
    NAVIGATE = 1
    DYNAMIC_STOP = 2
    TERRAIN_CROSSING = 3
    DECISION_ZONE = 4
    PAYLOAD_GRASP = 5
    PARKING = 6
    RETURN_HOME = 7
    COMPLETED = 8
    WP_HOLD = 9                    # route waypoint with dwell=<s>: stand still that long, then go on (NAV STOP box)
    EMERGENCY_STOP = 99


class TaskStateMachineNode(Node):
    """
    IGVC Robofest 6.0 Master Task State Machine (Report Section 4.5, 4.6, 4.7, 5.2):
    1. INIT: Verifies sensor health, waits for valid initial pose.
    2. NAVIGATE: Follows primary waypoints; local_planner_node (rollout planner) does the motion.
    3. DYNAMIC_STOP: Triggered when dynamic_obstacles detected; halts until clear for 1.5s.
    4. TERRAIN_CROSSING: Active when wheel slip detected; limits speed to maintain traction.
    5. DECISION_ZONE (Section 4.5): Decodes QR code to select Left vs Right branch waypoints,
       with retry loop and predefined fallback route.
    6. PAYLOAD_GRASP (Section 5.7 & 7.6): only with arm_enabled (default false: skipped). One-shot vision pick and place with
       arm_ik_solver (FIND -> APPROACH -> SETTLE -> IK -> REACH: pick, lift, carry to the holding area, release, stow;
       igvc_planning/grasp_plan.py); LEGACY fixed-pose sequence when the payload is never seen.
    7. PARKING: Tight tolerance final approach (< 0.08m error) into designated bay.
    8. RETURN_HOME: declared in CompetitionState but never entered by this node (no code sets it): NOT IMPLEMENTED.
    9. COMPLETED: Disarms motion and signals run completion.
    """

    def __init__(self):
        super().__init__('task_state_machine_node')

        self.state = CompetitionState.INIT
        self.current_waypoint_idx = 0

        self.declare_parameter('waypoints_json', '')
        self.declare_parameter('stop_tolerance_m', 0.10)   # m: arrival tolerance at a stop point (last waypoint, dwell=); pass-through points keep 0.35 (PoC task 1, 2026-12-18)
        # ---- Traffic signs and signals (Block 1, 2026-12-23): table-driven, traffic_rules.py. Every class acts only on a confident camera
        # read (class, no size) AND a LiDAR pole on the read's bearing inside the class range window (owner rule: no image-size range;
        # no pole = no action). Per class <key> in stop, red, amber, green, speed, turn, parking:
        #   <key>_confirm_count, <key>_confirm_window_s   pole-matched reads needed, each within the window of the previous one
        #   <key>_pole_min_m, <key>_pole_max_m           base_link range window of the pole (the rover acts when the pole enters it)
        #   <key>_pole_bearing_tol_rad                   pole bearing (seen from the camera) vs the read bearing
        #   <key>_cooldown_s                             after the action ends, reads of this class are ignored this long
        # stop_* keep the field-proven values (pole 1.2-1.8 m, bearing 0.5 rad, 1 confident read, 10 s cooldown).
        for _k, (_c, _w, _lo, _hi, _tol, _cd) in RULE_DEFAULTS.items():
            self.declare_parameter(f'{_k}_confirm_count', _c)
            self.declare_parameter(f'{_k}_confirm_window_s', _w)
            self.declare_parameter(f'{_k}_pole_min_m', _lo)
            self.declare_parameter(f'{_k}_pole_max_m', _hi)
            self.declare_parameter(f'{_k}_pole_bearing_tol_rad', _tol)
            self.declare_parameter(f'{_k}_cooldown_s', _cd)
        self.declare_parameter('sign_pole_max_width_m', 0.25)   # a pole is a LiDAR cluster at most this wide (a wall / car is wider)
        self.declare_parameter('sign_pole_window_s', 0.5)       # the /obstacle_list used must be at most this old
        self.declare_parameter('sign_pole_ambiguity_rad', 0.06) # two poles whose bearing errors differ by less than this = ambiguous = no action
        # bearing tolerance at pole range r: min(<key>_pole_bearing_tol_rad, sign_bearing_base_tol_rad + atan(sign_pole_lateral_unc_m / r))
        self.declare_parameter('sign_bearing_base_tol_rad', 0.10)   # camera bearing error (uncalibrated intrinsics / mount yaw): MEASURE on the rover
        self.declare_parameter('sign_pole_lateral_unc_m', 0.15)     # sign centre vs pole, camera vs LiDAR lateral offsets
        self.declare_parameter('stop_hold_s', 5.0)              # s standing still at a STOP sign
        self.declare_parameter('stop_pending_s', 15.0)          # a STOP read whose pole was beyond the window: its pole is tracked (LiDAR, odom) this long
        self.declare_parameter('stop_pending_margin_m', 0.6)    # ... only when that pole is at most this far beyond stop_pole_max_m
        self.declare_parameter('stop_pending_min_reads', 3)     # ... and only after this many STOP reads fitted the same pole
        self.declare_parameter('signal_hold_max_s', 60.0)       # RED hold safety limit if GREEN is never read (<= 0 = wait for GREEN only)
        self.declare_parameter('amber_slow_s', 1.0)             # AMBER: slow phase at amber_slow_speed_mps before the hold decision
        self.declare_parameter('amber_slow_speed_mps', 0.20)
        self.declare_parameter('amber_hold_max_s', 6.0)         # AMBER hold limit (a real amber turns RED within a few s; then the RED rule holds). Resumes.
        self.declare_parameter('amber_lost_s', 2.0)             # no pole-matched AMBER / RED read for this long: the slow phase / AMBER hold ends
        self.declare_parameter('turn_sign_mode', 'hint')        # 'hint' = store the arrow as a route hint for the decision zone (later block); 'inject' = old 2 m side waypoint
        self.declare_parameter('decision_wait_only', True)
        self.declare_parameter('movers_enabled', False)           # False (PoC): /dynamic_obstacles is ignored (also the enable_dynamic_stop stop)
        self.declare_parameter('enable_dynamic_stop', False)
        self.declare_parameter('decision_timeout_s', 20.0)      # DECISION_ZONE: no readable QR after this long -> default (RIGHT) branch
        self.declare_parameter('grasp_align_timeout_s', 30.0)   # vision ALIGN stage overall limit -> fixed-pose fallback
        self.declare_parameter('ik_pending_timeout_s', 10.0)    # pre-grasp IK call without an answer -> carry on without the pre-pose
        self.declare_parameter('terrain_speed_mps', 0.3)        # speed cap while TERRAIN_CROSSING
        self.declare_parameter('checkpoint_file', '')           # passed by rover_bringup.launch.py; consumed by checkpoint_correction_node, not here
        self.declare_parameter('park_tol_m', 0.08)
        self.declare_parameter('park_yaw_tol_rad', 0.10)
        self.declare_parameter('park_timeout_s', 40.0)
        # Block 4 P-sign parking (owner 2026-12-23): slot in front of the P pole, nose parking_standoff_m (ASSUMED) from it, facing the sign
        self.declare_parameter('parking_standoff_m', 0.6)
        self.declare_parameter('parking_nose_m', geo('footprint_length', 0.98) / 2.0)   # base_link to the front of the footprint
        self.declare_parameter('parking_approach_m', 1.2)      # straight last leg along the slot axis
        self.declare_parameter('park_creep_radius_m', 1.5)     # inside this the node creeps along the slot axis (was a fixed 0.2 m); >= parking_approach_m
        self.declare_parameter('park_creep_speed_mps', 0.08)
        self.declare_parameter('park_refine_radius_m', 0.35)   # P pole re-found in the LiDAR within this of its stored position
        self.declare_parameter('park_front_clear_m', 0.15)     # creep stops when a LiDAR point is this close in front of the footprint
        self.park_tol_m = float(self.get_parameter('park_tol_m').value)
        self.park_yaw_tol = float(self.get_parameter('park_yaw_tol_rad').value)
        self.park_timeout_s = float(self.get_parameter('park_timeout_s').value)
        self.park_ticks, self.park_settled = 0, 0

        self.amber_slow_speed_mps = float(self.get_parameter('amber_slow_speed_mps').value)
        self.decision_wait_only = bool(self.get_parameter('decision_wait_only').value)
        self.enable_dynamic_stop = bool(self.get_parameter('enable_dynamic_stop').value)
        self.decision_timeout_s = float(self.get_parameter('decision_timeout_s').value)
        self.grasp_align_timeout_s = float(self.get_parameter('grasp_align_timeout_s').value)
        self.ik_pending_timeout_s = float(self.get_parameter('ik_pending_timeout_s').value)
        self.terrain_speed_mps = float(self.get_parameter('terrain_speed_mps').value)
        cp_file = str(self.get_parameter('checkpoint_file').value)
        if cp_file:
            self.get_logger().warn(f'checkpoint_file "{cp_file}" is set but not used by task_state_machine_node '
                                   '(waypoints come from waypoints_json); checkpoint_correction_node reads it.')

        # Base nominal course waypoints aligned with 3D Carpet & Two-Tape Boundary Path
        wp_json = str(self.get_parameter('waypoints_json').value).strip()
        if wp_json.startswith('b64:'):
            wp_json = base64.b64decode(wp_json[4:].strip()).decode('utf-8')
        elif wp_json.startswith('json:'):
            wp_json = wp_json[5:].strip()
        self.declare_parameter('route_file', '')                # YAML list `waypoints: [[x, y, "description"], ...]` (PoC benchmark maps); '' = the built-in table; waypoints_json wins
        route_file = str(self.get_parameter('route_file').value).strip()
        self.declare_parameter('require_route', False)          # True (real rover): no route_file / waypoints_json = ERROR + IDLE, never the built-in simulator course
        src = route_source(wp_json, route_file, bool(self.get_parameter('require_route').value))
        if src == 'refused':
            self.waypoints = []
            self.state = CompetitionState.IDLE
            self.get_logger().error('no route given: set route_file; refusing the built-in simulator course')
        elif wp_json:
            self.waypoints = [tuple(w) for w in json.loads(wp_json)]
            if not self.waypoints:
                raise ValueError('waypoints_json is an empty list: give at least one waypoint')
        elif route_file:
            import yaml as _yaml
            _route = _yaml.safe_load(open(route_file))
            self.waypoints = [(float(w[0]), float(w[1]), str(w[2])) for w in _route['waypoints']]
            # optional decision-zone branches (Block 3): branches: {LEFT: [[x, y, "desc"], ...], RIGHT: [...], STRAIGHT: [...]}; each list is
            # inserted after the 'Decision Zone Entry' waypoint for the chosen side (example: src/igvc_simulation/config/block3_route.yaml)
            self._route_branches = {str(k).upper(): [(float(w[0]), float(w[1]), str(w[2])) for w in (v or [])]
                                    for k, v in (_route.get('branches') or {}).items()}
        else:
            self.get_logger().warn('No route given: using the built-in SIMULATOR arena course (set route_file on a real rover).')
            # Follows the course tape generated by tools/sim/gen_course_tape.py (legs L2..L8, ASSUMED layout). The payload is
            # approached heading WEST (southbound lane, right turn, pick bay). Keep every ')' on a line with its description and no ']'
            # inside a description: tools/validation/robust/s9_mission.py reads this table with a regex.
            self.waypoints = [
                (6.0, 0.0, "CP1: Carpet Straight End / Left Turn"),
                (12.5, 3.2, "CP2: Carpet Turn End / Two-Tape Entry"),
                (15.5, 3.2, "CP2b: Two-Tape Straight End / Right Turn"),
                (17.0, 1.7, "Loop A: right U-turn east apex"),
                (16.56, 0.64, "Loop A-B: right U-turn second half (on the lane arc, R 1.5 about (15.5, 1.7))"),   # S9 run 14: the straight chord A->B cut the inner tape: 6 s stall, escape, rover reached B facing south into crate_1
                (15.5, 0.2, "Loop B: right U-turn exit, heading west"),
                (13.4, 0.2, "Loop C: west end of the straight, before the left U-turn"),
                (12.05, -1.15, "Loop D: left U-turn west apex"),
                (13.4, -2.5, "CP3a: Bridge Entry (head-on to bridge and ramp)"),
                (16.0, -2.5, "CP3b: Bridge Deck Centre"),
                (18.0, -2.5, "CP3c: Ramp Approach (head-on, before the ramp foot at x=18.55)"),
                (19.5, -2.5, "CP3: Terrain Ramp Entry"),
                (21.0, -2.5, "CP3d: Ramp Plateau Centre"),
                (23.7, -2.6, "CP3e: Tunnel Entry (ramp exit, on the tunnel centreline y=-2.6, mouth x=24.2, facing +x)"),
                (26.5, -2.6, "CP3f: Tunnel Centre (walls y=-1.99 / -3.21)"),
                (29.5, -2.6, "CP3g: Tunnel Exit (walls end x=28.8)"),
                (30.9, -1.2, "Turn E: left U-turn east apex"),
                (29.5, 0.2, "Turn F: left U-turn exit, heading west"),
                (22.4, 0.2, "Turn G: west end of the north straight"),
                (20.45, 2.15, "Turn H: right U-turn west apex"),
                (22.4, 4.1, "Turn I: right U-turn exit, heading east"),
                (25.95, 4.1, "CP4: Decision Zone Entry"),
                (38.0, 1.0, "CP5a: Payload Approach (southbound lane, before the right turn to the pick bay)"),
                (36.8, 0.0, "CP5: Payload Station (pick bay, rover heading WEST, payload at x=35)"),
                (35.0, -1.3, "Post-pick A: south of the payload"),
                (35.0, -3.7, "Post-pick B: southbound straight end"),
                (36.3, -5.0, "Post-pick C: left turn exit, heading east"),
                (39.8, -5.0, "CP6a: Parking Approach (west of the bay, pylons x=41.2, facing +x)"),
                (42.0, -5.0, "CP6: Parking Bay"),
                # leave the bay straight ahead (+x) and turn in the open: turning round inside the 1.6 x 1.4 m pylon bay
                # stalled for 40 s and the stall escape reversed a corner into pylon_fr (S9 e00, 2026-12-01)
                (44.5, -5.0, "CP6b: Parking Exit (east of the bay, straight out)"),
                (47.75, -8.25, "CP7a: Return U-turn east apex"),
                (44.5, -11.5, "CP7b: Return U-turn exit, heading west"),
                (-3.0, -11.5, "CP7c: Return Leg west end"),
                (-4.5, -10.0, "CP7d: Return Leg north-bound start"),
                (-4.5, -1.5, "CP7e: Return Leg north-bound end"),
                (-3.0, 0.0, "CP7f: Return Leg final turn exit, heading east"),
                (0.0, 0.0, "CP0: Return Home Origin"),
            ]

        # Alternative decision branches (Section 4.5). Both follow the tape of tools/sim/gen_course_tape.py (legs L5_left / L5_right) and join the
        # southbound lane at (38.0, 1.6). Only the first waypoint of each branch has 'Branch' in its name (the tools look for it); it is a normal 0.35 m
        # waypoint since 2026-12-04 (no passed_x), the rest use the normal 0.35 m tolerance so the rover stays between the tapes.
        # The first waypoint is the MIDDLE of the branch S-curve (two equal arcs, so the midpoint of its ends): with only the S-curve end as the
        # target, the straight line from the decision zone ran into the decision signpost at (28.0, 4.1) (S9 2026-12-04, stuck 300 s).
        self.branch_left_waypoints = [
            (27.2, 4.95, "Branch Left A Entry"),
            (28.4, 5.8, "Left Route S-curve end"),
            (33.5, 5.8, "Left Route A: straight before the turn south"),
            (37.0, 4.4, "Left Route B: quarter turn south"),
            (38.0, 1.6, "Rejoin Course"),
        ]
        self.branch_right_waypoints = [
            (27.0, 3.1, "Branch Right B Entry"),
            (28.0, 2.1, "Right Route S-curve end"),
            (33.5, 2.1, "Right Route A: straight along y=2.1"),
            (38.0, 1.6, "Rejoin Course"),
        ]

        # STRAIGHT keeps the main route: no branch waypoints. Fill this list later to give a straight branch its own path.
        self.branch_straight_waypoints = []
        rb = getattr(self, '_route_branches', {})
        if rb:
            self.branch_left_waypoints = rb.get('LEFT', [])
            self.branch_right_waypoints = rb.get('RIGHT', [])
            self.branch_straight_waypoints = rb.get('STRAIGHT', [])
        # ---- Smart decision zone (Block 3, 2026-12-23): QR > AprilTag > sign board (decision_zone.py). Gated by the zone only.
        self.declare_parameter('decision_fallback', 'RIGHT')                 # side taken when nothing is confirmed within decision_timeout_s
        self.declare_parameter('decision_apriltag_routes', '1:LEFT,2:RIGHT,3:STRAIGHT')   # ASSUMED tag ID table (owner to confirm the IDs on the boards)
        self.declare_parameter('decision_confirm_qr', 2)                     # consistent reads needed per source
        self.declare_parameter('decision_confirm_apriltag', 3)
        self.declare_parameter('decision_confirm_sign', 3)
        self.declare_parameter('decision_grace_s', 3.0)                      # a confirmed AprilTag / sign waits this long for a higher-priority source
        self._dz_reset()

        self.current_pose = None
        self.yaw_rate = YawRate()
        self.pose_hist = PoseHistory(2.0)
        self.declare_parameter('payload_turn_gate_rps', 0.10)    # /payload_target samples taken while turning faster than this are dropped (frame delay)
        self.dynamic_active = False
        self.wait_counter = 0

        # Decision zone retry counters
        self.decode_attempts = 0
        self.max_decode_attempts = 5
        self.decision_made = False
        self.pending_decision_branch = None
        self._near_t0 = None                     # first time inside a head-on waypoint's tolerance with the heading not reached yet
        self.declare_parameter('head_on_timeout_s', 8.0)
        self.declare_parameter('pass_through_lateral_m', 0.8)   # pass-through acceptance of a corner waypoint: max distance from the leg line
        self.declare_parameter('pass_through_radius_m', 1.2)    # ... and max distance to the waypoint
        self.declare_parameter('lidar_x', geo('lidar_x', 0.28))   # m, lidar_link ahead of base_link (robot_geometry.yaml)
        self.declare_parameter('qr_route_radius_m', 8.0)   # a route QR is used only within this distance of the Decision Zone Entry
        self.decision_zone_no = 1                # 1-based number of the decision zone ahead (QR 'zone' field); the course has one or two

        # Grasp state machine sub-counter
        self.grasp_substep = 0
        self.grasp_timer = 0
        # Vision-guided grasp (closed loop on /payload_target; falls back to the fixed-pose sequence when the payload is not seen)
        self.vg_stage = 'FIND'
        self.vg_staged, self.vg_goal, self.vg_stage_n, self.vg_saved = False, None, 0, None
        self.vg_target_obj, self.vg_recheck, self.vg_switched = None, False, False
        self.vg_ticks = 0
        self.vg_lost = 0
        self.vg_hist = []
        self.vg_pickup_future = None
        self.vg_start = None
        self.vg_phase = 'BACK'
        self.vg_prepose = None            # None = not asked yet, 'pending' = IK call in flight, 'done'
        self.vg_prepose_future = None
        self.vg_prepose_t = 0
        self.vg_pending_t = 0
        self.payload_target = None            # (x, y, z in arm_base_link, receive time)
        self.arm_status = ''
        self.declare_parameter('grasp_use_vision', True)
        # Grasp gate 4 (size and stability gates 1-3 run in camera_node). Defaults = the SIM payload on its pedestal.
        self.declare_parameter('payload_base_z_m', geo('payload_base_z', 0.33))        # pedestal top height (same meaning as the camera_node parameter)
        self.declare_parameter('grasp_object_height_m', geo('payload_height', 0.12))
        self.declare_parameter('arm_base_z_m', geo('arm_base_z', 0.35))            # arm_base_link height in base_link (same as camera_node)
        self.declare_parameter('grasp_z_tol_m', 0.08)
        self.declare_parameter('grasp_station_radius_m', 2.0)
        # Early trigger: halt at a standoff when the camera has confirmed the payload, then arm the full pipeline
        self.declare_parameter('payload_trigger_min_hits', 3)
        self.declare_parameter('payload_trigger_window_s', 1.5)
        self.declare_parameter('payload_trigger_range_m', 1.5)
        self.declare_parameter('payload_arm_settle_s', 0.6)     # still time at the start of FIND: camera ARMED and locked before the arm moves
        self.payload_hits = collections.deque(maxlen=64)       # receive times of /payload_target
        self.declare_parameter('grasp_back_m', 0.5)         # FIND: back up this far first when the payload is not seen standing (too close for the shape detector)
        self.declare_parameter('grasp_find_timeout_s', 36.0)
        self.declare_parameter('grasp_arm_x_m', 0.29)       # wanted payload distance from the arm base (3-DOF arm, gripper -60 deg: every pick pose is reachable for 0.26-0.33 m; at 0.235 the nose hit the pedestal and pushed the payload 9 cm, sim probe 2026-12-04). Recheck with the real rod lengths
        self.declare_parameter('grasp_search_m', 0.8)       # longest creep while looking for the payload
        self.declare_parameter('grasp_phi', -1.1)          # gripper pitch of the pick (arm_manipulator uses -0.92); the hold pitch is holding_phi
        self.declare_parameter('grasp_tool_dx_m', 0.0)      # 3-DOF top-down grab: the fingers centre ON the commanded point (sim probe 2026-12-04); the old 0.035 m compensated the 4-DOF side grab and now puts the fingers 5 cm off over the payload top
        self.declare_parameter('grasp_dz_m', 0.04)          # grasp centre above the payload centre (same as arm_manipulator_node grasp_dz)
        self.declare_parameter('grasp_pre_dz_m', 0.10)      # pre-grasp height above the payload centre (3-DOF: the gripper turns ~11 deg on the way down; from 0.15 it turned ~23 deg)
        self.declare_parameter('grasp_lift_dz_m', 0.15)
        self.declare_parameter('grip_min_current_a', 0.30)  # after the close dwell: below this = nothing in the gripper = real failure
        # One-shot approach (replaces the old creep/align loops): the payload is tracked in the odom frame, the rover makes ONE move.
        self.declare_parameter('approach_v_max_mps', 0.12)
        self.declare_parameter('approach_min_samples', 4)   # fresh gated /payload_target samples needed before the rover moves
        self.declare_parameter('approach_timeout_s', 45.0)
        self.declare_parameter('approach_settle_s', 0.6)    # standstill before the target is handed to the arm
        self.declare_parameter('payload_gone_s', 5.0)       # predicted visible but not detected for this long = payload gone
        self.declare_parameter('payload_blind_range_m', 0.60)   # camera range below which the shape detector cannot range the payload (the pedestal foot leaves the image bottom at about 0.52 m): 'not detected' is then not 'gone'
        self.declare_parameter('arm_enabled', False)        # False (PoC round): no arm fitted - no stow at start, PAYLOAD_GRASP skipped, /arm_feedback not awaited
        if not self.get_parameter('arm_enabled').value:
            self.waypoints = drop_payload_station(self.waypoints)
        # Block 5 / 6 hook: route `alternates` + `finish_zone` (route_recovery.py); appends the return route + finish target to self.waypoints
        self.b56 = RouteRecovery(self, load_route_data(route_file) if src == 'file' else None)
        self.declare_parameter('arm_stow_at_start', True)   # send the arm to the stow pose at start (out of the camera view)
        # Camera geometry for the range error model and the arm mask prediction (same values as the camera_node parameters)
        self.declare_parameter('camera_x_m', geo('camera_x', 0.24))
        self.declare_parameter('camera_y_m', geo('camera_y', 0.005))   # camera left of base_link: bearing parallax of the sign pole match
        self.declare_parameter('scan_fov_deg', 200.0)                  # LiDAR field of view (rover_params, owner 2026-12-23: 230 deg); limits the pole match
        self.declare_parameter('camera_z_m', geo('camera_z', 0.40))
        self.declare_parameter('camera_pitch_rad', geo('camera_pitch', 0.0))
        self.declare_parameter('camera_focal_px', geo('camera_focal_px', 453.4))
        self.declare_parameter('camera_width_px', geo('camera_width_px', 640))
        self.declare_parameter('camera_height_px', geo('camera_height_px', 360))
        self.declare_parameter('arm_mask_pad_px', 15)
        self.declare_parameter('payload_radius_m', geo('payload_radius', 0.035))
        # ASSUMED holding area on the deck (see igvc_planning/grasp_plan.py): payload centre in arm_base_link, z = 0 is the deck top
        self.declare_parameter('holding_x_m', HOLDING_AREA['x'])
        self.declare_parameter('holding_y_m', HOLDING_AREA['y'])
        self.declare_parameter('holding_phi', HOLDING_AREA['phi'])
        self.declare_parameter('holding_clear_m', HOLDING_AREA['clear_m'])
        # Pick ALL payloads: after one object the loop goes back to FIND until no new payload is confirmed for payload_more_wait_s
        # 8 s (was 20): the first lock needs ~1 s (5 stable frames); S9 run 9 stood 20 s here after the only payload (~12 s of the 676 s limit)
        self.declare_parameter('payload_more_wait_s', 8.0)
        self.declare_parameter('grasp_more_back_v', 0.12)       # m/s of the straight back-up before the wait for a next payload (was 0.08)
        self.declare_parameter('payload_max_count', 4)
        # Fixed-pose waypoint grab (owner 2026-12-23): 'waypoint' = fixed joint poses from the nominal spot, no per-pick IK, no camera while
        # the arm moves; also replaces the blind LEGACY sequence. 'ik' = the old per-pick IK reach.
        self.declare_parameter('grasp_mode', 'waypoint')
        self.declare_parameter('payload_slots_xy', [float(v) for xy in awg.DEFAULT_SLOTS for v in xy])   # payload-area slots (arm_base_link x, y), one object each
        self.declare_parameter('regrip_max', 1)                 # re-grips after a failed grip check or a slip (owner: 1 by default)
        # Payload position from the LiDAR (owner 2026-12-23): camera = bearing only, the pedestal cluster on that bearing = range/position.
        self.declare_parameter('payload_lidar_enabled', True)
        self.declare_parameter('payload_lidar_window_s', 0.5)            # /obstacle_list at most this old
        self.declare_parameter('payload_cluster_max_width_m', pl.CLUSTER_MAX_WIDTH_M)   # pedestal 0.10 m ASSUMED -> cluster ~0.20 m
        self.declare_parameter('payload_lidar_max_m', 3.0)
        self.declare_parameter('payload_bearing_tol_rad', 0.30)          # cap of the range-dependent tolerance
        self.declare_parameter('payload_bearing_base_tol_rad', 0.06)     # camera calibration part of the tolerance
        self.declare_parameter('payload_lat_unc_m', 0.06)                # lateral uncertainty (payload vs pedestal, mount) -> angle at range
        self.declare_parameter('payload_ambiguity_rad', 0.05)            # second cluster this close in bearing = ambiguous = no update
        self.declare_parameter('payload_lidar_centre_offset_m', pl.PAYLOAD_CENTRE_OFFSET_M)  # near-face centroid -> pedestal axis (ASSUMED)
        self.declare_parameter('payload_range_gate_m', 0.6)              # image ground-plane range vs LiDAR range: sanity gate only (0 = off)
        self.declare_parameter('payload_follow_match_m', 0.12)           # close range: the tracked cluster is followed within this (odom)
        self.declare_parameter('payload_lidar_sigma_m', 0.02)            # 1-sigma of a LiDAR position sample in the track
        self.declare_parameter('station_max_failed_picks', 1)            # leave rule: this many failed picks (re-grips used) = skip the station
        self.declare_parameter('grip_slip_a', 0.15)             # carrying with less current than this for grip_slip_ticks = slip (sensor only)
        self.declare_parameter('grip_slip_ticks', 5)
        self.declare_parameter('payload_reject_radius_m', 0.10)   # a target this close (odom) to an object already tried is ignored
        # Approach side (S4b 2026-12-02): the empty pedestal of an object already picked stands 0.25..0.40 m beside the next one and blocks the
        # rover footprint on a straight approach; /pose then runs ahead of the truth and the arm closes on air. choose_approach() picks a clear side.
        self.declare_parameter('grasp_stage_enable', True)
        self.declare_parameter('grasp_stage_extra_m', 0.55)      # staging point this far behind the standoff pose
        self.declare_parameter('grasp_stage_margin_m', 0.06)     # footprint clearance to a known pedestal on the final run (the arrival at the staging point is off by about 0.1 m / 0.15 rad)
        self.declare_parameter('grasp_stage_timeout_s', 60.0)
        self.declare_parameter('grasp_stage_gate_m', 0.18)       # after a staging move only payload samples this close (odom) to the planned object count
        self.declare_parameter('grasp_stage_keep_radius_m', 1.2)    # only known objects this close to the payload count
        self.declare_parameter('grasp_stage_max', 2)              # staging moves per pick (after each one the payload is locked again and the side checked again)
        self.declare_parameter('grasp_relock_wait_s', 8.0)        # at the staging point: no new lock within this long = use the lock from before the move
        self.declare_parameter('grasp_stage_station_radius_m', 3.5)   # location gate radius after staging (grasp_station_radius_m before)
        self.declare_parameter('pedestal_radius_m', PEDESTAL_R)
        self.ledger = PickLedger()
        self.track = PayloadTrack()
        self.vg_ik = {}
        self.vg_runner = None
        self.vg_enter_t = 0.0
        self.vg_target = None             # final payload target (x, y, z) in arm_base_link
        self.vg_est_z = 0.04
        self.vg_fail = ''
        self.vg_done_ticks = 0
        self.arm_q = None                 # /arm_feedback
        self.arm_grip = False
        self.arm_grip_a = 0.0
        self._stow_sent = 0
        self._stow_t = 0.0

        # Traffic rule compliance (traffic_rules.py table; reset_traffic() puts all of it back to the start state)
        self.reset_traffic()
        self._wp_repub_tick = 0

        # Publishers
        self.wp_pub = self.create_publisher(PoseStamped, '/target_waypoint', 10)
        from geometry_msgs.msg import Vector3
        self.heading_pub = self.create_publisher(Vector3, '/target_heading', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.arm_pub = self.create_publisher(ArmCommand, '/arm_cmd', 10)
        # latched: a planner that starts (or finishes discovery) after the sign was read still gets the active cap
        # /imu/data gate (2026-12-19): no wheel encoders, the IMU is the only heading source. No IMU = no driving (see _imu_gate).
        self.declare_parameter('require_imu', True)
        self.declare_parameter('imu_timeout_s', 0.5)
        self.declare_parameter('imu_resume_s', 1.0)
        self._imu_last_t = None
        self._imu_gate = ImuGate(float(self.get_parameter('imu_timeout_s').value), float(self.get_parameter('imu_resume_s').value))
        self._imu_stopped_t0 = None          # clock time the rover was stopped for a lost IMU (None = not stopped)
        self._pause_req = False              # the pause the FSM wants; /planner_pause is forced True while the IMU is lost
        self.create_subscription(Imu, '/imu/data', self.imu_cb, qos_profile_sensor_data)
        limit_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.speed_limit_pub = self.create_publisher(Float32, '/speed_limit', limit_qos)
        self.pause_pub = self.create_publisher(Bool, '/planner_pause', limit_qos)
        # Zone-edge stop (optional, launch arg zone_detect, default off). NEEDS OWNER OK: new topics /zone_edge_arm (this node -> zone_edge_node) and
        # /zone_edge (zone_edge_node -> this node). Off = neither exists and the waypoint stop is the only stop.
        self.declare_parameter('zone_detect', False)
        self.declare_parameter('zone_arm_range_m', 3.0)          # edge detection is armed only this close to a NAV STOP / PARK waypoint
        self.declare_parameter('zone_max_shift_m', 1.5)          # an edge that would move the stop point farther than this from the route waypoint is ignored
        self.declare_parameter('zone_default_depth_nav_m', 2.0)  # box depth along the heading when the description has no depth=<m>
        self.declare_parameter('zone_default_depth_park_m', 2.5)
        self.zone_detect = bool(self.get_parameter('zone_detect').value)
        self._zone_edge = None            # (t, x, y) of the newest /zone_edge point in base_link
        self._zone_done_idx = -1          # waypoint index whose stop point was already moved by an edge
        self._hold_until = 0.0
        if self.zone_detect:
            self.zone_arm_pub = self.create_publisher(Bool, '/zone_edge_arm', 10)
            self.create_subscription(PointStamped, '/zone_edge', self._zone_edge_cb, 10)
        self._set_planner_pause(False)           # a fresh run starts with the planner driving
        self._publish_speed_limit(0.0)           # a fresh run starts uncapped (clears a cap latched by an earlier run)

        # Subscribers
        self.pose_sub = self.create_subscription(PoseStamped, '/pose', self.pose_cb, 10)
        self.dyn_sub = self.create_subscription(ObstacleList, '/dynamic_obstacles', self.dyn_cb, 10)
        self.obs_mem = ObstacleMemory()
        # Route waypoint inside the clearance zone of a live LiDAR obstacle (sim box_dy08: box on waypoint 2, planner dithered 60 s): slide it along the
        # route, skip a plain via point, hold NAV STOP / PARK targets (waypoint_clear.py). Ultrasonic hits have no topic: only /obstacle_list clusters count here.
        self.declare_parameter('wp_clear_enabled', True)
        self.declare_parameter('wp_clear_m', 0.45)            # clearance: rover half width 0.37 m + 0.07 m safety margin, on top of the cluster radius
        self.declare_parameter('wp_clear_range_m', 4.0)       # only a waypoint this close to the rover is judged (the LiDAR cluster is reliable only near)
        self.declare_parameter('wp_slide_max_m', 1.0)         # farthest a waypoint may slide along the route
        self.route_mem = ObstacleMemory(hold_s=20.0, merge_m=0.15)
        self.declare_parameter('wp_stuck_s', 5.0)             # act ONLY when the distance to the current waypoint shrank by less than wp_stuck_m for this long (owner 2026-12-15)
        self.declare_parameter('wp_stuck_m', 0.15)
        self._wp_stuck = StuckTracker(5.0, 0.15)
        self._wp_clear_tick = 0
        self._wp_hold_logged = -1
        self._wp_orig = {}                                    # waypoint index -> route position before any slide (the slide limit counts from there)
        self.obs_sub = self.create_subscription(ObstacleList, '/obstacle_list', self.obs_cb, 10)
        self.slip_sub = self.create_subscription(SlipRatio, '/slip_ratio', self.slip_cb, 10)
        self.arm_sub = self.create_subscription(ArmFeedback, '/arm_feedback', self.arm_cb, 10)
        self.qr_sub = self.create_subscription(QRDetection, '/qr_detection', self.qr_cb, 10)
        self.payload_sub = self.create_subscription(PointStamped, '/payload_target', self.payload_cb, 10)
        self.arm_status_sub = self.create_subscription(String, '/arm/status', self.arm_status_cb, 10)

        # Service client for Arm Inverse Kinematics
        self.ik_client = self.create_client(SolveIK, '/solve_ik')

        # 10 Hz master tick
        # The LiDAR sees the bridge entry ramp, curbs and ramp faces as walls. Tell the planner that this strip is climbable
        # (same rectangle idea as its traversable_zones parameter), else it steers round the bridge. Retried until the planner answers.
        self.declare_parameter('planner_traversable_zones', [13.6, -3.3, 23.8, -1.7])   # bridge entry x=13.75 .. ramp_down end x=23.45; tunnel starts x=24.2
        self._zone_sent = False
        self._zone_future = None
        self._zone_client = self.create_client(SetParameters, '/local_planner_node/set_parameters')
        self.create_timer(1.0, self._send_zones)
        # /estop (std_msgs/Bool, latched by the safety source / harness / the Mega via serial_bridge_node): the FSM pauses. No waypoint
        # advances, no tick counter runs down, and the wall-clock stamps it compares against are moved forward by the pause length on clear.
        self.estop = False
        self._estop_t0 = None
        self.create_subscription(Bool, '/estop', self.estop_cb, 10)
        self.timer = self.create_timer(0.1, self.fsm_tick)
        self.get_logger().info('TaskStateMachineNode initialized in INIT state.')

    def pose_cb(self, msg: PoseStamped):
        self.current_pose = msg
        self.pose_hist.add(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, msg.pose.position.x, msg.pose.position.y, self._pose_yaw())
        self.yaw_rate.update(self.get_clock().now().nanoseconds * 1e-9, self._pose_yaw())

    def obs_cb(self, msg: ObstacleList):
        """Keep-out circles for the approach side (pick-all): the LiDAR clusters of the station, in odom, while the grasp runs."""
        self._pole_obs = (self.get_clock().now().nanoseconds * 1e-9, [(float(o.x), float(o.y), float(o.radius)) for o in msg.obstacles])
        if self.current_pose is None:
            return
        if self.get_parameter('wp_clear_enabled').value and self.state == CompetitionState.NAVIGATE:
            self.route_mem.add(self.get_clock().now().nanoseconds * 1e-9,
                               lidar_to_world(self._rover_xyyaw(), [(float(o.x), float(o.y), float(o.radius)) for o in msg.obstacles],
                                              float(self.get_parameter('lidar_x').value), 0.05, 0.05, 1.0))
        if self.state != CompetitionState.PAYLOAD_GRASP:
            return
        circles = lidar_to_world(self._rover_xyyaw(), [(float(o.x), float(o.y), float(o.radius)) for o in msg.obstacles],
                                 float(self.get_parameter('lidar_x').value), float(self.get_parameter('pedestal_radius_m').value))
        self.obs_mem.add(self.get_clock().now().nanoseconds * 1e-9, circles)
        self.station_peds = pl.merge_points(getattr(self, 'station_peds', []), pl.pedestal_world(
            self._rover_xyyaw(), self._pole_obs[1], float(self.get_parameter('lidar_x').value),
            float(self.get_parameter('payload_cluster_max_width_m').value), float(self.get_parameter('payload_lidar_centre_offset_m').value)))
        self._follow_payload_cluster(self._pole_obs[1])

    def _follow_payload_cluster(self, obstacles):
        """Close range / object out of the image: keep the locked payload on its LiDAR cluster in odom, no camera needed."""
        gp = self.get_parameter
        if not gp('payload_lidar_enabled').value or getattr(self, 'vg_stage', '') not in ('APPROACH', 'SETTLE') or self.track.count == 0:
            return
        est = self.track.estimate()
        if est is None:
            return
        rover = self._rover_xyyaw()
        w = pl.follow_cluster(rover, est, obstacles, float(gp('lidar_x').value), float(gp('payload_cluster_max_width_m').value),
                              float(gp('payload_follow_match_m').value), float(gp('payload_lidar_centre_offset_m').value))
        if w is not None:
            sg = float(gp('payload_lidar_sigma_m').value)
            cam_w = arm_to_world(rover, (float(gp('camera_x_m').value) - ARM_BASE_X, float(gp('camera_y_m').value)))
            self.track.add(self.get_clock().now().nanoseconds * 1e-9, w, cam_w, sg, sg)

    def dyn_cb(self, msg: ObstacleList):
        self.dynamic_active = (self.enable_dynamic_stop and bool(self.get_parameter('movers_enabled').value)
                               and (len(msg.obstacles) > 0))
        self._dyn_last_t = self.get_clock().now().nanoseconds * 1e-9

    def slip_cb(self, msg: SlipRatio):
        if msg.traction_loss and self.state in (CompetitionState.NAVIGATE, CompetitionState.TERRAIN_CROSSING):
            self._terrain_last_t = self.get_clock().now().nanoseconds * 1e-9
            was_capped = self._caps['terrain'] > 0.0
            if self.terrain_speed_mps > 0.0:
                self._set_cap('terrain', self.terrain_speed_mps)
            if self.state == CompetitionState.NAVIGATE and not was_capped:
                # only the speed cap: switching state to TERRAIN_CROSSING on every 10 Hz slip sample starved the NAVIGATE body
                # (reach test, traffic timers) on a slippery ramp (audit A7, 2026-12-03)
                self.get_logger().warn(f'Traction loss on ramp! Terrain speed cap {self.terrain_speed_mps:.2f} m/s.')

    def arm_cb(self, msg: ArmFeedback):
        self.arm_fb = msg
        if len(msg.joint_positions) >= 4:
            self.arm_q = [float(q) for q in msg.joint_positions[:4]]
        self.arm_grip = bool(msg.gripper_state)
        self.arm_grip_a = float(msg.grip_current)

    def payload_cb(self, msg: PointStamped):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.payload_target = (msg.point.x, msg.point.y, msg.point.z, now)
        self.payload_hits.append(now)
        if (self.state == CompetitionState.PAYLOAD_GRASP and self.vg_stage in ('FIND', 'APPROACH', 'SETTLE')
                and now - self.vg_enter_t > 0.3 and self.current_pose is not None):
            gate_ok, gate_why = self._grasp_location_gate()
            if not gate_ok:
                self.get_logger().info(f'Vision grasp: target skipped ({gate_why}).', throttle_duration_sec=2.0)
                return
            gp = self.get_parameter
            if self.yaw_rate.turning(float(gp('payload_turn_gate_rps').value)):
                return
            st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            rover = self.pose_hist.at(st) if st > 0.0 else self._rover_xyyaw()      # the pose at the image stamp
            if rover is None:
                self.get_logger().info('Vision grasp: target skipped (older than the pose history).', throttle_duration_sec=2.0)
                return
            p = (msg.point.x, msg.point.y)
            world = arm_to_world(rover, p)
            lidar_sample = None
            if gp('payload_lidar_enabled').value:
                lidar_sample = self._payload_from_lidar(p, rover)
                if lidar_sample is None:
                    return                                   # no unambiguous LiDAR cluster on the bearing: no update (owner rule)
                world = lidar_sample
                p = world_to_arm(self._rover_xyyaw(), world)
            ok_more, why_more = self.ledger.gate(world, p)
            if not ok_more:
                self.get_logger().info(f'Vision grasp: target skipped ({why_more}).', throttle_duration_sec=2.0)
                return
            cam_y = float(gp('camera_y_m').value)
            cam_w = arm_to_world(rover, (float(gp('camera_x_m').value) - ARM_BASE_X, cam_y))
            track, mine = self.track, self.vg_target_obj is None or self.vg_target_obj.accepts(world)
            if not mine:
                track = self.vg_target_obj.other
                self.get_logger().info(f'Vision grasp: sample at ({world[0]:.2f}, {world[1]:.2f}) is not the staged object; kept apart.',
                                       throttle_duration_sec=2.0)
            depth = math.hypot(p[0] + ARM_BASE_X - float(gp('camera_x_m').value), p[1] - cam_y)
            fx = float(gp('camera_focal_px').value)
            dz = float(gp('camera_z_m').value) - float(gp('payload_base_z_m').value)
            if lidar_sample is not None:
                sg = float(gp('payload_lidar_sigma_m').value)
                cam_w = arm_to_world(self._rover_xyyaw(), (float(gp('camera_x_m').value) - ARM_BASE_X, cam_y))
                used = track.add(now, world, cam_w, sg, sg)
            else:
                used = track.add(now, world, cam_w, range_sigma_m(depth, fx, dz), max(0.005, depth / fx))
            if used and mine:
                self.vg_est_z = float(msg.point.z)
            elif used:
                self.vg_target_obj.other_z = float(msg.point.z)

    def _payload_from_lidar(self, p_arm, rover_img):
        """World (odom) xy of the pedestal under the camera read p_arm (arm frame, image-time rover pose rover_img), from the LiDAR cluster
        on the camera bearing; None when there is no recent scan, no cluster, an ambiguous pair, or the image range disagrees (sanity gate)."""
        gp = self.get_parameter
        t, obs = getattr(self, '_pole_obs', (-1e9, []))
        if self.get_clock().now().nanoseconds * 1e-9 - t > float(gp('payload_lidar_window_s').value):
            self.get_logger().info('Vision grasp: payload read skipped (no recent /obstacle_list).', throttle_duration_sec=2.0)
            return None
        cam_x, cam_y = float(gp('camera_x_m').value), float(gp('camera_y_m').value)
        rover_now = self._rover_xyyaw()
        lidar_x0 = float(gp('lidar_x').value)
        tried = [e[1] for e in self.ledger.entries] if hasattr(self, 'ledger') else []
        obs = pl.exclude_picked(obs, rover_now, tried, lidar_x0, float(gp('payload_reject_radius_m').value) + 0.02,
                                float(gp('payload_lidar_centre_offset_m').value))     # an empty pedestal never takes the bearing
        b_img = pl.camera_bearing(p_arm, ARM_BASE_X, cam_x, cam_y)
        b_now = b_img + math.atan2(math.sin(rover_img[2] - rover_now[2]), math.cos(rover_img[2] - rover_now[2]))   # rotation since the image
        lidar_x = float(gp('lidar_x').value)
        xy, why = pl.match_payload(obs, b_now, lidar_x, cam_x, cam_y, float(gp('scan_fov_deg').value),
                                   float(gp('payload_cluster_max_width_m').value), 0.15, float(gp('payload_lidar_max_m').value),
                                   float(gp('payload_bearing_tol_rad').value), float(gp('payload_ambiguity_rad').value),
                                   float(gp('payload_bearing_base_tol_rad').value), float(gp('payload_lat_unc_m').value),
                                   float(gp('payload_lidar_centre_offset_m').value))
        if xy is None:
            self.get_logger().info(f'Vision grasp: payload read skipped ({why}).', throttle_duration_sec=2.0)
            return None
        img_rng = math.hypot(p_arm[0] + ARM_BASE_X - cam_x, p_arm[1] - cam_y)
        lid_rng = math.hypot(xy[0] - cam_x, xy[1] - cam_y)
        if not pl.range_sane(img_rng, lid_rng, float(gp('payload_range_gate_m').value)):
            self.get_logger().info(f'Vision grasp: payload read skipped (image range {img_rng:.2f} m vs LiDAR {lid_rng:.2f} m).', throttle_duration_sec=2.0)
            return None
        return to_world(rover_now, xy)

    def _rover_xyyaw(self):
        p = self.current_pose.pose.position
        return float(p.x), float(p.y), self._pose_yaw()

    def _cam_params(self):
        gp = self.get_parameter
        w, h = int(gp('camera_width_px').value), int(gp('camera_height_px').value)
        return {'fx': float(gp('camera_focal_px').value), 'cx': w / 2.0, 'cy': h / 2.0, 'pitch': float(gp('camera_pitch_rad').value),
                'cam_pos': (float(gp('camera_x_m').value), float(gp('camera_y_m').value), float(gp('camera_z_m').value)),
                'yaw': float(geo('camera_yaw', 0.0)),
                'arm_base': (ARM_BASE_X, 0.0, float(gp('arm_base_z_m').value)), 'pad_px': int(gp('arm_mask_pad_px').value)}

    def _predict_payload_view(self, est_arm_xy):
        """Where the camera should see the payload given the world-fixed estimate and the measured arm pose: 'visible', 'occluded' (by
        the arm mask) or 'out_of_view' (outside the image)."""
        gp = self.get_parameter
        # shape detector: the range comes from the pedestal foot, which leaves the image bottom at about 0.5 m. Closer than that the payload is
        # in the image but cannot be detected: the tracked position stays (same as out_of_view), it is not 'gone'.
        if math.hypot(est_arm_xy[0] + ARM_BASE_X - float(gp('camera_x_m').value), est_arm_xy[1] - float(gp('camera_y_m').value)) < float(gp('payload_blind_range_m').value):
            return 'out_of_view'
        return payload_visibility((est_arm_xy[0] + ARM_BASE_X, est_arm_xy[1]), self.arm_q, self._cam_params(),
                                  int(gp('camera_width_px').value), int(gp('camera_height_px').value),
                                  float(gp('payload_base_z_m').value), float(gp('grasp_object_height_m').value),
                                  float(gp('payload_radius_m').value))[0]

    def _arm_send(self, q, close):
        am = ArmCommand()
        am.joint_angles = [float(v) for v in q]
        if ARM_DOF == 3:
            am.joint_angles[3] = float(WRIST_FIXED)   # no wrist servo: the slot carries the fixed gripper mount angle
        am.gripper_close = bool(close)
        self.arm_pub.publish(am)

    def _arm_at(self, q, tol=0.08):
        return self.arm_q is not None and all(abs(a - b) <= tol for a, b in zip(self.arm_q, q))

    def _stow_tick(self, now_s):
        """Mission start: the arm goes to the stow pose (out of the camera view) and stays there between grasps. At most 6 commands."""
        if not self.get_parameter('arm_enabled').value or not self.get_parameter('arm_stow_at_start').value or self._stow_sent >= 6 or now_s - self._stow_t < 1.0:
            return
        if self._arm_at(STOW):
            self._stow_sent = 99
            return
        self._stow_t = now_s
        self._stow_sent += 1
        self._arm_send(STOW, True)

    def arm_status_cb(self, msg: String):
        self.arm_status = msg.data

    def imu_cb(self, msg: Imu):
        self._imu_last_t = self.get_clock().now().nanoseconds * 1e-9

    def _set_planner_pause(self, paused: bool):
        self._pause_req = bool(paused)
        m = Bool(); m.data = bool(paused) or self._imu_stopped_t0 is not None
        self.pause_pub.publish(m)

    def _publish_speed_limit(self, limit_mps: float):
        self.active_speed_limit = float(limit_mps)
        msg = Float32()
        msg.data = self.active_speed_limit
        self.speed_limit_pub.publish(msg)

    def _set_cap(self, name: str, value: float):
        """Set one of the independent speed caps (0 = none) and publish the smallest active one."""
        self._caps[name] = max(0.0, float(value))
        active = [c for c in self._caps.values() if c > 0.0]
        lim = min(active) if active else 0.0
        if abs(lim - self.active_speed_limit) > 1e-6:
            self._publish_speed_limit(lim)

    def _send_zones(self):
        zones = [float(v) for v in self.get_parameter('planner_traversable_zones').value]
        if self._zone_sent or not any(abs(v) > 1e-9 for v in zones):
            return
        if self._zone_future is not None:
            if not self._zone_future.done():
                return
            res = self._zone_future.result()
            self._zone_future = None
            if res is not None and all(r.successful for r in res.results):
                self._zone_sent = True
                self.get_logger().info(f'planner traversable_zones set to {zones}')
            return
        if not self._zone_client.service_is_ready():
            return
        req = SetParameters.Request()
        pv = ParameterValue(type=ParameterType.PARAMETER_DOUBLE_ARRAY, double_array_value=zones)
        req.parameters = [Parameter(name='traversable_zones', value=pv)]
        self._zone_future = self._zone_client.call_async(req)

    def _publish_hold_waypoint(self):
        if self.current_pose is None:
            return
        wp = PoseStamped()
        wp.header.stamp = self.get_clock().now().to_msg()
        wp.header.frame_id = 'odom'
        wp.pose = self.current_pose.pose
        self.wp_pub.publish(wp)

    def _pose_yaw(self) -> float:
        if self.current_pose is None:
            return 0.0
        q = self.current_pose.pose.orientation
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    # ------------------------------------------------------------------------------------------------ traffic signs / signals (Block 1)
    def reset_traffic(self):
        """Start state of every traffic sign / signal rule (also used by the tests)."""
        self.traffic_stop = False
        self.traffic_stop_timer = 0
        self.stop_sign_hold = False   # the active traffic_stop is a STOP sign hold: only its stop_hold_s timer ends it, never a GREEN light
        self.signal_hold = None       # None, 'RED' or 'AMBER': which signal holds the rover (traffic_stop True, stop_sign_hold False)
        self.stop_cooldown = 0        # ticks (10 Hz) after a STOP hold in which STOP reads are ignored (stop_cooldown_s)
        self.amber_slow_timer = 0     # ticks left of the AMBER slow phase
        self.active_speed_limit = getattr(self, 'active_speed_limit', 0.0)
        if not hasattr(self, '_caps'):
            self._caps = {'amber': 0.0, 'sign': 0.0, 'terrain': 0.0}   # independent speed caps; the published limit is the smallest active one
            self._terrain_last_t = 0.0
            self._dyn_last_t = 0.0
        self._caps['amber'] = 0.0
        self._red_block_until = 0.0   # time (s) until which RED / AMBER reads are ignored after a RED hold that ran out (red_cooldown_s)
        self._cooldown_until = {}     # class key -> time (s) until which its reads are ignored
        self._signal_last_t = {}      # 'red' / 'amber' / 'green' -> time (s) of the last pole-matched read
        self._confirm = Confirmer()
        self.route_hint = None        # (class key, time s, pole range m) of the last confirmed turn / parking sign: for the decision zone block
        self._park_slot = None        # ((x, y), yaw, pole xy) of the slot planned from a P sign (Block 4)
        self._pending_pole = {}       # class key -> ((odom x, y) of the pole of a read that was still beyond the window, time s)
        self.last_traffic_event = None   # (class key, action, pole range m) for logs / tests
        self.arrow_cooldown = 0

    def _rule(self, key: str) -> Rule:
        """Rule of class `key` with the live parameter values (tunable at run time)."""
        fam, act = CLASSES[key]
        pk = param_key(key)
        gp = self.get_parameter
        return Rule(key, fam, act, int(gp(f'{pk}_confirm_count').value), float(gp(f'{pk}_confirm_window_s').value),
                    float(gp(f'{pk}_pole_min_m').value), float(gp(f'{pk}_pole_max_m').value),
                    float(gp(f'{pk}_pole_bearing_tol_rad').value), float(gp(f'{pk}_cooldown_s').value))

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _pole_range(self, rule: Rule, bearing: float):
        """(LiDAR range m from base_link of the pole that carries the read, or None, reason), from an /obstacle_list at most
        sign_pole_window_s old. The read goes to the pole closest in bearing (parallax camera -> LiDAR removed); acted on only inside the window."""
        t, obs = getattr(self, '_pole_obs', (-1e9, []))
        if self._now() - t > float(self.get_parameter('sign_pole_window_s').value):
            self._last_pole_xy = None
            return None, 'no recent /obstacle_list'
        gp = self.get_parameter
        r, why, xy = match_pole_detail(obs, bearing, float(gp('lidar_x').value), float(gp('camera_x_m').value), float(gp('sign_pole_max_width_m').value),
                                       rule.pole_min_m, rule.pole_max_m, rule.bearing_tol_rad, float(gp('sign_pole_ambiguity_rad').value), 8.0,
                                       float(gp('sign_bearing_base_tol_rad').value), float(gp('sign_pole_lateral_unc_m').value),
                                       float(gp('camera_y_m').value), float(gp('scan_fov_deg').value))
        self._last_pole_xy = xy
        return r, why

    def _halt_for_stop(self, tag: str, dist_m: float):
        if not self.traffic_stop and self.stop_cooldown <= 0:
            hold_s = float(self.get_parameter('stop_hold_s').value)
            self.traffic_stop = True
            self.stop_sign_hold = True
            self.signal_hold = None
            self.amber_slow_timer = 0
            self._set_cap('amber', 0.0)
            self.traffic_stop_timer = max(1, int(round(10.0 * hold_s)))   # ticks of the 10 Hz loop
            self._publish_hold_waypoint()
            self.cmd_pub.publish(Twist())
            self.get_logger().warn(f'Traffic Compliance: {tag} with its pole at {dist_m:.2f} m (LiDAR)! Halting rover for {hold_s:.1f}s.')

    def qr_cb(self, msg: QRDetection):
        if self.state == CompetitionState.IDLE:
            return
        tag = msg.tag_id.strip().upper()

        # Handle Decision Zone Route Selection (PoC Task 4 & Finale Task 4). QR codes select the route only (no pose correction).
        # qr_route reads a plain tag (LEFT / RIGHT / STRAIGHT in many spellings, 1 / 2 / BRANCH_A / BRANCH_B) or multi-field text (key=value or JSON:
        # route=..., zone=...). ARROW_LEFT / ARROW_RIGHT are traffic signs, never route tags. Only the parser is unit tested.
        route = parse_route(msg.tag_id)
        if not self.decision_made and route_applies(route, self.decision_zone_no) and not self._near_decision_zone():
            self.get_logger().info(f'QR route "{msg.tag_id.strip()}" ignored: not near the decision zone', throttle_duration_sec=5.0)
            return
        if not self.decision_made and route_applies(route, self.decision_zone_no):
            extra = f' extra={route.extra}' if route.extra else ''
            self._dz_read(QR, route.side, msg.tag_id.strip() + extra)
            return
        tid = apriltag_id(tag)
        if tid is not None:
            if not self.decision_made and self._near_decision_zone():
                self._dz_read(APRILTAG, self._dz_tag_routes.get(tid), tag)
            return                               # an AprilTag is never a traffic sign
        if not self.decision_made and sign_side(tag) is not None and self._near_decision_zone() and self._dz_zone_entered:
            self._dz_read(SIGN, sign_side(tag), tag)
            return
        if route.side is not None and route.zone is not None and route.zone != self.decision_zone_no:
            return                               # a route board for another decision zone: not a traffic sign either

        if self.state == CompetitionState.DECISION_ZONE and not self.decision_made:
            self.get_logger().warn(f'Decision Zone: ignoring unrecognized/ambiguous tag "{tag}"')
            return
        self.on_traffic_read(tag, float(msg.x), float(msg.y))

    def on_traffic_read(self, tag: str, x: float, y: float):
        """One camera read of a sign / signal: class from the tag, bearing from (x, y), distance from the LiDAR pole, then the class action
        from the table. Returns the action name when it ran, else None (reason in the debug log)."""
        rd = classify(tag)
        if rd is None:
            return None
        key = rd.key
        now = self._now()
        halts = key in ('stop', 'red', 'amber')
        if key in ('red', 'amber') and now < self._red_block_until:
            self.get_logger().info('RED/AMBER read ignored: a RED hold just ended by its time limit (red_cooldown_s)', throttle_duration_sec=5.0)
            return None
        if now < self._cooldown_until.get(key, 0.0):
            return None
        if halts and self.state == CompetitionState.PAYLOAD_GRASP:
            return None                      # the grasp controller owns /cmd_vel and the planner goal here (S4b 3 objects)
        wps = getattr(self, 'waypoints', None) or []
        if halts and 0 <= self.current_waypoint_idx < len(wps) and 'Payload' in str(wps[self.current_waypoint_idx][2]):
            return None                      # driving to the payload station: the red payload ahead read as a RED lamp (S9 e00 2026-12-02)
        if halts and self.state != CompetitionState.NAVIGATE:
            return None                      # holds are run by the NAVIGATE tick only
        rule = self._rule(key)
        rng, why = self._pole_range(rule, read_bearing(x, y))
        xy = getattr(self, '_last_pole_xy', None)
        if rng is None and key == 'stop' and xy is not None and current_pose_ok(self) and not self.traffic_stop and self.stop_cooldown <= 0 \
                and rule.pole_max_m < math.hypot(*xy) <= rule.pole_max_m + float(self.get_parameter('stop_pending_margin_m').value):
            # the STOP read belongs to a pole just beyond the window: remember that pole in odom. If the sign then leaves the camera view
            # (narrow FOV, the rover turning) the halt still happens when the LiDAR sees that pole inside the window (LiDAR range only).
            # The same pole must take stop_pending_min_reads reads: a far STOP read that once fits the bearing of a NEAR pole (sim dim run
            # 2026-12-23: the speed-sign pole) stops fitting as the rover moves (a near pole's bearing swings, a far sign's does not).
            w = to_world(self._rover_xyyaw(), xy)
            old = self._pending_pole.get('stop')
            cnt = old[2] + 1 if old is not None and math.hypot(w[0] - old[0][0], w[1] - old[0][1]) <= 0.3 else 1
            self._pending_pole['stop'] = (w, now, cnt)
        if rng is None:
            self.get_logger().info(f'{tag} read (bearing {math.degrees(read_bearing(x, y)):.0f} deg): {why}: no action', throttle_duration_sec=2.0)
            return None
        if rule.family == SIGNAL:
            self._signal_last_t[key] = now
        if key == 'red' and not self.traffic_stop:
            # First pole-matched RED read: park the planner goal on the rover NOW (before the confirmation read). An unconfirmed read costs
            # <= 0.5 s: the NAVIGATE tick re-publishes the real waypoint every 5 ticks while no hold is latched.
            self._publish_hold_waypoint()
        if not self._confirm.hit(key, now, rule.confirm, rule.window_s):
            return None
        handler = getattr(self, '_act_' + rule.action)
        if handler(rule, rd, rng) is False:
            return None
        self.last_traffic_event = (key, rule.action, rng)
        return rule.action

    def _act_halt_hold(self, rule, rd, rng):
        if self.traffic_stop or self.stop_cooldown > 0:
            return False
        self._halt_for_stop('STOP_SIGN', rng)
        return True

    def _start_signal_hold(self, kind: str, ticks: int):
        if not self.traffic_stop:
            self._publish_hold_waypoint()
        self.traffic_stop = True
        self.stop_sign_hold = False
        self.signal_hold = kind
        self.amber_slow_timer = 0
        self._set_cap('amber', 0.0)
        self.traffic_stop_timer = ticks
        self.cmd_pub.publish(Twist())

    def _act_hold_until_green(self, rule, rd, rng):
        if self.stop_sign_hold or self.signal_hold == 'RED':
            return False                     # a STOP hold runs its own timer; a RED hold is not restarted by more RED reads
        self._start_signal_hold('RED', max(0, int(round(10.0 * float(self.get_parameter('signal_hold_max_s').value)))))
        self.get_logger().warn(f'Traffic Compliance: RED signal (pole {rng:.2f} m)! Holding until GREEN.')
        return True

    def _act_slow_then_hold(self, rule, rd, rng):
        if self.traffic_stop or self.amber_slow_timer > 0:
            return False                     # already holding (STOP / RED / AMBER) or already slowing
        self.amber_slow_timer = max(1, int(round(10.0 * float(self.get_parameter('amber_slow_s').value))))
        self._set_cap('amber', self.amber_slow_speed_mps)
        self.get_logger().warn(f'Traffic Compliance: AMBER signal (pole {rng:.2f} m)! Slowing to {self.amber_slow_speed_mps:.2f} m/s.')
        return True

    def _act_resume(self, rule, rd, rng):
        if self.stop_sign_hold:
            return False                     # GREEN never shortens a STOP sign hold (the light can be in view past the sign)
        was = self.traffic_stop or self.amber_slow_timer > 0
        self.traffic_stop, self.traffic_stop_timer, self.signal_hold, self.amber_slow_timer = False, 0, None, 0
        self._set_cap('amber', 0.0)          # only the traffic-light cap; a SPEED_LIMIT sign cap stays
        self._confirm.reset('red')
        self._confirm.reset('amber')
        if was:
            self.publish_waypoint()
            self.get_logger().info(f'Traffic Compliance: GREEN signal (pole {rng:.2f} m)! Resuming path.')
        return was

    def _act_speed_cap(self, rule, rd, rng):
        lim = speed_cap_mps(rd.value)
        if abs(self._caps['sign'] - lim) > 1e-3:
            self._set_cap('sign', lim)
            self.get_logger().info(f'Traffic Compliance: {rd.tag} (pole {rng:.2f} m) -> /speed_limit = {lim:.2f} m/s')
            return True
        return False

    def _act_route_hint(self, rule, rd, rng):
        now = self._now()
        self.route_hint = (rd.key, now, rng)
        if rd.key == 'parking':
            self._plan_parking_slot(rng)
        self._cooldown_until[rd.key] = now + rule.cooldown_s
        self.get_logger().info(f'Traffic sign {rd.tag} (pole {rng:.2f} m): stored as route hint {rd.key}')
        if rd.key in ('turn_left', 'turn_right') and str(self.get_parameter('turn_sign_mode').value) == 'inject' \
                and self.state not in (CompetitionState.PAYLOAD_GRASP, CompetitionState.PARKING) and self.current_pose is not None:
            rx, ry = self.current_pose.pose.position.x, self.current_pose.pose.position.y
            yaw = self._pose_yaw()
            turn_dir = yaw + (math.pi / 2.0 if rd.key == 'turn_left' else -math.pi / 2.0)
            tx = rx + 2.0 * math.cos(turn_dir) + 0.5 * math.cos(yaw)
            ty = ry + 2.0 * math.sin(turn_dir) + 0.5 * math.sin(yaw)
            label = 'Arrow Left Turn' if rd.key == 'turn_left' else 'Arrow Right Turn'
            self.waypoints.insert(self.current_waypoint_idx, (tx, ty, label))
            self.publish_waypoint()
            self.get_logger().info(f'Traffic Compliance: {rd.tag} -> injected {label} ({tx:.2f}, {ty:.2f}) (turn_sign_mode inject)')
        return True

    def _pending_pole_tick(self):
        """STOP read whose pole was beyond the window: halt when the LiDAR sees that same pole (odom match) inside the window, within
        stop_pending_s of the last read. No pole seen = no action."""
        pend = self._pending_pole.get('stop')
        if pend is None or self.current_pose is None:
            return
        if self.traffic_stop or self.stop_cooldown > 0 or self._now() - pend[1] > float(self.get_parameter('stop_pending_s').value):
            self._pending_pole.pop('stop', None)
            return
        t, obs = getattr(self, '_pole_obs', (-1e9, []))
        if self._now() - t > float(self.get_parameter('sign_pole_window_s').value):
            return
        rule = self._rule('stop')
        if pend[2] < int(self.get_parameter('stop_pending_min_reads').value):
            return
        rng = tracked_pole_range(self._rover_xyyaw(), pend[0], obs, float(self.get_parameter('lidar_x').value),
                                 float(self.get_parameter('sign_pole_max_width_m').value))
        if rng is None:
            return
        if rng < rule.pole_min_m:
            self._pending_pole.pop('stop', None)          # already past the window: too late, do not stop beside / past the sign
            return
        if rng <= rule.pole_max_m:
            self._pending_pole.pop('stop', None)
            self._halt_for_stop('STOP_SIGN (pole tracked by LiDAR)', rng)
            self.last_traffic_event = ('stop', 'halt_hold', rng)

    def _plan_parking_slot(self, rng):
        """Confirmed P sign on a LiDAR pole (Block 4): put the slot IN FRONT of the pole, on the sign's facing axis, nose parking_standoff_m
        from the pole, rover facing the sign. The axis is the route's 'Parking Bay yaw=' (the sign faces against the parking heading) when
        the route has one, else the direction from the pole to the rover at the read. The next 'Parking Bay' waypoint is moved there (or
        one is inserted) with a 'Parking Approach' waypoint parking_approach_m further out on the axis, so the last leg is a straight line.
        The planner (obstacle avoidance) drives both legs; only the final creep (park_creep_radius_m) is this node's."""
        if getattr(self, '_park_slot', None) is not None or self.current_pose is None \
                or self.state not in (CompetitionState.NAVIGATE, CompetitionState.PARKING):
            return
        if self.state == CompetitionState.PARKING:   # parking on a route placeholder bay: the P sign replaces it, drive to the real slot
            self.state = CompetitionState.NAVIGATE
            self._set_planner_pause(False)
        xy = getattr(self, '_last_pole_xy', None)
        if xy is None:
            return
        gp = self.get_parameter
        rover = self._rover_xyyaw()
        pole = to_world(rover, xy)
        bay_i = next((i for i in range(self.current_waypoint_idx, len(self.waypoints)) if 'Parking Bay' in str(self.waypoints[i][2])), None)
        if bay_i is not None and 'yaw=' in str(self.waypoints[bay_i][2]):
            yaw = self._approach_yaw(str(self.waypoints[bay_i][2]))
            axis = (-math.cos(yaw), -math.sin(yaw))
            how = 'route yaw'
        else:
            axis = (rover[0] - pole[0], rover[1] - pole[1])
            how = 'approach direction'
        slot, fyaw, app = parking_slot(pole, axis, float(gp('parking_standoff_m').value), float(gp('parking_nose_m').value),
                                       float(gp('parking_approach_m').value))
        self._park_slot = (slot, fyaw, pole)
        deg = math.degrees(fyaw)
        bay = (slot[0], slot[1], f'Parking Bay yaw={deg:.1f} (P sign)')
        if bay_i is None:
            bay_i = self.current_waypoint_idx
            self.waypoints.insert(bay_i, bay)
        else:
            self.waypoints[bay_i] = bay
        if math.hypot(rover[0] - slot[0], rover[1] - slot[1]) > float(gp('parking_approach_m').value) + 0.3:
            self.waypoints.insert(bay_i, (app[0], app[1], f'Parking Approach yaw={deg:.1f} (P sign)'))
        # waypoints between the rover and the bay that the slot made pointless (a placeholder 'Parking Approach') are dropped
        while self.current_waypoint_idx < bay_i and 'Parking Approach' in str(self.waypoints[self.current_waypoint_idx][2]) \
                and '(P sign)' not in str(self.waypoints[self.current_waypoint_idx][2]):
            self.waypoints.pop(self.current_waypoint_idx)
            bay_i -= 1
        self.publish_waypoint()
        self.get_logger().info(f'P sign: pole at ({pole[0]:.2f}, {pole[1]:.2f}) {rng:.2f} m, axis from {how}: slot ({slot[0]:.2f}, {slot[1]:.2f}) '
                               f'yaw {deg:.0f} deg, approach ({app[0]:.2f}, {app[1]:.2f})')

    def _signal_tick(self):
        """10 Hz part of the signal rules (NAVIGATE). Returns True when the rover is held this tick (the caller returns)."""
        now = self._now()
        lost_s = float(self.get_parameter('amber_lost_s').value)
        amber_or_red_age = now - max(self._signal_last_t.get('amber', -1e9), self._signal_last_t.get('red', -1e9))
        if self.amber_slow_timer > 0 and not self.traffic_stop:
            self.amber_slow_timer -= 1
            if self.amber_slow_timer == 0:
                if amber_or_red_age <= lost_s:
                    self._start_signal_hold('AMBER', max(1, int(round(10.0 * float(self.get_parameter('amber_hold_max_s').value)))))
                    self.get_logger().warn('Traffic Compliance: AMBER still seen after the slow phase -> holding (amber_hold_max_s limit).')
                    return True
                self._end_amber('AMBER not seen after the slow phase: no hold')
        if self.traffic_stop and self.signal_hold == 'AMBER' and amber_or_red_age > lost_s:
            self._end_amber(f'AMBER / RED not seen for {lost_s:.1f} s: hold ends')
        return False

    def _end_amber(self, why):
        self.traffic_stop = False if self.signal_hold == 'AMBER' else self.traffic_stop
        if self.signal_hold == 'AMBER':
            self.signal_hold, self.traffic_stop_timer = None, 0
        self.amber_slow_timer = 0
        self._set_cap('amber', 0.0)
        self._confirm.reset('amber')
        self._cooldown_until['amber'] = self._now() + self._rule('amber').cooldown_s
        self.publish_waypoint()
        self.get_logger().info(f'Traffic Compliance: {why}. Resuming.')

    def _dz_reset(self):
        gp = self.get_parameter
        self._dz_voter = DecisionVoter({QR: int(gp('decision_confirm_qr').value), APRILTAG: int(gp('decision_confirm_apriltag').value),
                                        SIGN: int(gp('decision_confirm_sign').value)}, float(gp('decision_grace_s').value))
        self._dz_tag_routes = parse_tag_routes(gp('decision_apriltag_routes').value)
        self._dz_zone_entered = False            # sign boards count only once the rover stands at the zone waypoint (no pole gate there)
        self._dz_last_log = {}

    def _dz_read(self, source, side, raw):
        now = self._now()
        self._dz_voter.add(source, side, now, raw)
        last = self._dz_last_log.get(source)
        if last is None or last[0] != side or now - last[1] > 1.0:
            self._dz_last_log[source] = (side, now)
            self.get_logger().info(f'Decision zone read: {source} "{raw}" -> {side}')
        if self.state == CompetitionState.DECISION_ZONE:
            self._dz_try_decide()

    def _dz_try_decide(self) -> bool:
        side, src = self._dz_voter.decide(self._now())
        if side is None:
            return False
        others = {k: v[0] for k, v in self._dz_voter.confirmed_at.items() if k != src}
        self.get_logger().info(f'Decision zone: {side} from {src} (other confirmed sources: {others or "none"})')
        self._apply_decision_branch(side, src)
        return True

    def _near_decision_zone(self) -> bool:
        """True in DECISION_ZONE, or when the rover is within qr_route_radius_m of the Decision Zone Entry waypoint (a LEFT / RIGHT
        word seen elsewhere on the course must not choose the route; my audit finding 5, 2026-12-03)."""
        if self.state == CompetitionState.DECISION_ZONE:
            return True
        dz = next(((w[0], w[1]) for w in self.waypoints if 'Decision Zone Entry' in str(w[2])), None)
        if dz is None or self.current_pose is None:
            return True                          # no decision waypoint in this route: keep the old behaviour
        p = self.current_pose.pose.position
        return math.hypot(dz[0] - p.x, dz[1] - p.y) <= float(self.get_parameter('qr_route_radius_m').value)

    def _apply_decision_branch(self, side: str, tag: str):
        self.get_logger().info(f'Decision Zone Tag Scanned: "{tag}" -> Selecting {side} branch route.')
        if side == 'LEFT':
            self.inject_branch(self.branch_left_waypoints)
        elif side == 'RIGHT':
            self.inject_branch(self.branch_right_waypoints)
        elif self.branch_straight_waypoints:
            self.inject_branch(self.branch_straight_waypoints)
        else:
            self.get_logger().info('Decision Zone: STRAIGHT, keeping the main route (no branch waypoints).')
        self.decision_made = True
        self.pending_decision_branch = None
        self._advance()

    def _advance(self) -> bool:
        """Move to the next waypoint. Past the last one: COMPLETED with a zero Twist (the only place the index may advance)."""
        self.current_waypoint_idx += 1
        self._near_t0 = None
        if self.current_waypoint_idx >= len(self.waypoints):
            self.state = CompetitionState.COMPLETED
            self._set_planner_pause(True)       # the planner stops driving at once (2026-12-17: it kept chasing the last goal with escape legs after the finish)
            self._publish_hold_waypoint()
            self.cmd_pub.publish(Twist())
            self.get_logger().info('IGVC Course Fully Completed! Rover disarmed.')
            return False
        self.state = CompetitionState.NAVIGATE
        self.publish_waypoint()
        return True

    def inject_branch(self, branch_pts):
        # Insert branch waypoints directly after decision waypoint (index 3)
        self.waypoints[self.current_waypoint_idx + 1:self.current_waypoint_idx + 1] = branch_pts

    def estop_cb(self, msg: Bool):
        new = bool(msg.data)
        now = self.get_clock().now().nanoseconds * 1e-9
        if new and not self.estop:
            self._estop_t0 = now
            self.get_logger().warn(f'E-STOP: mission paused in state {self.state.name}, waypoint {self.current_waypoint_idx}.')
        elif not new and self.estop:
            if self._estop_t0 is not None:
                self._shift_timers(now - self._estop_t0)
            self._estop_t0 = None
            self.get_logger().info('E-stop cleared: mission resumes.')
        self.estop = new

    def _shift_timers(self, dt):
        """Move the wall-clock stamps the FSM compares against forward by dt (the E-stop pause), so no timeout runs out during it."""
        for name in ('_near_t0', '_hold_until', '_stow_t', 'vg_enter_t', '_terrain_last_t', '_dyn_last_t', '_red_block_until'):
            v = getattr(self, name, None)
            if isinstance(v, (int, float)) and v > 0.0:
                setattr(self, name, v + dt)
        for dct in (getattr(self, '_cooldown_until', {}), getattr(self, '_signal_last_t', {})):
            for k in list(dct):
                dct[k] += dt
        pp = getattr(self, '_pending_pole', {})
        for k in list(pp):
            pp[k] = (pp[k][0], pp[k][1] + dt, pp[k][2])

    def _imu_gate_ok(self, now_s) -> bool:
        """True = the IMU is live (or not required) and the FSM may run. False = the rover is held: zero /cmd_vel, planner paused,
        no state change. On resume the FSM timers are shifted like after the E-stop pause (the stop is not progress)."""
        if not bool(self.get_parameter('require_imu').value):
            return True
        if self._imu_gate.update(self._imu_last_t, now_s):
            if self._imu_stopped_t0 is not None:
                self._shift_timers(now_s - self._imu_stopped_t0)
                self._imu_stopped_t0 = None
                self._set_planner_pause(self._pause_req)
                self.get_logger().info('IMU back: resuming')
            return True
        self.cmd_pub.publish(Twist())
        if self.state == CompetitionState.INIT:
            self.get_logger().warn('waiting for /imu/data: rover will not drive without the IMU', throttle_duration_sec=2.0)
        else:
            if self._imu_stopped_t0 is None:
                self._imu_stopped_t0 = now_s
                self.get_logger().error('IMU lost: rover stopped')
            self._set_planner_pause(self._pause_req)     # publishes True while stopped
        return False

    def fsm_tick(self):
        if self.estop:
            self.cmd_pub.publish(Twist())          # zero command; the planner also holds (the Mega already zeroes the motors)
            return
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if self.state == CompetitionState.COMPLETED:
            # stay stopped: the pause can reach a busy planner late (real rover 2026-12-18: it drove 0.1 m/s for 1.3 s after the finish).
            # Pause again, keep the goal on the rover and send zero every tick.
            self._set_planner_pause(True)
            self._publish_hold_waypoint()
            self.cmd_pub.publish(Twist())
            return
        if self.state == CompetitionState.IDLE:
            self.cmd_pub.publish(Twist())
            self.get_logger().error('IDLE: no route given: set route_file; refusing the built-in simulator course', throttle_duration_sec=10.0)
            return
        if not self._imu_gate_ok(now_s):
            return
        if self.dynamic_active and now_s - self._dyn_last_t > 1.0:
            self.dynamic_active = False          # /dynamic_obstacles (published per /obstacle_list) went silent: do not latch the stop
        if self._caps['terrain'] > 0.0 and now_s - self._terrain_last_t > 2.0:
            self._set_cap('terrain', 0.0)        # traction back for 2 s: lift the terrain cap
            self.get_logger().info('Traction recovered: terrain speed cap cleared.')
        if self.state in (CompetitionState.INIT, CompetitionState.NAVIGATE) and self.current_pose is not None:
            self._stow_tick(now_s)
        if self.state == CompetitionState.INIT:
            if self.current_pose is not None:
                self.state = CompetitionState.NAVIGATE
                self.publish_waypoint()
                self.get_logger().info('Rover localized! Transitioned to NAVIGATE.')

        elif self.state == CompetitionState.NAVIGATE:
            if self.stop_cooldown > 0:
                self.stop_cooldown -= 1
            if self.arrow_cooldown > 0:
                self.arrow_cooldown -= 1
            self._pending_pole_tick()
            if self._signal_tick():
                return

            # 0. Check for active traffic stop (STOP sign / RED / AMBER signal)
            if self.traffic_stop:
                self._publish_hold_waypoint()
                self.cmd_pub.publish(Twist())
                if self.traffic_stop_timer > 0:
                    self.traffic_stop_timer -= 1
                    if self.traffic_stop_timer == 0:
                        now_t = self._now()
                        if self.stop_sign_hold:
                            self.stop_cooldown = int(round(10.0 * float(self.get_parameter('stop_cooldown_s').value)))   # ticks: drive past the STOP sign
                        elif self.signal_hold == 'RED':     # a RED hold that ran out without a GREEN: the same read must not latch it again
                            blk = self._rule('red').cooldown_s
                            if blk > 0.0:
                                self._red_block_until = now_t + blk
                        elif self.signal_hold == 'AMBER':
                            self._cooldown_until['amber'] = now_t + self._rule('amber').cooldown_s
                            self._confirm.reset('amber')
                        self.traffic_stop = False
                        self.stop_sign_hold = False
                        self.signal_hold = None
                        self._set_cap('amber', 0.0)
                        self.publish_waypoint()
                        self.get_logger().info('Traffic stop duration completed. Resuming NAVIGATE.')
                return

            # 1. Check for dynamic obstacles
            if self.dynamic_active:
                self.state = CompetitionState.DYNAMIC_STOP
                self.wait_counter = 15  # ~1.5 seconds debounce
                self._set_planner_pause(True)      # the planner publishes nothing while paused: this node is the only /cmd_vel writer
                self.cmd_pub.publish(Twist())
                self.get_logger().warn('Dynamic obstacle detected! Holding position.')
                return

            if not self.current_pose:
                return

            # Parking Bay within park_creep_radius_m: this node takes the last stretch along the slot axis (straight, slow, LiDAR front stop);
            # the planner (with avoidance) drove everything before it (Block 4: the planner detoured around the P pole / slot boxes)
            if 0 <= self.current_waypoint_idx < len(self.waypoints) and '(P sign)' in str(self.waypoints[self.current_waypoint_idx][2]) \
                    and 'Parking Bay' in str(self.waypoints[self.current_waypoint_idx][2]):
                bx_, by_, _ = self.waypoints[self.current_waypoint_idx]
                pp_ = self.current_pose.pose.position
                if math.hypot(bx_ - pp_.x, by_ - pp_.y) < float(self.get_parameter('park_creep_radius_m').value):
                    self.state = CompetitionState.PARKING
                    self.park_ticks, self.park_settled = 0, 0
                    self.get_logger().info('Parking Bay within the creep radius: PRECISION PARKING along the slot axis.')
                    return

            self._wp_repub_tick += 1
            if self._wp_repub_tick % 5 == 0:
                self.publish_waypoint(quiet=True)

            tx, ty, desc = self.waypoints[self.current_waypoint_idx]
            rx = self.current_pose.pose.position.x
            ry = self.current_pose.pose.position.y
            if self.b56.navigate_tick(now_s, rx, ry):      # Block 5 / 6 hook: blocked-route switch, finish-zone stop (route_recovery.py)
                return

            self._wp_clear_tick += 1
            self._wp_stuck.stuck_s, self._wp_stuck.min_progress_m = float(self.get_parameter('wp_stuck_s').value), float(self.get_parameter('wp_stuck_m').value)
            wp_stuck = self._wp_stuck.update(now_s, self.current_waypoint_idx, math.hypot(tx - rx, ty - ry))      # the current waypoint only: nothing ahead is ever touched
            if (self.get_parameter('wp_clear_enabled').value and wp_stuck and self._wp_clear_tick % 5 == 0
                    and math.hypot(tx - rx, ty - ry) < float(self.get_parameter('wp_clear_range_m').value)):
                gp = self.get_parameter
                idx = self.current_waypoint_idx
                act, new, obs = resolve_waypoint(self.waypoints, idx, self.route_mem.circles(now_s), float(gp('wp_clear_m').value), 0.1,
                                                 float(gp('wp_slide_max_m').value), prev_xy=(rx, ry))
                if act == 'slide':
                    ox, oy = self._wp_orig.setdefault(idx, (tx, ty))
                    if math.hypot(new[0] - ox, new[1] - oy) > float(gp('wp_slide_max_m').value) and idx + 1 < len(self.waypoints):
                        act = 'skip'                      # repeated slides must not walk the waypoint farther than wp_slide_max_m from its route position
                if act == 'slide':
                    self.get_logger().warn(f'Waypoint [{idx}] "{desc}" ({tx:.2f}, {ty:.2f}) is inside the clearance of an obstacle at ({obs[0]:.2f}, {obs[1]:.2f}) r {obs[2]:.2f}: '
                                           f'slid along the route to ({new[0]:.2f}, {new[1]:.2f}).')
                    self.waypoints[idx] = (new[0], new[1], desc)
                    self._wp_stuck.reset()
                    self.publish_waypoint()
                    return
                if act == 'skip':
                    self.get_logger().warn(f'Waypoint [{idx}] "{desc}" ({tx:.2f}, {ty:.2f}) is blocked by an obstacle at ({obs[0]:.2f}, {obs[1]:.2f}) and no free route point is in reach: skipped (via point).')
                    self._wp_stuck.reset()
                    self._advance()
                    return
                if act == 'hold' and self._wp_hold_logged != idx:
                    self._wp_hold_logged = idx
                    self.get_logger().warn(f'Waypoint [{idx}] "{desc}" ({tx:.2f}, {ty:.2f}) is blocked by an obstacle at ({obs[0]:.2f}, {obs[1]:.2f}) r {obs[2]:.2f}: '
                                           f'NAV STOP / PARK / last target is never moved, holding the original target.')

            # Early payload trigger: driving to the station, camera has seen the payload for long enough -> halt at the standoff
            if 'Payload Station' in desc and self.payload_target is not None and self.get_parameter('arm_enabled').value:
                gp = self.get_parameter
                rng = math.hypot(self.payload_target[0], self.payload_target[1])
                if payload_trigger(self.payload_hits, now_s, float(gp('payload_trigger_window_s').value),
                                   int(gp('payload_trigger_min_hits').value), rng, float(gp('payload_trigger_range_m').value),
                                   math.hypot(tx - rx, ty - ry), float(gp('grasp_station_radius_m').value)):
                    self.get_logger().info(f'payload trigger: halted at range {rng:.2f} m')
                    self._enter_payload_grasp()
                    return
            dist = math.hypot(tx - rx, ty - ry)

            # Check waypoint arrival
            # Branch entry = middle of the branch S-curve, ON the lane centre: a normal 0.35 m waypoint, no passed_x shortcut. Both the old
            # 1.0 m / x-only rule and 0.5 m / x-within-1-m accepted it 0.55-0.6 m right of the lane, next to the decision signpost at
            # (28.0, 4.1), and the next leg ran into the post (S9 runs 6 and 8, 2026-12-04).
            tolerance = 0.35   # the bay's 0.08 m limit is enforced in the PARKING state
            if (self.current_waypoint_idx == len(self.waypoints) - 1 or 'dwell=' in desc) and 'Parking Bay' not in desc:
                tolerance = float(self.get_parameter('stop_tolerance_m').value)   # a stop point (finish / dwell): the planner creeps to it
            passed_x = False
            head_on = True
            needs_heading = ('Bridge Entry' in desc or 'Tunnel Entry' in desc or 'Payload Approach' in desc or 'Parking Approach' in desc or 'Decision Zone Entry' in desc
                             or 'Payload Station' in desc
                             or ('yaw=' in desc and 'Parking Bay' not in desc))   # route corner "... yaw=-90": stop and pivot on the spot (real rover 2026-12-17: the arc turn was jerky) / S9 run 11: grasp entered at yaw -116 deg (still turning): payload out of the camera view
            if needs_heading:       # entered head-on (Decision Zone: face the -x-facing QR board on the signpost): turn on the spot to +x first (planner does it inside 0.30 m of the goal)
                tolerance = 0.30
                want_yaw = self._approach_yaw(desc)
                # Bridge Entry: the 1.2 m deck leaves the 0.71 m rover only +-0.245 m (was 0.733 m), so 15 deg is too loose (S9 2026-12-04: entered at
                # -14 deg, right wheels off the deck). 0.12 rad: the planner stops its on-the-spot turn at 6 deg (0.105 rad).
                yaw_tol = 0.12 if 'Bridge Entry' in desc else 0.26
                head_on = abs(math.atan2(math.sin(self._pose_yaw() - want_yaw), math.cos(self._pose_yaw() - want_yaw))) < yaw_tol
                if head_on and 'yaw=' in desc and dist < 0.85:
                    tolerance = 0.85    # route corner: the planner backs up to 0.5 m for room to turn (2026-12-17), then turns; heading reached = corner done
                # the planner may not be able to turn on the spot here (no room / lane edge): accept the waypoint after head_on_timeout_s
                # inside the tolerance instead of waiting forever (audit A3, 2026-12-03)
                if dist < tolerance and not head_on:
                    if self._near_t0 is None:
                        self._near_t0 = now_s
                    elif now_s - self._near_t0 > float(self.get_parameter('head_on_timeout_s').value):
                        self.get_logger().warn(f'{desc}: heading not reached in {now_s - self._near_t0:.0f} s inside {tolerance:.2f} m: accepting it.')
                        head_on = True
                else:
                    self._near_t0 = None
            passed_through = False
            if self.zone_detect:
                self._zone_tick(desc, dist, rx, ry)
                tx, ty, desc = self.waypoints[self.current_waypoint_idx]      # an edge may have moved the stop point
                dist = math.hypot(tx - rx, ty - ry)
            if (not needs_heading and 'dwell=' not in desc and ('Branch' not in desc or 'Entry' in desc) and 'Payload Station' not in desc and 'Parking Bay' not in desc
                    and 'Home' not in desc and self.current_waypoint_idx > 0
                    and self.current_waypoint_idx < len(self.waypoints) - 1 and dist >= tolerance):
                # pass-through corner (e.g. a tight U-turn apex): the pose estimate can be ahead of the truth, so the goal is behind the rover
                # and the planner cannot turn back. Accept it once the rover is past the line across the leg, close to the leg and the waypoint.
                px, py = self.waypoints[self.current_waypoint_idx - 1][:2]
                gp = self.get_parameter
                lat_max = float(gp('pass_through_lateral_m').value)
                if 'Branch' in desc and 'Entry' in desc:
                    lat_max = min(lat_max, 0.4)   # S9 run 11: 0.5 m past the branch entry, the pole ahead: tight (the other branch is ~1.9 m away)
                if crossed_waypoint((px, py), (tx, ty), (rx, ry), lat_max, float(gp('pass_through_radius_m').value)):
                    lx, ly = tx - px, ty - py
                    along = ((rx - tx) * lx + (ry - ty) * ly) / math.hypot(lx, ly)
                    self.get_logger().info(f'{desc}: accepted as passed: distance {dist:.2f} m, along-track overshoot {along:.2f} m.')
                    passed_through = True
            stop_pt = (self.current_waypoint_idx == len(self.waypoints) - 1 or 'dwell=' in desc) and 'Parking Bay' not in desc
            if stop_pt and not needs_heading:
                # a stop point is reached along the rover heading: within stop_tolerance_m ahead, <= 0.35 m beside. Chasing the last
                # few cm sideways turned the rover 40 deg on the spot (real rover 2026-12-18, 4 m run with a 3 cm landmark fix).
                yaw_ = self._pose_yaw()
                along_ = (tx - rx) * math.cos(yaw_) + (ty - ry) * math.sin(yaw_)
                lat_ = -(tx - rx) * math.sin(yaw_) + (ty - ry) * math.cos(yaw_)
                if along_ < float(self.get_parameter('stop_tolerance_m').value) and abs(lat_) < 0.35:
                    dist = 0.0
            if (dist < tolerance and head_on) or passed_x or passed_through:
                self.get_logger().info(f'Reached: {desc}')
                if self._caps['sign'] > 0.0:     # a SPEED_LIMIT sign applies until the next checkpoint
                    self._set_cap('sign', 0.0)
                    self.get_logger().info('Traffic Compliance: speed-limit sign cap cleared at the checkpoint')

                # Check if this waypoint triggers special challenge state
                if 'Decision Zone Entry' in desc and not self.decision_made:
                    self.state = CompetitionState.DECISION_ZONE
                    self._dz_zone_entered = True
                    self.decode_attempts = 0
                    self._publish_hold_waypoint()
                    self.cmd_pub.publish(Twist())
                    self.get_logger().info('Entering DECISION_ZONE: stopped, scanning QR > AprilTag > sign board ...')
                    self._dz_try_decide()        # a QR confirmed on the approach decides at once
                    return

                if 'Payload Station' in desc:
                    if self.get_parameter('arm_enabled').value:
                        self._enter_payload_grasp()
                        return
                    self.get_logger().info('arm disabled: payload stage skipped')   # plain waypoint: fall through to _advance()

                dwell = self._route_number(desc, 'dwell')
                if dwell is not None and dwell > 0.0:
                    self.state = CompetitionState.WP_HOLD
                    self._hold_until = now_s + dwell
                    self._set_planner_pause(True)
                    self.cmd_pub.publish(Twist())
                    self.get_logger().info(f'{desc}: holding {dwell:.1f} s.')
                    return

                if 'Parking Bay' in desc:
                    self.state = CompetitionState.PARKING
                    self.get_logger().info('Performing PRECISION PARKING.')
                    self.park_ticks, self.park_settled = 0, 0
                    self.publish_waypoint()          # keeps the bay as goal and (re)sends /target_heading
                    return

                self._advance()

        elif self.state == CompetitionState.DYNAMIC_STOP:
            # Hold zero velocity
            self.cmd_pub.publish(Twist())
            if self.dynamic_active:
                self.wait_counter = 15             # the 1.5 s clear window must be consecutive
            else:
                self.wait_counter -= 1
                if self.wait_counter <= 0:
                    self._set_planner_pause(False)
                    self.state = CompetitionState.NAVIGATE
                    self.get_logger().info('Dynamic obstacle cleared. Resuming trajectory.')

        elif self.state == CompetitionState.TERRAIN_CROSSING:
            # Rover continues under reduced speed parameter until slip clears
            self.state = CompetitionState.NAVIGATE

        elif self.state == CompetitionState.DECISION_ZONE:
            self._publish_hold_waypoint()
            self.cmd_pub.publish(Twist())
            self.decode_attempts += 1
            timeout_ticks = self.decode_attempts > self.decision_timeout_s * 10.0
            if self._dz_try_decide():
                return
            if timeout_ticks or (not self.decision_wait_only and self.decode_attempts > self.max_decode_attempts * 10):  # decision_wait_only=False keeps the old 5 s timeout
                fb = str(self.get_parameter('decision_fallback').value).strip().upper()
                self.get_logger().warn(f'Decision zone: nothing confirmed in {self.decision_timeout_s:.0f} s -> fallback route ({fb}).')
                self._apply_decision_branch(fb if fb in ('LEFT', 'RIGHT', 'STRAIGHT') else 'RIGHT', 'fallback')

        elif self.state == CompetitionState.PAYLOAD_GRASP:
            if getattr(self, 'backoff_ticks', 0) > 0:
                self.backoff_ticks -= 1
                cmd = Twist()
                cmd.linear.x = -0.15 if self.backoff_ticks > 0 else 0.0
                self.cmd_pub.publish(cmd)
                if self.backoff_ticks == 0:
                    self._set_planner_pause(False)
                    self._advance()
            elif self.get_parameter('grasp_use_vision').value and self.vg_stage != 'LEGACY':
                self.execute_vision_grasp()
            else:
                self.cmd_pub.publish(Twist())
                self.execute_grasp_sequence()

        elif self.state == CompetitionState.PARKING:
            self._parking_tick()

        elif self.state == CompetitionState.WP_HOLD:
            self.cmd_pub.publish(Twist())
            if now_s >= self._hold_until:
                self._set_planner_pause(False)
                self.get_logger().info('Waypoint hold finished.')
                self._advance()

    @staticmethod
    def _route_number(desc: str, key: str):
        """Number after '<key>=' in a route description (dwell=4, depth=2.0), or None."""
        m = re.search(r'\b%s=(-?[0-9.]+)' % re.escape(key), desc)
        return float(m.group(1)) if m else None

    def _zone_edge_cb(self, msg):
        self._zone_edge = (self.get_clock().now().nanoseconds * 1e-9, float(msg.point.x), float(msg.point.y))

    def _zone_tick(self, desc: str, dist: float, rx: float, ry: float):
        """Zone-edge stop: near a NAV STOP / PARK waypoint arm the bottom-camera edge detector; when the entry edge is seen, move that waypoint to
        edge + depth / 2 along the heading. Nothing seen = the route waypoint stays. Never blocks motion."""
        nav, park = 'Nav Stop' in desc, 'Parking Bay' in desc
        arm = (nav or park) and dist < float(self.get_parameter('zone_arm_range_m').value) and self._zone_done_idx != self.current_waypoint_idx
        self.zone_arm_pub.publish(Bool(data=bool(arm)))
        if not arm or self._zone_edge is None:
            return
        t, ex, ey = self._zone_edge
        self._zone_edge = None
        if self.get_clock().now().nanoseconds * 1e-9 - t > 0.5 or ex <= 0.0:
            return
        yaw = self._pose_yaw()
        c, sn = math.cos(yaw), math.sin(yaw)
        edge_x, edge_y = rx + c * ex - sn * ey, ry + sn * ex + c * ey
        depth = self._route_number(desc, 'depth')
        if depth is None:
            depth = float(self.get_parameter('zone_default_depth_nav_m' if nav else 'zone_default_depth_park_m').value)
        nx, ny = edge_x + 0.5 * depth * c, edge_y + 0.5 * depth * sn
        tx, ty, d0 = self.waypoints[self.current_waypoint_idx]
        shift = math.hypot(nx - tx, ny - ty)
        if shift > float(self.get_parameter('zone_max_shift_m').value):
            self.get_logger().warn(f'Zone edge ignored: it would move the stop point {shift:.2f} m from the route waypoint.')
            return
        self.waypoints[self.current_waypoint_idx] = (nx, ny, d0)
        self._zone_done_idx = self.current_waypoint_idx
        self.get_logger().info(f'Zone edge seen {ex:.2f} m ahead: stop point moved {shift:.2f} m to ({nx:.2f}, {ny:.2f}), box depth {depth:.1f} m.')
        self.publish_waypoint()

    def _parking_tick(self):
        """Hold at the Parking Bay until the rover is within park_tol_m and aligned with the bay axis (yaw 0), then move on.
        The planner drives to its goal tolerance and turns to /target_heading; the last centimetres are a slow creep here."""
        if self.current_pose is None:
            return
        tx, ty, bay_desc = self.waypoints[self.current_waypoint_idx]
        rx = self.current_pose.pose.position.x
        ry = self.current_pose.pose.position.y
        yaw = self._pose_yaw()
        bay_yaw = self._approach_yaw(bay_desc)      # 0 (east) unless the description carries yaw=<deg>
        dist = math.hypot(tx - rx, ty - ry)
        yaw_err = math.atan2(math.sin(bay_yaw - yaw), math.cos(bay_yaw - yaw))
        self.park_ticks += 1
        if self.park_ticks % 5 == 0:
            self.publish_waypoint(quiet=True)
        aligned = abs(yaw_err) < self.park_yaw_tol
        along0 = (tx - rx) * math.cos(bay_yaw) + (ty - ry) * math.sin(bay_yaw)
        # settled only once the creep has closed the gap along the axis (the 0.08 m tolerance alone left the P-sign slot 8 cm short)
        if dist < self.park_tol_m and aligned and (along0 <= 0.03 or self._park_front_blocked()):
            self.park_settled += 1
        else:
            self.park_settled = 0
        timeout = self.park_ticks > self.park_timeout_s * 10
        if self.park_settled >= 10 or timeout:
            self._set_planner_pause(False)
            self.cmd_pub.publish(Twist())
            if timeout:
                self.get_logger().warn(f'Parking timeout: dist {dist:.3f} m, yaw err {math.degrees(yaw_err):.1f} deg. Moving on.')
            else:
                self.get_logger().info(f'Parked: dist {dist:.3f} m, yaw err {math.degrees(yaw_err):.1f} deg.')
            self._advance()
            return
        # Inside park_creep_radius_m this node creeps along the slot axis (the line through the bay with the bay heading): steering from
        # the lateral offset and the heading error, slow, and it stops when a LiDAR point is park_front_clear_m in front of the footprint
        # (the planner, which avoids obstacles, drives everything outside that radius). Field 2026-12-19: the 0.2 m radius left the rover
        # 0.5 m out at -35 deg until the timeout; a straight approach leg (Parking Approach) plus this line creep replaces it.
        ref = self._refine_park_slot()                       # LiDAR pole re-measured at short range: slot (x, y) or None
        if ref is not None:
            tx, ty = ref
            self.waypoints[self.current_waypoint_idx] = (tx, ty, bay_desc)
            dist = math.hypot(tx - rx, ty - ry)
        c, s_ = math.cos(bay_yaw), math.sin(bay_yaw)
        along = (tx - rx) * c + (ty - ry) * s_              # distance still to go along the axis (+ = bay ahead)
        lat = -(tx - rx) * s_ + (ty - ry) * c               # bay axis left (+) of the rover
        creep_r = float(self.get_parameter('park_creep_radius_m').value)
        if self.park_settled > 0:
            self.cmd_pub.publish(Twist())
        elif dist < creep_r and abs(yaw_err) < math.radians(50.0):
            self._set_planner_pause(True)
            cmd = Twist()
            if along > 0.02 and not self._park_front_blocked():
                cmd.linear.x = min(float(self.get_parameter('park_creep_speed_mps').value), max(0.03, 0.6 * along))
                # aim at the axis point 0.4 m ahead: heading error + lateral offset term, bounded
                cmd.angular.z = float(max(-0.3, min(0.3, 1.2 * yaw_err + 1.5 * lat)))
            elif not aligned:
                cmd.angular.z = float(math.copysign(max(0.12, min(0.3, abs(yaw_err))), yaw_err))
            self.cmd_pub.publish(cmd)
        else:
            self._set_planner_pause(False)      # farther out, or badly turned: the planner (with obstacle avoidance) drives

    def _refine_park_slot(self):
        """P-sign slot only: find the P pole again in the current LiDAR clusters (pole-size cluster within park_refine_radius_m of the
        stored pole) and put the slot back on it (standoff from the pole centre to the nose). Short range = a better pole position than the
        3 m read; this also takes out odometry drift since the read. Returns the new slot (x, y) or None."""
        ps = getattr(self, '_park_slot', None)
        if ps is None or self.current_pose is None:
            return None
        (sx, sy), fyaw, (px, py) = ps
        t, obs = getattr(self, '_pole_obs', (-1e9, []))
        if self._now() - t > 0.5:
            return None
        gp = self.get_parameter
        rover = self._rover_xyyaw()
        lx = float(gp('lidar_x').value)
        best = None
        for x, y, r in obs:
            if 2.0 * float(r) > float(gp('sign_pole_max_width_m').value):
                continue
            wx, wy = to_world(rover, (float(x) + lx, float(y)))
            d = math.hypot(wx - px, wy - py)
            if d <= float(gp('park_refine_radius_m').value) and (best is None or d < best[0]):
                best = (d, wx, wy)
        if best is None:
            return None
        _, wx, wy = best
        slot, _, _ = parking_slot((wx, wy), (-math.cos(fyaw), -math.sin(fyaw)), float(gp('parking_standoff_m').value),
                                  float(gp('parking_nose_m').value), 0.0)
        self._park_slot = (slot, fyaw, (wx, wy))
        return slot

    def _park_front_blocked(self) -> bool:
        """A LiDAR point within park_front_clear_m in front of the footprint (and inside its width + 0.1 m)."""
        t, obs = getattr(self, '_pole_obs', (-1e9, []))
        if self._now() - t > 0.5:
            return False
        lx = float(self.get_parameter('lidar_x').value)
        front = float(self.get_parameter('parking_nose_m').value)
        half_w = geo('footprint_width', 0.71) / 2.0 + 0.1
        clear = float(self.get_parameter('park_front_clear_m').value)
        for x, y, r in obs:
            bx, by = float(x) + lx, float(y)
            if abs(by) <= half_w + float(r) and front - float(r) <= bx <= front + clear + float(r):
                return True
        return False

    def _enter_payload_grasp(self):
        """Common entry into PAYLOAD_GRASP: from the waypoint-reached branch and from the early payload trigger."""
        self.state = CompetitionState.PAYLOAD_GRASP
        self.grasp_substep = 0
        self.grasp_timer = 0
        self.vg_stage, self.vg_ticks, self.vg_lost, self.vg_hist, self.vg_start = 'FIND', 0, 0, [], None
        self.vg_staged, self.vg_goal, self.vg_stage_n, self.vg_saved = False, None, 0, None
        self.vg_target_obj, self.vg_recheck, self.vg_switched = None, False, False
        self.vg_prepose, self.vg_prepose_future = None, None
        self.vg_pickup_future = None
        self.vg_ik, self.vg_runner, self.vg_target, self.vg_fail, self.vg_done_ticks = {}, None, None, '', 0
        self.vg_enter_t = self.get_clock().now().nanoseconds * 1e-9
        self.track.clear()
        self.arm_status = ''
        self.vg_blind = False
        self.station_peds, self.vg_back_m = [], None
        self.vg_back_m = float(self.get_parameter('grasp_back_m').value)
        self.payload_hits.clear()
        gp = self.get_parameter
        self.ledger = PickLedger(float(gp('payload_reject_radius_m').value), int(gp('payload_max_count').value))
        self._set_planner_pause(True)          # the grasp controller owns /cmd_vel until the payload is secured
        self.cmd_pub.publish(Twist())
        self._arm_send(STOW, True)            # arm out of the camera view before anything else (no-op when it is already stowed)
        self.get_logger().info('Entering PAYLOAD_GRASP sequence.')

    def _finish_grasp(self, ok: bool = True, why: str = ''):
        """End of one pick attempt. Records the object (odom position, result), then looks for the next payload (back to FIND) or
        leaves PAYLOAD_GRASP. LEGACY (payload never seen) never loops."""
        self.cmd_pub.publish(Twist())
        est = self.track.estimate()
        if getattr(self, 'vg_blind', False):
            est = None                            # blind grab: the payload was never seen, nothing to record or loop over
        if est is not None and self.vg_stage != 'LEGACY':
            self.get_logger().info(self.ledger.add(est, ok, why))
            run = getattr(self, 'vg_runner', None)
            failed = self.ledger.count - self.ledger.secured
            leave, reason = pl.station_leave(getattr(run, 'regrips', 0), int(self.get_parameter('regrip_max').value), failed, True,
                                             int(self.get_parameter('station_max_failed_picks').value))
            if not ok and leave:
                self.get_logger().warn(f'Payload station skipped: {reason}; continuing the route.')
                self._leave_payload_grasp(ok, why)
                return
            n_slots = len(awg.slots_from_flat(self.get_parameter('payload_slots_xy').value))
            if str(self.get_parameter('grasp_mode').value) == 'waypoint' and awg.area_full(self.ledger.secured, n_slots):
                self.get_logger().info(f'Payload area full ({self.ledger.secured} of {n_slots} slots); carrying them to the end.')
                self._leave_payload_grasp(ok, why)
                return
            if self.ledger.may_try_more():
                self.get_logger().info(('Payload secured!' if ok else f'Payload NOT secured ({why}).') + ' Looking for the next payload.')
                self._restart_find()
                return
            self.get_logger().info(f'Payload count limit {self.ledger.max_count} reached.')
        self._leave_payload_grasp(ok, why)

    def _start_waypoint_grab(self, blind=False):
        """Fixed-pose waypoint grab for the next object: poses from the NOMINAL spot (not the camera estimate) and the next free slot."""
        gp = self.get_parameter
        target = awg.nominal_target(gp('grasp_arm_x_m').value, gp('payload_base_z_m').value, gp('grasp_object_height_m').value, ARM_BASE_Z)
        hold = {'x': 0.0, 'y': 0.0, 'phi': float(gp('holding_phi').value), 'clear_m': float(gp('holding_clear_m').value),
                'radius_m': float(gp('payload_radius_m').value), 'height_m': float(gp('grasp_object_height_m').value)}
        slots = awg.slots_from_flat(gp('payload_slots_xy').value)
        k = self.ledger.secured if hasattr(self, 'ledger') else 0
        self.vg_blind = bool(blind)
        if k >= len(slots):
            self.vg_fail, self.vg_stage, self.vg_ticks = 'payload area full', 'RECOVER', 0
            return
        qs, bad = awg.fixed_poses(target, slots[k], grasp_dz=float(gp('grasp_dz_m').value), pre_dz=float(gp('grasp_pre_dz_m').value),
                                  lift_dz=float(gp('grasp_lift_dz_m').value), phi=float(gp('grasp_phi').value), holding=hold)
        if qs is None:
            self.get_logger().error(f'Waypoint grab: pose {bad} out of reach for slot {k} {slots[k]}.')
            self.vg_fail, self.vg_stage, self.vg_ticks = f'{bad} out of reach', 'RECOVER', 0
            return
        self.vg_runner = awg.WaypointGraspRunner(awg.waypoint_stages(qs), grip_min_a=float(gp('grip_min_current_a').value),
                                                 slip_a=float(gp('grip_slip_a').value), slip_ticks=int(gp('grip_slip_ticks').value),
                                                 regrip_max=int(gp('regrip_max').value))
        self.vg_stage, self.vg_ticks = 'REACH', 0
        self.get_logger().info(f'Waypoint grab: fixed poses for the nominal spot ({target[0]:.2f}, {target[1]:.2f}, {target[2]:.2f}), '
                               f'slot {k + 1} of {len(slots)} at ({slots[k][0]:.2f}, {slots[k][1]:.2f}); reaching.')

    def _fwd_dist(self):
        """Signed distance (m) the rover has moved along its heading since FIND started (negative = backed up)."""
        if self.vg_start is None or self.current_pose is None:
            return 0.0
        yaw = self._rover_xyyaw()[2]
        return (self.current_pose.pose.position.x - self.vg_start[0]) * math.cos(yaw) + (self.current_pose.pose.position.y - self.vg_start[1]) * math.sin(yaw)

    def _restart_find(self):
        """Back to FIND for the next object: same pause, arm already at the stow pose, no creep (see execute_vision_grasp)."""
        self.vg_stage, self.vg_ticks, self.vg_lost, self.vg_hist, self.vg_start = 'FIND', 0, 0, [], None
        self.vg_staged, self.vg_goal, self.vg_stage_n, self.vg_saved = False, None, 0, None
        self.vg_target_obj, self.vg_recheck, self.vg_switched = None, False, False
        self.vg_prepose, self.vg_prepose_future, self.vg_pickup_future = None, None, None
        self.vg_ik, self.vg_runner, self.vg_target, self.vg_fail, self.vg_done_ticks = {}, None, None, '', 0
        self.vg_enter_t = self.get_clock().now().nanoseconds * 1e-9
        self.vg_more_t0 = 0
        self.track.clear()
        self.payload_hits.clear()
        # re-find (2026-12-23): drop camera_node's lock on the old object, and back up until the remaining pedestals leave the LiDAR self-mask
        pl.release_camera_lock(self._set_planner_pause)
        gp = self.get_parameter
        tried = [e[1] for e in self.ledger.entries]
        rest = [p for p in getattr(self, 'station_peds', []) if all(math.hypot(p[0] - t[0], p[1] - t[1]) > float(gp('payload_reject_radius_m').value) for t in tried)]
        rover = self._rover_xyyaw()
        need = pl.backup_distance([world_to_rover(rover, p) for p in rest], 0.5 * float(geo('footprint_length', 0.98)), 0.5 * float(geo('footprint_width', 0.71)),
                                  float(geo('lidar_self_margin', 0.03)))
        self.vg_back_m = max(float(gp('grasp_back_m').value), need)
        self.get_logger().info(f'Re-find: camera lock released; {len(rest)} pedestal(s) left at the station, backing up {self.vg_back_m:.2f} m '
                               f'(self-mask clear needs {need:.2f} m).')

    def _leave_payload_grasp(self, ok: bool = True, why: str = '', report_result: bool = True):
        self.backoff_ticks = 40              # planner stays paused: back straight off the pedestal 0.6 m first (the planner cannot reverse)
        self.cmd_pub.publish(Twist())
        if self.ledger.count > 1 or not report_result:
            self.get_logger().info(self.ledger.summary() + '.')
        if not report_result:
            self.get_logger().info('Resuming navigation.')
        elif ok:
            self.get_logger().info('Payload secured! Resuming navigation.')
        else:
            self.get_logger().error(f'Payload NOT secured ({why}). Resuming navigation.')

    def _plan_staging(self, est):
        """('go' | 'stage' | 'blocked', (sx, sy, theta) | None) for the final run at `est` (odom), given the known pedestals (seen by the LiDAR or
        already picked from). Nothing known beside the target = 'go' (the single-object path is unchanged)."""
        gp = self.get_parameter
        if not bool(gp('grasp_stage_enable').value) or self.current_pose is None:
            return 'go', None
        r = float(gp('pedestal_radius_m').value)
        keep = [(e[1][0], e[1][1], r) for e in self.ledger.entries]
        keep += self.obs_mem.circles(self.get_clock().now().nanoseconds * 1e-9)     # unpicked neighbours (and the picked pedestals again)
        near = [c for c in keep if math.hypot(c[0] - est[0], c[1] - est[1]) <= float(gp('grasp_stage_keep_radius_m').value)]
        if not near:
            return 'go', None
        status, goal = approach_plan(self._rover_xyyaw(), est, near, float(gp('grasp_arm_x_m').value) + ARM_BASE_X,
                                     stage_m=float(gp('grasp_stage_extra_m').value), margin=float(gp('grasp_stage_margin_m').value),
                                     staged=self.vg_recheck, stage_left=self.vg_stage_n < int(gp('grasp_stage_max').value))
        if status != 'go':
            self.get_logger().info('Vision grasp: keep-out circles near the payload: ' + ', '.join(f'({c[0]:.2f}, {c[1]:.2f}, r {c[2]:.2f})' for c in near))
        return status, goal

    def _publish_stage_goal(self, x, y, yaw):
        from geometry_msgs.msg import Vector3
        wp = PoseStamped()
        wp.header.stamp = self.get_clock().now().to_msg()
        wp.header.frame_id = 'odom'
        wp.pose.position.x, wp.pose.position.y = float(x), float(y)
        wp.pose.orientation.w = 1.0
        hd = Vector3(); hd.x, hd.y, hd.z = float(x), float(y), float(yaw)
        self.heading_pub.publish(hd)
        self.wp_pub.publish(wp)

    def _grasp_location_gate(self):
        """Gate 4 for the current /payload_target. Station = the 'Payload Station' waypoint."""
        if self.current_pose is None:
            return False, 'no pose'
        st = next(((w[0], w[1]) for w in self.waypoints if 'Payload Station' in str(w[2])), None)
        if st is None:
            return False, 'no payload station waypoint'
        gp = self.get_parameter
        radius = float(gp('grasp_station_radius_m').value)
        if self.vg_staged:                      # a staging point can lie further out (it keeps the rover clear of known pedestals)
            radius = max(radius, float(gp('grasp_stage_station_radius_m').value))
        return grasp_location_ok(
            (self.current_pose.pose.position.x, self.current_pose.pose.position.y), st,
            radius, float(self.payload_target[2]),
            float(gp('payload_base_z_m').value), float(gp('grasp_object_height_m').value),
            float(gp('arm_base_z_m').value), float(gp('grasp_z_tol_m').value))

    def execute_vision_grasp(self):
        """One-shot pick and place. FIND (arm to the stow pose = out of the camera view, stand still, lock the payload) -> APPROACH (ONE
        continuous move, payload tracked in the odom frame, so the arm or a gap in detections does not lose it) -> SETTLE (stand still,
        final target) -> IK -> REACH (pre-grasp, reach, close, lift, carry to the ASSUMED holding area on the deck, release, back up,
        fold, stow). Only a real failure stops the sequence (grip current, stalled arm, payload gone). Payload never seen, or no IK
        service -> the old fixed-pose sequence (LEGACY) so the mission never hangs here."""
        now = self.get_clock().now().nanoseconds * 1e-9
        gp = self.get_parameter
        self.vg_ticks += 1
        want_x = float(gp('grasp_arm_x_m').value)

        def to_legacy(why):
            if str(gp('grasp_mode').value) == 'waypoint':
                leave, reason = pl.station_leave(0, 0, 0, self.ledger.count > 0)
                if leave:
                    self.get_logger().warn(f'Payload station skipped: {reason} ({why}); continuing the route.')
                    self._leave_payload_grasp(report_result=False)
                    return
                self.get_logger().warn(f'Vision grasp: {why}; blind fixed-pose waypoint grab at the nominal spot.')
                self._start_waypoint_grab(blind=True)
                return
            self.get_logger().warn(f'Vision grasp: {why}; falling back to the fixed-pose sequence.')
            self.vg_stage = 'LEGACY'
            self.grasp_substep = 0
            self.grasp_timer = 0
            self.cmd_pub.publish(Twist())

        def recover(why):
            self.get_logger().error(f'Vision grasp: FAILED: {why}')
            self.vg_fail, self.vg_stage, self.vg_ticks = why, 'RECOVER', 0
            self.cmd_pub.publish(Twist())

        est = self.track.estimate()
        if self.vg_stage == 'FIND':
            if self.vg_ticks % 10 == 1:
                self._arm_send(STOW, True)
            if self.vg_start is None and self.current_pose is not None:
                self.vg_start = (self.current_pose.pose.position.x, self.current_pose.pose.position.y)
                self.vg_phase = 'BACK'              # search order: stand, back up grasp_back_m (a payload closer than the detector's range), then creep forward
                if self.ledger.count == 0 and not self.vg_staged and abs(self._yaw_err_to(self._station_yaw())) > 0.2:
                    self.vg_phase = 'TURN'          # S9 run 12: the planner could not turn to west at the station (tape): face the bay first
            settle = 10.0 * float(gp('payload_arm_settle_s').value)
            if self.vg_ticks <= settle or not (self._arm_at(STOW) or self.vg_ticks > 60):
                self.cmd_pub.publish(Twist())      # settle dwell: arm stowed, camera ARMED and locking before anything moves
                return
            sw = self.vg_target_obj
            if sw is not None and not self.vg_switched and sw.should_switch(self.track.count, self.vg_ticks / 10.0, float(gp('grasp_relock_wait_s').value),
                                                                           int(gp('approach_min_samples').value)):
                self.track, self.vg_est_z = sw.other, sw.other_z
                est = self.track.estimate()
                self.vg_target_obj = StageTarget(est, float(gp('grasp_stage_gate_m').value))
                self.vg_switched, self.vg_recheck, self.vg_saved = True, False, None
                self.vg_stage_n = max(0, int(gp('grasp_stage_max').value) - 1)        # one staging move for the new object
                self.get_logger().warn(f'Vision grasp: staged object not seen again; taking the one at ({est[0]:.2f}, {est[1]:.2f}), planning its approach.')
            if est is not None and self.track.count >= int(gp('approach_min_samples').value):
                self.cmd_pub.publish(Twist())
                self.vg_saved = None
                status, goal = self._plan_staging(est)
                if status == 'blocked':
                    recover('no clear approach to the payload (the footprint would hit a pedestal)')
                    return
                if status == 'stage':
                    if self.vg_target_obj is None:
                        self.vg_target_obj = StageTarget(est, float(gp('grasp_stage_gate_m').value))
                    self.vg_goal, self.vg_stage, self.vg_ticks = goal, 'STAGE', 0
                    self.vg_stage_n += 1
                    self._set_planner_pause(False)          # the planner drives to the staging point (it knows the pedestals from the LiDAR)
                    self.get_logger().info(f'Vision grasp: a known pedestal blocks the straight approach; staging at ({goal[0]:.2f}, {goal[1]:.2f}), '
                                           f'final heading {goal[2]:.2f} rad.')
                    return
                if self.vg_target_obj is not None:
                    self.vg_target_obj.xy = (float(est[0]), float(est[1]))    # the gate follows the fresh lock (odometry drifts over the move)
                self.vg_stage, self.vg_ticks, self.vg_lost = 'APPROACH', 0, 0
                self.get_logger().info(f'Vision grasp: payload seen ({self.track.count} samples), approaching.')
                return
            if self.vg_staged and self.vg_saved and self.vg_ticks > 10.0 * float(gp('grasp_relock_wait_s').value):
                self.get_logger().warn('Vision grasp: no new lock at the staging point; using the lock from before the move.')
                self.track.samples.extend(self.vg_saved)
                self.track.last_t = now
                self.vg_saved = None
                return
            if self.vg_staged and self.ledger.count == 0:
                self.cmd_pub.publish(Twist())       # first object, at the staging point: stand and lock (no back-up, no creep)
                if self.vg_ticks > 10.0 * float(gp('grasp_find_timeout_s').value):
                    to_legacy('payload not seen at the staging point')
                return
            if self.ledger.count > 0:
                # next object: stand still (no creep, no LEGACY); no new payload confirmed within payload_more_wait_s = done
                # the rover stands at the pedestal after the pick (0.5 m: too close for the shape detector, the next object is out of the
                # field of view): back up grasp_back_m first, the wait for a new payload starts when the backing is done
                if self.vg_staged:                  # at the staging point (about 1 m from the object): stand and lock, backing up would leave the detection range
                    cmd_more, backed = Twist(), True
                else:
                    cmd_more, backed = more_search_command(self._fwd_dist(), getattr(self, 'vg_back_m', float(gp('grasp_back_m').value)), float(gp('grasp_more_back_v').value))
                self.cmd_pub.publish(cmd_more)
                if not backed:
                    self.vg_more_t0 = self.vg_ticks
                    return
                if wait_for_more((self.vg_ticks - max(settle, getattr(self, 'vg_more_t0', 0))) / 10.0, float(gp('payload_more_wait_s').value)) == 'LEAVE':
                    self.get_logger().info('No further payload confirmed.')
                    self._leave_payload_grasp(report_result=False)
                return
            crept = 0.0
            if self.vg_start is not None and self.current_pose is not None:
                crept = math.hypot(self.current_pose.pose.position.x - self.vg_start[0],
                                   self.current_pose.pose.position.y - self.vg_start[1])
            cmd = Twist()
            fwd = self._fwd_dist()
            if self.vg_phase == 'TURN':
                err = self._yaw_err_to(self._station_yaw())
                if abs(err) < 0.1 or self.vg_ticks > 300:
                    self.vg_phase = 'BACK'
                    self.vg_ticks = int(settle) + 1  # the 5 s stand of the BACK phase starts now (a lock while turning returns above)
                else:
                    cmd.angular.z = math.copysign(min(0.4, max(0.15, abs(err))), err)
            if self.vg_phase == 'BACK' and self.vg_ticks > 50:      # stand 5 s first: the lock needs 5 stable frames
                if fwd > -float(gp('grasp_back_m').value):
                    cmd.linear.x = -0.08            # the shape detector ranges the payload from its pedestal foot: closer than ~0.55 m it sees nothing
                else:
                    self.vg_phase = 'FWD'
            if self.vg_phase == 'FWD' and self.vg_ticks > 20 and fwd < float(gp('grasp_search_m').value):
                cmd.linear.x = 0.08                 # creep (<= 0.08 m/s) up to grasp_search_m ahead of the FIND start until the camera sees the payload
            self.cmd_pub.publish(cmd)
            if self.vg_ticks > 10.0 * float(gp('grasp_find_timeout_s').value) or (
                    self.vg_ticks > 60 and self.vg_phase == 'FWD' and fwd >= float(gp('grasp_search_m').value)):
                to_legacy(f'payload not seen (crept {crept:.2f} m)')

        elif self.vg_stage == 'STAGE':
            sx, sy, th = self.vg_goal
            if self.current_pose is None:
                return
            if self.vg_ticks % 10 == 1:
                self._publish_stage_goal(sx, sy, th)
            rx, ry, ryaw = self._rover_xyyaw()
            arrived = at_stage_goal((rx, ry, ryaw), (sx, sy, th))
            timed_out = self.vg_ticks > float(gp('grasp_stage_timeout_s').value) * 10.0
            if arrived or timed_out:
                self._set_planner_pause(True)
                self.cmd_pub.publish(Twist())
                self.get_logger().info('Vision grasp: ' + ('at the staging point' if arrived else 'staging timed out') + f' ({rx:.2f}, {ry:.2f}, yaw {ryaw:.2f}); approaching the locked payload.')
                self.vg_staged, self.vg_recheck = True, True
                self.vg_stage, self.vg_ticks, self.vg_start, self.vg_phase = 'FIND', 0, None, 'BACK'
                self.vg_enter_t = now
                # lock again from the new place: the wheel odometry drifts over the move (S4b: 0.1-0.2 m after 2 m with turns), so the old track
                # is stale in the odom frame. It is kept as a fallback (from the new side neighbouring objects can merge in the image).
                self.vg_saved = list(self.track.samples)
                self.track.clear()
                self.payload_hits.clear()

        elif self.vg_stage == 'APPROACH':
            if self.vg_ticks > float(gp('approach_timeout_s').value) * 10.0:
                recover('approach timed out')
                return
            if est is None or self.current_pose is None:
                self.cmd_pub.publish(Twist())
                return
            tgt = world_to_arm(self._rover_xyyaw(), est)
            unseen = now - (self.track.last_t if self.track.last_t is not None else now)
            if unseen > 1.0:
                vis = self._predict_payload_view(tgt)
                if payload_gone(vis, unseen, float(gp('payload_gone_s').value)):
                    recover(f'payload gone (predicted visible, not detected for {unseen:.1f} s)')
                    return
                self.get_logger().info(f'Vision grasp: payload not detected for {unseen:.1f} s, predicted {vis}: driving on the tracked position.',
                                       throttle_duration_sec=2.0)
            v, w, done = approach_command(tgt, want_x, v_max=float(gp('approach_v_max_mps').value))
            self.get_logger().info(f'Vision grasp: target ({tgt[0]:.3f}, {tgt[1]:.3f}) sigma {self.track.sigma():.3f} m, cmd v {v:.2f} w {w:.2f}',
                                   throttle_duration_sec=1.0)
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = float(v), float(w)
            self.cmd_pub.publish(cmd)
            self.vg_done_ticks = self.vg_done_ticks + 1 if done else 0
            if self.vg_done_ticks >= 3:
                self.cmd_pub.publish(Twist())
                self.vg_stage, self.vg_ticks, self.vg_done_ticks = 'SETTLE', 0, 0

        elif self.vg_stage == 'SETTLE':
            self.cmd_pub.publish(Twist())
            if self.vg_ticks < 10.0 * float(gp('approach_settle_s').value) or est is None or self.current_pose is None:
                return
            tx, ty = world_to_arm(self._rover_xyyaw(), est)
            tz = self.vg_est_z
            self.vg_target = (tx, ty, tz)
            self.get_logger().info(f'Vision grasp: aligned, target in arm frame ({tx:.3f}, {ty:.3f}, {tz:.3f}), sigma {self.track.sigma():.3f} m; picking.')
            hold = {'x': float(gp('holding_x_m').value), 'y': float(gp('holding_y_m').value), 'phi': float(gp('holding_phi').value),
                    'clear_m': float(gp('holding_clear_m').value), 'radius_m': float(gp('payload_radius_m').value),
                    'height_m': float(gp('grasp_object_height_m').value)}
            poses = reach_poses((tx + float(gp('grasp_tool_dx_m').value), ty, tz), grasp_dz=float(gp('grasp_dz_m').value), pre_dz=float(gp('grasp_pre_dz_m').value),
                                lift_dz=float(gp('grasp_lift_dz_m').value), phi=float(gp('grasp_phi').value), holding=hold)
            if str(gp('grasp_mode').value) == 'waypoint':
                self._start_waypoint_grab()
                return
            if not self.ik_client.service_is_ready():
                to_legacy('/solve_ik not available')
                return
            self.vg_ik = {}
            for name, (x, y, z, phi) in poses.items():
                rq = SolveIK.Request()
                rq.x, rq.y, rq.z, rq.phi = float(x), float(y), float(z), float(phi)
                self.vg_ik[name] = self.ik_client.call_async(rq)
            self.vg_stage, self.vg_ticks = 'IK', 0

        elif self.vg_stage == 'IK':
            self.cmd_pub.publish(Twist())
            if not all(f.done() for f in self.vg_ik.values()):
                if self.vg_ticks > self.ik_pending_timeout_s * 10.0:
                    recover('IK service timeout')
                return
            qs = {}
            for name, f in self.vg_ik.items():
                r = f.result()
                if r is None or not r.success:
                    recover(f'IK failed for {name}: {None if r is None else r.message}')
                    return
                qs[name] = [float(v) for v in r.joint_angles]
            self.vg_runner = ReachRunner(build_stages(qs), grip_min_a=float(gp('grip_min_current_a').value))
            self.vg_stage, self.vg_ticks = 'REACH', 0
            self.get_logger().info('Vision grasp: IK solved for pre-grasp, grasp, lift, holding area; reaching.')

        elif self.vg_stage == 'REACH':
            self.cmd_pub.publish(Twist())
            run = self.vg_runner
            prev = run.stage.name
            if isinstance(run, awg.WaypointGraspRunner):
                fb = getattr(self, 'arm_fb', None)
                q, close, status, name = run.step(awg.Feedback.from_msg(fb) if fb is not None else awg.Feedback(STOW, estimate_valid=False))
                while run.events:
                    self.get_logger().warn('Waypoint grab: ' + run.events.pop(0))
            else:
                q, close, status, name = run.step(self.arm_q if self.arm_q is not None else STOW, self.arm_grip, self.arm_grip_a)
            self._arm_send(q, close)
            if name != prev:
                self.get_logger().info(f'Vision grasp: arm stage {prev} done -> {name}.')
            if status == 'DONE':
                self.get_logger().info('Vision grasp: payload released on the holding area, arm at the reset (stow) pose.')
                self._finish_grasp()
            elif status.startswith('FAILED'):
                recover(status)
            elif self.vg_ticks > 900 + 300 * int(gp('regrip_max').value):
                recover('reach sequence timed out')

        elif self.vg_stage == 'RECOVER':
            # real failure: open the gripper, fold the arm up and back to the stow pose, then carry on with the mission
            self.cmd_pub.publish(Twist())
            self._arm_send(STOW, True)
            if self.vg_ticks > 60 or (self.vg_ticks > 10 and self._arm_at(STOW)):
                self._finish_grasp(False, self.vg_fail)

    def execute_grasp_sequence(self):
        # 4-Step Grasping Sequence: Open -> Reach -> Grasp -> Stowed Lift
        self.grasp_timer += 1
        if self.grasp_substep == 0:
            # Step 0: Open gripper, extend arm forward
            arm_msg = ArmCommand()
            arm_msg.joint_angles = [0.0, 0.35, -0.70, 0.35]
            if ARM_DOF == 3:
                arm_msg.joint_angles[3] = float(WRIST_FIXED)
            if ARM_DOF == 3:
                arm_msg.joint_angles[3] = float(WRIST_FIXED)
            arm_msg.gripper_close = False
            self.arm_pub.publish(arm_msg)
            if self.grasp_timer > 20:  # 2 seconds
                self.grasp_substep = 1
                self.grasp_timer = 0
                self.get_logger().info('Arm positioned at object. Closing gripper.')

        elif self.grasp_substep == 1:
            # Step 1: Close gripper around object
            arm_msg = ArmCommand()
            arm_msg.joint_angles = [0.0, 0.35, -0.70, 0.35]
            arm_msg.gripper_close = True
            self.arm_pub.publish(arm_msg)
            if self.grasp_timer > 20:
                self.grasp_substep = 2
                self.grasp_timer = 0
                self.get_logger().info('Gripper secured. Lifting arm to transport pose.')

        elif self.grasp_substep == 2:
            # Step 2: Lift arm into carrying position
            arm_msg = ArmCommand()
            arm_msg.joint_angles = [0.0, 1.10, -1.20, 0.10]
            if ARM_DOF == 3:
                arm_msg.joint_angles[3] = float(WRIST_FIXED)
            arm_msg.gripper_close = True
            self.arm_pub.publish(arm_msg)
            if self.grasp_timer > 20:
                self._finish_grasp()

    def _yaw_err_to(self, want: float) -> float:
        y = self._pose_yaw()
        return math.atan2(math.sin(want - y), math.cos(want - y))

    def _station_yaw(self) -> float:
        """Heading wanted at the payload station: the description of the station waypoint that started PAYLOAD_GRASP (a 'yaw=<deg>' in it
        wins), else the first 'Payload Station' waypoint from the current one on; pi (old west bay map) when no description carries yaw=."""
        wps = getattr(self, 'waypoints', None) or []
        idx = getattr(self, 'current_waypoint_idx', 0)
        descs = [str(wps[i][2]) for i in ([idx] if 0 <= idx < len(wps) else [])]
        descs += [str(w[2]) for w in wps[max(idx, 0):] if 'Payload Station' in str(w[2])]
        for d in descs:
            if 'Payload Station' in d:
                return self._approach_yaw(d)
        return self._approach_yaw('Payload Station')

    @staticmethod
    def _approach_yaw(desc: str) -> float:
        """Heading (rad, odom frame) wanted at the head-on waypoints. All face +x (east) except the payload approach: the pick bay is
        reached from the southbound lane, so CP5a faces south."""
        m = re.search(r'yaw=(-?[0-9.]+)', desc)
        if m:
            return math.radians(float(m.group(1)))   # route_file maps: "Parking Bay yaw=-90" = heading in degrees (odom frame)
        if 'Payload Station' in desc:
            return math.pi                 # pick bay: rover heading WEST, payload at x=35 in front
        return -math.pi / 2.0 if 'Payload Approach' in desc else 0.0

    def publish_waypoint(self, quiet: bool = False):
        if self.current_waypoint_idx < len(self.waypoints):
            x, y, desc = self.waypoints[self.current_waypoint_idx]
            wp = PoseStamped()
            wp.header.stamp = self.get_clock().now().to_msg()
            wp.header.frame_id = 'odom'
            wp.pose.position.x = float(x)
            wp.pose.position.y = float(y)
            wp.pose.orientation.w = 1.0
            if 'yaw=' in desc or 'Parking Bay' in desc or 'Bridge Entry' in desc or 'Tunnel Entry' in desc or 'Payload Approach' in desc or 'Parking Approach' in desc or 'Decision Zone Entry' in desc or 'Payload Station' in desc:   # any "yaw=<deg>" waypoint, or park aligned with the bay axis (+x): the planner turns on the spot at the goal
                from geometry_msgs.msg import Vector3
                hd = Vector3(); hd.x, hd.y, hd.z = float(x), float(y), float(self._approach_yaw(desc))
                self.heading_pub.publish(hd)
            self.wp_pub.publish(wp)
            if not quiet:
                self.get_logger().info(f'Navigating to Waypoint [{self.current_waypoint_idx}]: {desc} ({x:.2f}, {y:.2f})')


def main(args=None):
    rclpy.init(args=args)
    node = TaskStateMachineNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
