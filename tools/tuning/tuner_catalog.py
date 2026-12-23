"""Parameter catalogue of the IGVC tuning GUI (pure Python: no Qt, no rclpy).

Every entry names a parameter that a node really declares with declare_parameter (tests/test_tuner_profiles.py checks it:
name exists, literal default equal, restart flag equal to what the code does).
Min / max / step are sane editor limits taken from the tuning guide and the code comments. They are not hard node limits.

restart=True  : the node reads the value once (in __init__ or on its first image). Set it live: the node keeps the new value
                but does NOT use it until the node restarts.
restart=False : the node reads it again on every cycle (or has a set-parameters callback): live.
"""
from collections import OrderedDict

TAB_DRIVE = 'Drive / motor model'
TAB_LOC = 'Localization'
TAB_PLANNER = 'Planner'
TAB_LANE = 'Lane'
TAB_OBST = 'Obstacles / movers'
TAB_SIGNS = 'Signs & state machine'
TAB_SERIAL = 'Serial bridge'

TABS = [TAB_DRIVE, TAB_LOC, TAB_PLANNER, TAB_LANE, TAB_OBST, TAB_SIGNS, TAB_SERIAL]

# The nodes whose red / green state the connection bar shows.
EXPECTED_NODES = [
    'serial_bridge_node', 'pose_estimator_node', 'local_planner_node', 'task_state_machine_node',
    'lane_estimator_node', 'lidar_obstacle_node', 'dynamic_obstacle_node', 'camera_node',
    'checkpoint_correction_node', 'slip_detector_node',
]

# Source file of every node that has parameters in the catalogue (relative to the repo root).
NODE_SOURCES = {
    'serial_bridge_node': 'src/igvc_control/igvc_control/serial_bridge_node.py',
    'pose_estimator_node': 'src/igvc_localization/igvc_localization/pose_estimator_node.py',
    'slip_detector_node': 'src/igvc_localization/igvc_localization/slip_detector_node.py',
    'checkpoint_correction_node': 'src/igvc_localization/igvc_localization/checkpoint_correction_node.py',
    'local_planner_node': 'src/igvc_planning/igvc_planning/local_planner_node.py',
    'task_state_machine_node': 'src/igvc_planning/igvc_planning/task_state_machine_node.py',
    'lane_estimator_node': 'src/igvc_perception/igvc_perception/lane_estimator_node.py',
    'lidar_obstacle_node': 'src/igvc_perception/igvc_perception/lidar_obstacle_node.py',
    'dynamic_obstacle_node': 'src/igvc_perception/igvc_perception/dynamic_obstacle_node.py',
    'camera_node': 'src/igvc_perception/igvc_perception/camera_node.py',
}

# Parameters that the code reads again later but that only act at start (the value is used once, e.g. to build a projection
# on the first camera image, or to set a timer period). The AST check cannot see this, so they are listed by hand.
STARTUP_ONLY_EVEN_IF_READ_LATER = {
    ('lane_estimator_node', n) for n in ('publish_rate_hz', 'cam_x', 'cam_z', 'cam_pitch', 'hfov', 'x_max', 'assumed_width', 'down_cam_x', 'down_cam_y', 'down_cam_z', 'down_cam_pitch',
                                  'down_hfov', 'intrinsics_file', 'down_intrinsics_file', 'down_x_min', 'down_x_max', 'down_assumed_width', 'down_min_len_m', 'down_stripe_min_len_m',
                                  'down_single_min_len', 'down_full_len')
} | {('task_state_machine_node', 'arm_enabled')}      # arm_enabled: __init__ decides the stow / grasp set-up, later reads only gate it
# Parameters read only in __init__ but kept live by an add_on_set_parameters_callback.
LIVE_VIA_CALLBACK = {('local_planner_node', n) for n in ('boundary_margin_m', 'ultrasonic_enabled', 'ultrasonic_mem_s', 'ultrasonic_range_max_use_m',
                                                           'ultrasonic_point_radius_m', 'ultrasonic_clear_margin_m',
                                                           'ultrasonic_min_range', 'ultrasonic_fov', 'chassis_length', 'chassis_width', 'ultrasonic_corner_inset_x',
                                                           'ultrasonic_corner_inset_y', 'ultrasonic_rear_inset_x', 'ultrasonic_fl_yaw', 'ultrasonic_fr_yaw',
                                                           'ultrasonic_rl_yaw', 'ultrasonic_rr_yaw', 'ultrasonic_rear_yaw')}


class Param:
    """One tunable parameter. kind: 'float', 'int', 'bool', 'str', 'choice'."""
    __slots__ = ('tab', 'node', 'name', 'kind', 'default', 'lo', 'hi', 'step', 'unit', 'desc', 'restart', 'choices', 'decimals')

    def __init__(self, tab, node, name, kind, default, lo, hi, step, unit, desc, restart, choices=None):
        self.tab, self.node, self.name, self.kind, self.default = tab, node, name, kind, default
        self.lo, self.hi, self.step, self.unit, self.desc, self.restart = lo, hi, step, unit, desc, restart
        self.choices = choices
        self.decimals = _decimals(step) if kind == 'float' else 0

    @property
    def key(self):
        return (self.node, self.name)


def _decimals(step):
    s = ('%.6f' % step).rstrip('0')
    return max(1, len(s.split('.')[1])) if '.' in s else 1


CATALOG = []


def _f(tab, node, name, default, lo, hi, step, unit, desc, restart=True):
    CATALOG.append(Param(tab, node, name, 'float', default, lo, hi, step, unit, desc, restart))


def _i(tab, node, name, default, lo, hi, unit, desc, restart=True):
    CATALOG.append(Param(tab, node, name, 'int', default, lo, hi, 1, unit, desc, restart))


def _b(tab, node, name, default, desc, restart=True):
    CATALOG.append(Param(tab, node, name, 'bool', default, None, None, None, '', desc, restart))


def _s(tab, node, name, default, desc, restart=True):
    CATALOG.append(Param(tab, node, name, 'str', default, None, None, None, '', desc, restart))


def _c(tab, node, name, default, choices, desc, restart=True):
    CATALOG.append(Param(tab, node, name, 'choice', default, None, None, None, '', desc, restart, choices))


# ---------------------------------------------------------------- Drive / motor model (guide steps 3c, 6)
T, N = TAB_DRIVE, 'pose_estimator_node'
_c(T, N, 'speed_source', 'flow', ['flow', 'fused'], 'Where the forward speed comes from. The rover has no wheel encoders.')
_f(T, N, 'motor_gain', 1.0, 0.1, 2.0, 0.01, '', 'Achieved speed / commanded speed at nominal voltage. From the straight-run test (guide 3c).')
_f(T, N, 'motor_tau', 0.25, 0.0, 2.0, 0.01, 's', 'Drive and inertia lag of the motor model. From the step test (guide 3c).')
_f(T, N, 'motor_turn_k', 0.0, 0.0, 2.0, 0.01, 's/rad', 'Speed lost in a turn: v / (1 + k * |w|). From an arc test (guide 3c).')
_f(T, N, 'nominal_voltage', 12.0, 6.0, 30.0, 0.1, 'V', 'Battery voltage at which motor_gain was measured.')
_b(T, N, 'use_battery_voltage', True, 'Scale the motor model by /battery_voltage. Turn on only after the divider check (guide 2).')
_f(T, N, 'icr_x', 0.04, 0.0, 0.15, 0.005, 'm', 'Skid-steer side-slip point ahead of base_link. Tune until a taped circle closes (guide 6).')
_b(T, N, 'pitch_correction', True, 'Horizontal distance = ground distance x cos(IMU pitch).', False)
_f(T, N, 'cmd_timeout_s', 0.5, 0.1, 2.0, 0.05, 's', 'Motor model stops after this long without /cmd_vel. Same as the Mega watchdog.')
_f(T, N, 'wheel_radius', 0.1, 0.03, 0.3, 0.001, 'm', 'Wheel radius. The file robot_geometry.yaml is the single source (guide 1).')
N = 'slip_detector_node'
_f(T, N, 'slip_threshold', 0.25, 0.0, 1.0, 0.01, '', 'Slip ratio at or above this counts as traction loss.')
_f(T, N, 'motor_gain', 1.0, 0.1, 2.0, 0.01, '', 'Copy of the motor model gain. Keep equal to pose_estimator_node.')
_f(T, N, 'motor_tau', 0.25, 0.0, 2.0, 0.01, 's', 'Copy of the motor model lag. Keep equal to pose_estimator_node.')
_f(T, N, 'nominal_voltage', 12.0, 6.0, 30.0, 0.1, 'V', 'Copy of the nominal voltage. Keep equal to pose_estimator_node.')
_f(T, N, 'q_min', 0.3, 0.0, 1.0, 0.05, '', 'Flow samples below this quality are ignored.')
_f(T, N, 'vo_timeout', 0.5, 0.1, 3.0, 0.05, 's', 'No flow sample for this long: no slip estimate.')
_f(T, N, 'tau_s', 0.5, 0.05, 5.0, 0.05, 's', 'Smoothing time of the slip ratio.')

# ---------------------------------------------------------------- Localization (guide steps 4, 5, 7, 12)
T, N = TAB_LOC, 'pose_estimator_node'
_f(T, N, 'flow_scale_init', 1.0, 0.5, 1.5, 0.001, '', 'Start value of the flow scale. From flow_calib.py on the real floor (guide 5).')
_f(T, N, 'flow_q_min', 0.3, 0.0, 1.0, 0.05, '', 'Flow samples below this quality are ignored. Raise it on a low-texture floor.')
_f(T, N, 'flow_sigma', 0.03, 0.001, 0.5, 0.005, 'm/s', 'Flow noise at quality 1.')
_f(T, N, 'flow_model_sigma', 0.12, 0.01, 1.0, 0.01, 'm/s', 'Motor-model noise. A larger value gives the flow sensor more weight.')
_f(T, N, 'flow_timeout', 0.3, 0.05, 2.0, 0.05, 's', 'No accepted flow sample for this long: the model and the IMU carry the speed.')
_b(T, N, 'flow_accel_has_gravity', True, 'True = the IMU acceleration includes gravity. Set it to what the firmware sends (guide 4.7).')
_f(T, N, 'start_yaw', 0.0, -3.1416, 3.1416, 0.01, 'rad', 'Rover heading at the start line in the course frame (0 = facing +x).', False)
_b(T, N, 'yaw_tare_at_start', True, 'Take the first IMU yaw as the start heading.', False)
_i(T, N, 'yaw_tare_samples', 25, 1, 500, 'samples', 'IMU samples averaged for the start heading.', False)
N = 'checkpoint_correction_node'
_b(T, N, 'scan_match_enabled', True, 'LiDAR landmark fix. Turn off until a real landmark map exists (guide 12).')
_s(T, N, 'landmark_map_file', '', 'Landmark map file. Empty = igvc_bringup/config/landmark_map.yaml (the sim arena).')
_f(T, N, 'scan_match_period_s', 0.5, 0.1, 5.0, 0.1, 's', 'Time between two fix attempts.')
_f(T, N, 'scan_match_gain', 0.5, 0.0, 1.0, 0.05, '', 'Fraction of the measured offset applied per fix.')
_f(T, N, 'scan_match_search_m', 2.0, 0.2, 5.0, 0.1, 'm', 'Coarse search half-width.')
_f(T, N, 'scan_match_gate_m', 0.15, 0.02, 0.6, 0.01, 'm', 'Point-to-feature association distance.')
_i(T, N, 'scan_match_min_inliers', 15, 1, 200, 'points', 'Fewest matched points for a fix.')
_f(T, N, 'scan_match_max_rms', 0.06, 0.005, 0.3, 0.005, 'm', 'Largest match error (RMS) for a fix.')
_f(T, N, 'scan_match_min_eig', 8.0, 0.0, 100.0, 0.5, '', 'Information needed per direction before it is corrected.')
_i(T, N, 'scan_match_pole_min_features', 3, 1, 20, 'posts', 'POLE mode: fewest separate posts.')
_i(T, N, 'scan_match_pole_min_inliers', 6, 1, 100, 'points', 'POLE mode: fewest matched points.')
_f(T, N, 'scan_match_pole_min_eig', 1.5, 0.0, 50.0, 0.1, '', 'POLE mode: information needed per direction.')
_f(T, N, 'scan_match_min_step_m', 0.03, 0.0, 0.5, 0.005, 'm', 'Smaller offsets are not published.')
_f(T, N, 'scan_match_max_jump_m', 0.35, 0.05, 3.0, 0.05, 'm', 'A fix that would move the estimate more than this is held back until scan_match_confirm_k fixes in a row agree. Lower = stricter. Set it above the largest drift you expect between two fixes.')
_i(T, N, 'scan_match_confirm_k', 3, 1, 10, 'fixes', 'How many consecutive big fixes must agree (scan_match_confirm_tol_m) before a big jump is accepted. 1 = no confirmation. An alias moves from scan to scan, a real re-localisation repeats.')
_f(T, N, 'scan_match_confirm_tol_m', 0.25, 0.02, 1.0, 0.01, 'm', 'Two big fixes agree when their offsets differ by less than this.')
_f(T, N, 'scan_match_max_step_m', 0.25, 0.02, 1.0, 0.01, 'm', 'A confirmed big jump is applied in steps of at most this per fix, so the pose never snaps.')
_f(T, N, 'scan_match_ambig_ratio', 0.8, 0.5, 0.99, 0.01, '', 'Reject the fix when another distant offset scores at least this fraction of the best one (aliasing). Lower = stricter.')
_f(T, N, 'scan_match_one_axis_max_m', 0.6, 0.05, 3.0, 0.05, 'm', 'A match that constrains only one direction (one wall, one row of posts) may correct at most this far unless scan_match_one_axis_min_eig is met. Larger offsets are rejected as degenerate.')
_f(T, N, 'scan_match_one_axis_min_eig', 40.0, 1.0, 500.0, 1.0, '', 'A one-direction match may exceed scan_match_one_axis_max_m only with at least this much information (about the number of well-spread wall points). Raise it to distrust long single-wall jumps more.')
_f(T, N, 'scan_match_max_tilt_deg', 2.5, 0.0, 15.0, 0.1, 'deg', 'No fix when the scan plane tilts more than this (ramps).')
_f(T, N, 'scan_match_max_gyro', 0.3, 0.0, 3.0, 0.05, 'rad/s', 'No fix while turning faster than this.', False)
_f(T, N, 'slip_block_ratio', 0.25, 0.0, 1.0, 0.01, '', 'No fix while /slip_ratio is at or above this.')
_f(T, N, 'slip_hold_s', 3.0, 0.0, 30.0, 0.5, 's', 'No fix for this long after the last bad slip sample.')

# ---------------------------------------------------------------- Planner (guide step 11)
T, N = TAB_PLANNER, 'local_planner_node'
_f(T, N, 'max_v', 0.6, 0.05, 1.0, 0.01, 'm/s', 'Top speed. Keep it BELOW the real top speed (guide 3c, 11).')
_f(T, N, 'max_w', 1.4, 0.1, 3.0, 0.05, 'rad/s', 'Top turn rate. From the spin test (guide 3c).')
_f(T, N, 'safety_margin', 0.07, 0.0, 0.5, 0.005, 'm', 'Free space kept around the footprint. Raise it if localization error is large.')
_f(T, N, 'goal_tolerance', 0.07, 0.02, 0.5, 0.005, 'm', 'A waypoint counts as reached inside this distance.')
_f(T, N, 'horizon_s', 3.0, 0.5, 6.0, 0.1, 's', 'Length of every rollout arc.')
_f(T, N, 'max_decel', 1.2, 0.2, 3.0, 0.05, 'm/s^2', 'Braking used in the stop check. Guide: 0.8. Use the measured stopping distance (guide 3d).')
_f(T, N, 'max_accel', 100.0, 0.1, 100.0, 0.1, 'm/s^2', 'Speed ramp-up limit. 100 = off.')
_f(T, N, 'approach_v_min', 0.15, 0.02, 0.6, 0.01, 'm/s', 'Slowest approach speed near a waypoint.')
_f(T, N, 'approach_gain', 0.9, 0.1, 3.0, 0.05, '1/s', 'Approach speed cap = gain x goal distance.')
_f(T, N, 'speed_score_w', 0.15, 0.0, 2.0, 0.05, '', 'Rollout score weight of speed.')
_f(T, N, 'speed_change_w', 0.0, 0.0, 2.0, 0.05, '', 'Rollout score weight of speed change. 0 = off.')
_f(T, N, 'w_slew', 0.5, 0.0, 3.0, 0.05, 'rad/s', 'Largest turn-rate change per cycle before an arc pays steeply.', False)
_f(T, N, 'stand_still_pen', 0.4, 0.0, 2.0, 0.05, '', 'Score penalty for standing still with a far goal.', False)
_f(T, N, 'rev_accel', 0.25, 0.0, 2.0, 0.05, 'm/s^2', 'Ramp of the reverse speed. 0 = off.', False)
_b(T, N, 'early_detour', True, 'Lean around parked obstacles without waiting for the 6 s stall.', False)
_b(T, N, 'rev_commit_enabled', True, 'Blocked nose: reverse straight first to get turning room, then pass on one committed side.', False)
_f(T, N, 'rev_commit_trigger_m', 0.35, 0.1, 0.8, 0.01, 'm', 'Gap between the front edge and an obstacle ahead below which a rover that stands still starts the straight reverse.', False)
_f(T, N, 'rev_commit_turn_clear_m', 0.70, 0.3, 1.5, 0.05, 'm', 'Gap in front of the nose the reverse aims for: room to turn past the obstacle.', False)
_f(T, N, 'rev_commit_max_m', 1.0, 0.2, 2.0, 0.05, 'm', 'Longest straight reverse. It is cut to the free room behind (obstacles, tape, boundary).', False)
_f(T, N, 'rev_commit_min_m', 0.15, 0.05, 0.5, 0.01, 'm', 'Least free room behind that still allows the reverse. Less: the older back-off and escape logic runs.', False)
_f(T, N, 'rev_commit_still_s', 1.5, 0.0, 10.0, 0.1, 's', 'The rover must stand still this long, nose blocked, before the reverse starts.', False)
_i(T, N, 'rev_commit_max_tries', 3, 0, 10, '', 'Straight reverses at one obstacle within 90 s. After that the older escape logic runs.', False)
_f(T, N, 'side_hold_s', 12.0, 0.0, 60.0, 0.5, 's', 'Time the side chosen at the reverse is kept. Detour starts and side changes in that time use it: no left / right flip-flop.', False)
_f(T, N, 'side_commit_max_s', 90.0, 10.0, 600.0, 5.0, 's', 'The 14 s side commitment for a static obstacle is renewed while the same obstacle still blocks, up to this total age.', False)
_f(T, N, 'look_ext_w', 0.3, 0.0, 2.0, 0.05, '', 'Penalty for an arc whose straight continuation meets an obstacle. 0 = off.', False)
_f(T, N, 'look_ext_m', 1.2, 0.0, 4.0, 0.1, 'm', 'Length of that straight continuation.', False)
_b(T, N, 'apf_enabled', True, 'Repulsion term in the rollout score (ranks safe arcs only).', False)
_f(T, N, 'apf_w', 0.6, 0.0, 3.0, 0.05, '', 'Score weight of the repulsion.', False)
_f(T, N, 'apf_range_m', 1.5, 0.2, 4.0, 0.1, 'm', 'Obstacles farther than this do not push.', False)
_f(T, N, 'apf_front_gain', 0.5, 0.0, 5.0, 0.1, '', 'Repulsion gain, obstacle straight ahead.', False)
_f(T, N, 'apf_rear_gain', 2.0, 0.0, 5.0, 0.1, '', 'Repulsion gain, obstacle behind.', False)
_f(T, N, 'obstacle_memory_s', 1e9, 1.0, 1e9, 1.0, 's', 'How long a LiDAR point is remembered. 1e9 = the whole run.')
_f(T, N, 'memory_inside_shrink_m', 0.2, 0.0, 0.5, 0.01, 'm', 'A remembered point deeper than this inside the footprint is dropped.', False)
_f(T, N, 'pose_jump_reset_m', 1.5, 0.2, 5.0, 0.1, 'm', 'A pose step above this drops all world-frame state.')
_f(T, N, 'scan_timeout_s', 0.6, 0.1, 3.0, 0.1, 's', 'No /scan for this long: the rover holds still.', False)
_f(T, N, 'boundary_margin_m', 0.1, 0.0, 1.0, 0.01, 'm', 'Distance kept from the boundary polygon edge.', False)
_f(T, N, 'pitch_gate_deg', 1.0, 0.0, 10.0, 0.1, 'deg', 'Nose-down angle above which far LiDAR returns are ignored. 0 = off.')
_b(T, N, 'corridor_mode', True, 'Two parallel walls: centre between them and drive straight.', False)
_f(T, N, 'corridor_hold_s', 1.5, 0.0, 10.0, 0.1, 's', 'The last corridor command is held this long when the wall fit fails.', False)
_f(T, N, 'corridor_release_s', 4.0, 0.5, 20.0, 0.5, 's', 'Longest standstill on the corridor centre line.')
_f(T, N, 'narrow_entry_m', 1.5, 0.0, 5.0, 0.1, 'm', 'Distance before a narrow surface where line tracking starts.', False)
_f(T, N, 'narrow_lookahead_m', 0.6, 0.1, 2.0, 0.05, 'm', 'Pure-pursuit look-ahead on a narrow surface.', False)
_f(T, N, 'narrow_v', 0.25, 0.05, 0.6, 0.01, 'm/s', 'Speed on a narrow surface.', False)
_f(T, N, 'narrow_stop_margin', 0.02, 0.0, 0.3, 0.005, 'm', 'A LiDAR disc this close ahead stops the narrow mode.', False)
_f(T, N, 'narrow_stop_release_s', 4.0, 0.5, 20.0, 0.5, 's', 'Longest narrow-mode stop on a straight line.', False)
_b(T, N, 'narrow_centre_enabled', True, 'Steer on the opening centre measured by the LiDAR (curbs, ramp sides) instead of only the map line.', False)
_f(T, N, 'narrow_half_gap_m', 0.6, 0.3, 1.0, 0.01, 'm', 'Distance from the opening centre to each inner edge. Used when only one side is measured.', False)
_f(T, N, 'narrow_gap_tol_m', 0.2, 0.02, 0.6, 0.01, 'm', 'A two-sided gap that differs from 2 x narrow_half_gap_m by more than this is not the opening and is ignored.', False)
_i(T, N, 'narrow_meas_min_pts', 4, 2, 30, '', 'LiDAR returns needed on a side before it counts. They must also spread 0.15 m along the path (a curb, not a post).', False)
_f(T, N, 'narrow_meas_ahead_m', 2.0, 0.5, 4.0, 0.1, 'm', 'How far ahead of the rover the opening is looked for.', False)
_f(T, N, 'turn_cap_w_free', 0.9, 0.0, 1.4, 0.05, 'rad/s', 'Turn rate up to which an arc may use full speed. Above it the speed limit falls linearly to turn_cap_v at max_w. 0 = no turn cap.', False)
_f(T, N, 'turn_cap_v', 0.2, 0.05, 0.6, 0.01, 'm/s', 'Speed limit of an arc that turns at max_w. A sharp turn is made at crawl speed, nearly on the spot, so the body does not swing wide.', False)
_f(T, N, 'max_lat_accel', 0.25, 0.0, 1.0, 0.01, 'm/s^2', 'Lateral acceleration cap: an arc may not have speed x turn rate above this. Slows the rover in bends so it stays inside the tape. 0 = off.', False)
_f(T, N, 'parking_slow_radius_m', 2.5, 0.0, 6.0, 0.1, 'm', 'Inside this distance to a goal that has a wanted heading (parking bay, pick bay) the speed is limited to parking_v_cap. 0 = off.', False)
_f(T, N, 'parking_v_cap', 0.3, 0.05, 0.6, 0.01, 'm/s', 'Speed limit near a goal with a wanted heading.', False)
_b(T, N, 'tape_tilt_gate', True, 'Record no tape points while the rover is tilted (ramp, rocking): the down camera projects onto a flat floor that is not there.', False)
_f(T, N, 'tape_tilt_angle_rad', 0.05, 0.01, 0.3, 0.005, 'rad', 'Pitch or roll from /imu/data above which no tape point is recorded.', False)
_f(T, N, 'tape_tilt_rate_rad_s', 0.15, 0.0, 1.0, 0.01, 'rad/s', 'Pitch rate above which no tape point is recorded (a rover that starts to climb a ramp). 0 = off.', False)
_f(T, N, 'tape_tilt_settle_s', 0.8, 0.0, 5.0, 0.1, 's', 'No tape point is recorded for this long after the tilt ends.', False)
_f(T, N, 'sensor_use_log_s', 30.0, 0.0, 300.0, 5.0, 's', 'Period of the "sensor use:" counter line in the planner log (also written at shutdown). 0 = off.', True)
_f(T, N, 'narrow_shift_alpha', 0.4, 0.05, 1.0, 0.05, '', 'Low-pass gain of the measured shift per planner cycle (10 Hz). 1 = no filtering.', False)
_f(T, N, 'narrow_shift_hold_s', 2.0, 0.0, 10.0, 0.5, 's', 'The last measured shift is held this long when the measurement drops out; then the map line is used again.', False)
_f(T, N, 'narrow_max_shift_m', 0.4, 0.05, 1.0, 0.05, 'm', 'Largest sideways shift of the map line. Bigger measured offsets are clamped.', False)
_f(T, N, 'narrow_enter_tol_m', 0.08, 0.0, 0.5, 0.01, 'm', 'Before the bridge zone, a measured offset above this slows the approach to narrow_enter_v until it is lined up.', False)
_f(T, N, 'narrow_enter_v', 0.08, 0.02, 0.3, 0.01, 'm/s', 'Approach speed while the rover is off the measured centre before the zone.', False)
_f(T, N, 'narrow_guard_stop_m', 0.15, 0.02, 0.6, 0.01, 'm', 'A LiDAR or front-ultrasonic point inside the footprint corridor this close ahead of the nose stops the rover and starts a back-off.', False)
_f(T, N, 'narrow_guard_margin_m', 0.03, 0.0, 0.2, 0.005, 'm', 'Margin added to the half width of the guard corridor.', False)
_f(T, N, 'narrow_guard_back_m', 0.25, 0.05, 1.0, 0.05, 'm', 'Back-off distance straight back before the retry. Only done with the rear ultrasonic clear.', False)
_b(T, N, 'ultrasonic_enabled', True, 'Use the 5 ultrasonic ranges (/ultrasonic/*) as obstacle points in the planner. Off: LiDAR only.', False)
_f(T, N, 'ultrasonic_mem_s', 2.0, 0.0, 10.0, 0.1, 's', 'An ultrasonic point is kept this long after the last echo.', False)
_f(T, N, 'ultrasonic_range_max_use_m', 1.8, 0.3, 4.0, 0.1, 'm', 'Echoes farther than this are not used.', False)
_f(T, N, 'ultrasonic_point_radius_m', 0.05, 0.0, 0.3, 0.01, 'm', 'Radius given to an ultrasonic obstacle point.', False)
_f(T, N, 'ultrasonic_clear_margin_m', 0.12, 0.0, 0.5, 0.01, 'm', 'A stored ultrasonic point is dropped when a newer sensor reading measures free space more than this beyond it.', False)
_i(T, N, 'narrow_guard_retries', 2, 0, 10, '', 'Back-off retries before the guard holds the stop for 5 s.', False)
_f(T, N, 'narrow_stall_s', 2.0, 0.5, 10.0, 0.5, 's', 'Commanded forward speed >= 0.1 m/s with measured speed below narrow_stall_v for this long counts as a hit (a wheel against a curb the scan plane cannot see).', False)
_f(T, N, 'narrow_stall_v', 0.03, 0.0, 0.2, 0.005, 'm/s', 'Measured speed below this is standing still.', False)
_b(T, N, 'narrow_stage_enabled', True, 'Stage before a narrow zone: drive to a point on the bridge axis, turn there, stand still, measure the opening, re-align, then cross. Off = the old direct entry.', False)
_f(T, N, 'narrow_stage_dist_m', 1.2, 0.6, 3.0, 0.1, 'm', 'Staging point on the bridge axis this far before the ramp foot (the zone entry edge). The rover turns and measures there.', False)
_f(T, N, 'narrow_stage_trigger_m', 4.0, 1.5, 8.0, 0.5, 'm', 'Staging starts when the rover is this close to a narrow zone and the goal is at or past it.', False)
_f(T, N, 'narrow_stage_tol_m', 0.06, 0.01, 0.3, 0.01, 'm', 'Measured offset of the opening centre from the rover that counts as aligned. Above it the rover does an S-move.', False)
_f(T, N, 'narrow_stage_measure_s', 1.0, 0.2, 5.0, 0.1, 's', 'Stand still this long at the staging point and collect the opening measurement (median).', False)
_f(T, N, 'narrow_stage_measure_timeout_s', 4.0, 1.0, 15.0, 0.5, 's', 'No usable measurement after this long: go on with the map line (and log it). Never holds forever.', False)
_i(T, N, 'narrow_stage_max_tries', 3, 0, 10, '', 'S-moves (sideways re-alignments) tried at the staging point before the rover goes on with the best offset.', False)
_i(T, N, 'narrow_stage_retries', 2, 0, 10, '', 'Times the rover may go back to the staging point after a guard hit or a bad state in the zone. Then it holds and logs.', False)
_f(T, N, 'narrow_stage_hold_s', 15.0, 1.0, 120.0, 1.0, 's', 'Hold time after the retries are used up. Then one more round of retries starts.', False)
_f(T, N, 'narrow_stage_meas_ahead_m', 2.5, 1.0, 5.0, 0.1, 'm', 'Look-ahead of the staging measurement (from the rover), longer than narrow_meas_ahead_m because the ramp starts 1.2 m ahead.', False)
_f(T, N, 'narrow_stage_retreat_max_m', 3.0, 0.5, 10.0, 0.5, 'm', 'No retreat to the staging point from deeper than this on the deck: the old short back-off is used there.', False)
_f(T, N, 'narrow_stage_bad_yaw_deg', 25.0, 5.0, 90.0, 1.0, 'deg', 'Inside the zone, a heading error above this to the tracked line sends the rover back out to the staging point.', False)
_f(T, N, 'narrow_stage_bad_cross_m', 0.22, 0.05, 0.6, 0.01, 'm', 'Inside the zone, an offset from the tracked line above this sends the rover back out to the staging point.', False)
_f(T, N, 'narrow_ramp_pitch_rad', 0.08, 0.02, 0.4, 0.01, 'rad', 'IMU pitch above this means the rover is on the ramp: the yaw rate is limited to narrow_ramp_w_max.', False)
_f(T, N, 'narrow_ramp_w_max', 0.15, 0.0, 0.6, 0.01, 'rad/s', 'Yaw rate limit on the ramp. The slope allows no turning; the lateral error is fixed before the ramp.', False)

# ---------------------------------------------------------------- Lane (guide step 9, planner lane terms)
T, N = TAB_LANE, 'lane_estimator_node'
_f(T, N, 'cam_pitch', 0.0, -0.5, 0.8, 0.005, 'rad', 'Top camera nose-down angle (default 0.0 = level; use 0.08 when this camera does the lane, down_camera false). Critical: 0.02 rad moves the tape about 0.1 m at 2 m (guide 9.2).')
_f(T, N, 'cam_x', 0.325, 0.0, 1.0, 0.005, 'm', 'Camera lens position ahead of base_link.')
_f(T, N, 'cam_z', 0.4, 0.05, 1.0, 0.005, 'm', 'Camera lens height above the ground.')
_f(T, N, 'hfov', 1.229, 0.5, 2.5, 0.005, 'rad', 'Camera horizontal field of view. From the checkerboard calibration (guide 9.1).')
_s(T, N, 'intrinsics_file', '', 'Camera calibration YAML of the main camera (camera_intrinsics.py). Empty = off: ideal pinhole from hfov.')
_s(T, N, 'down_intrinsics_file', '', 'Camera calibration YAML of the down camera (camera_intrinsics.py). Empty = off: ideal pinhole from down_hfov.')
_f(T, N, 'x_max', 2.4, 1.0, 6.0, 0.1, 'm', 'Farthest ground distance the estimator uses.')
_f(T, N, 'assumed_width', 0.0, 0.0, 4.0, 0.01, 'm', 'Real lane width. 0 = learn it (guide 9.5).')
_b(T, N, 'down_camera', False, 'Read the downward front camera (/camera_down/image_raw) instead of the main camera. Set by the launch argument down_camera.')
_f(T, N, 'down_cam_x', 0.40, 0.0, 1.0, 0.005, 'm', 'Down camera lens position ahead of base_link.')
_f(T, N, 'down_cam_y', 0.0, -0.5, 0.5, 0.005, 'm', 'Down camera lens position left of base_link.')
_f(T, N, 'down_cam_z', 0.30, 0.05, 1.0, 0.005, 'm', 'Down camera lens height above the ground.')
_f(T, N, 'down_cam_pitch', 0.611, 0.1, 1.4, 0.005, 'rad', 'Down camera nose-down angle. Critical: 0.02 rad moves the tape about 0.05 m.')
_f(T, N, 'down_hfov', 1.4, 0.5, 2.5, 0.005, 'rad', 'Down camera horizontal field of view.')
_f(T, N, 'down_x_min', 0.55, 0.2, 1.5, 0.05, 'm', 'Nearest ground distance the estimator uses with the down camera.')
_f(T, N, 'down_x_max', 2.1, 1.0, 4.0, 0.1, 'm', 'Farthest ground distance the estimator uses with the down camera.')
_f(T, N, 'down_assumed_width', 1.76, 0.0, 4.0, 0.01, 'm', 'Real lane width with the down camera. 0 = learn it (needs a view that shows both tapes).')
_f(T, N, 'down_min_len_m', 0.30, 0.1, 1.0, 0.05, 'm', 'Shortest tape piece the down camera detector keeps.')
_f(T, N, 'down_stripe_min_len_m', 0.20, 0.1, 1.0, 0.05, 'm', 'Shortest thin-stripe tape piece the down camera detector keeps.')
_f(T, N, 'down_single_min_len', 0.50, 0.2, 2.0, 0.05, 'm', 'Tape length that fixes the lane alone (one tape visible), down camera.')
_f(T, N, 'down_full_len', 0.80, 0.3, 2.0, 0.05, 'm', 'Tape length that counts as fully seen, down camera.')
_f(T, N, 'max_rate_hz', 10.0, 1.0, 30.0, 1.0, 'Hz', 'Most camera frames processed per second.', False)
_f(T, N, 'publish_rate_hz', 20.0, 5.0, 50.0, 1.0, 'Hz', 'Rate of /lane_offset_v2 between frames.')
_f(T, N, 'hold_s', 1.0, 0.0, 10.0, 0.1, 's', 'How long the last lane is kept when the tape is lost.')
_b(T, N, 'use_scan', True, 'Ignore image regions that the LiDAR says are obstacles.')
_f(T, N, 'lidar_x', 0.425, 0.0, 1.0, 0.005, 'm', 'LiDAR position ahead of base_link.', False)
N = 'local_planner_node'
_b(T, N, 'lane_enabled', True, 'Use the camera lane cue as soft guidance (LiDAR rollouts keep the veto).', False)
_f(T, N, 'lane_gain', 1.5, 0.0, 5.0, 0.1, '', 'Goal shift per metre of lane offset.', False)
_f(T, N, 'lane_ki', 0.4, 0.0, 2.0, 0.05, '1/s', 'Integral gain of the lane offset (pulls out drift bias).', False)
_f(T, N, 'lane_max_shift', 0.8, 0.0, 2.0, 0.05, 'm', 'Largest sideways goal shift.', False)
_f(T, N, 'lane_goal_cone', 1.05, 0.1, 3.14, 0.05, 'rad', 'The lane cue acts only when the goal lies this close to the lane direction.', False)
_f(T, N, 'lane_max_abs_lat', 0.9, 0.1, 3.0, 0.05, 'm', 'A reported offset beyond this is ignored.', False)
_f(T, N, 'lane_score_w', 1.0, 0.0, 5.0, 0.1, '', 'Rollout score weight of the arc-end offset from the lane centre. 0 = off.')
_f(T, N, 'lane_score_hw', 0.5, 0.0, 5.0, 0.1, '', 'Same for the arc-end heading against the lane.')
_f(T, N, 'lane_cue_timeout_s', 0.5, 0.1, 3.0, 0.1, 's', 'An older lane sample is stale and not used.', False)
_b(T, N, 'lane_edge_enabled', True, 'Treat the tape as a hard edge for the footprint.', False)
_f(T, N, 'lane_half_width', 0.88, 0.3, 3.0, 0.01, 'm', 'Tape centre line to lane centre. Measure on the real course.', False)
_f(T, N, 'lane_edge_margin_m', 0.05, 0.0, 0.3, 0.005, 'm', 'Closest the footprint may come to the tape centre line.', False)
_f(T, N, 'lane_edge_hold_m', 3.0, 0.0, 10.0, 0.1, 'm', 'The lane edge is held this far after the last sighting.', False)
_f(T, N, 'lane_edge_hold_s', 60.0, 1.0, 300.0, 1.0, 's', 'Time cap of that hold.', False)
_f(T, N, 'lane_edge_stale_cone', 0.6, 0.0, 3.14, 0.05, 'rad', 'A held edge is ignored when the goal bearing differs by more. 0 = off.', False)
_f(T, N, 'lane_carrot_m', 2.5, 0.0, 6.0, 0.1, 'm', 'Aim this far ahead along the lane arc. 0 = off.', False)
_f(T, N, 'tape_only_cap_m', 0.8, 0.0, 2.0, 0.05, 'm', 'Soft pass past the tape margin with no LiDAR obstacle in the lane. 0 = off. Keep (guide 11).', False)
_f(T, N, 'lane_soft_cap_m', 0.25, 0.0, 1.0, 0.01, 'm', 'Soft pass: how far past the tape margin the rover may cross. Keep (guide 11).', False)
_f(T, N, 'lane_soft_w', 4.0, 0.0, 20.0, 0.5, '', 'Penalty per metre of that crossing.', False)
_f(T, N, 'lane_soft_ahead_m', 2.5, 0.5, 6.0, 0.1, 'm', 'An obstacle this close ahead in the lane allows the soft pass.', False)
_f(T, N, 'squeeze_pad_use_m', 0.03, 0.0, 0.05, 0.005, 'm', 'Part of the LiDAR cluster pad the cone side may use in a squeeze.', False)
_b(T, N, 'tape_map_enabled', True, 'Keep seen tape points in a world-frame wall map.', False)
_i(T, N, 'tape_confirm_hits', 3, 1, 10, 'frames', 'Frames that must see a tape cell before it is a wall.', False)
_b(T, N, 'tape_view_down', False, 'The tape comes from the downward front camera: cells fade only inside that camera footprint. Set by the launch argument down_camera.', False)
_b(T, N, 'tape_curvature', True, 'Lane curvature from a circle fit to the tape map.', False)
_b(T, N, 'goal_chord_curvature', True, 'Bend prior from a goal far off the lane direction.', False)
_b(T, N, 'gap_aim', True, 'Shift the goal into the legal gap beside static obstacles.', False)

# ---------------------------------------------------------------- Obstacles / movers
T, N = TAB_OBST, 'lidar_obstacle_node'
_f(T, N, 'min_range', 0.12, 0.0, 2.0, 0.01, 'm', 'Closer LiDAR returns are dropped.')
_f(T, N, 'max_range', 8.0, 1.0, 30.0, 0.5, 'm', 'Farther LiDAR returns are dropped.')
_f(T, N, 'gap_threshold', 0.25, 0.02, 1.0, 0.01, 'm', 'Distance gap that splits two clusters.')
_i(T, N, 'min_cluster_points', 2, 1, 20, 'points', 'Fewest points for an obstacle cluster. Check a real cone at 3 m (guide 8.5).')
_f(T, N, 'scan_fov_deg', 360.0, 30.0, 360.0, 1.0, 'deg', 'Field of view used. Set it to what the mount really sees (guide 8.4).')
_f(T, N, 'min_angle_deg', -180.0, -180.0, 180.0, 1.0, 'deg', 'Lowest scan angle used.')
_f(T, N, 'max_angle_deg', 180.0, -180.0, 180.0, 1.0, 'deg', 'Highest scan angle used.')
N = 'dynamic_obstacle_node'
_f(T, N, 'speed_threshold', 0.10, 0.02, 2.0, 0.01, 'm/s', 'Slowest mover speed (mover_tracker.py; owner 2026-12-23: about 0.1).')
_f(T, N, 'match_dist_limit', 0.6, 0.1, 2.0, 0.05, 'm', 'Largest distance from a track\'s predicted position to match a cluster.')
_i(T, N, 'consecutive_frames_req', 4, 1, 30, 'frames', 'Consecutive frames of consistent motion needed to confirm a mover candidate.')
_i(T, N, 'confirm_clear_frames', 15, 1, 100, 'frames', 'Frames the last confirmed list is re-sent.')
_b(T, N, 'movers_enabled', False, 'Treat moving obstacles as movers. Off: this node publishes nothing as a mover. The rover launch sets it (default true since 2026-12-23).', False)
_f(T, N, 'mover_min_diameter_m', 0.1, 0.02, 1.0, 0.01, 'm', 'Smallest cluster size of a mover.')
_f(T, N, 'mover_max_diameter_m', 0.8, 0.1, 2.0, 0.05, 'm', 'Largest cluster size of a mover (merged touching pieces).')
_f(T, N, 'mover_max_speed', 0.6, 0.1, 2.0, 0.05, 'm/s', 'A track faster than this is not a mover.')
_f(T, N, 'mover_view_half_angle_rad', 1.2, 0.3, 1.6, 0.05, 'rad', 'The whole cluster must lie within this bearing (edge of the view = sliding centroid).')
_f(T, N, 'mover_view_max_range_m', 5.8, 1.0, 12.0, 0.1, 'm', 'The whole cluster must lie within this range.')
_f(T, N, 'mover_max_rover_turn_rad_s', 0.35, 0.05, 1.5, 0.01, 'rad/s', 'Rover turning faster than this: no motion counted, every track reset (slower turns are compensated).')
_f(T, N, 'mover_ego_sigma_s', 0.03, 0.0, 0.2, 0.005, 's', 'Pose / scan timing error left after the stamp interpolation: in a turn it widens the speed gate (ego margin).')
_f(T, N, 'mover_coast_s', 1.5, 0.3, 5.0, 0.1, 's', 'A confirmed track is held this long through an occlusion or dropout, at its predicted position.')
_f(T, N, 'mover_dir_tol_deg', 35.0, 5.0, 90.0, 1.0, 'deg', 'Largest frame-to-frame change of the velocity direction.')
_f(T, N, 'mover_ego_min_rel_speed', 0.12, 0.0, 1.0, 0.01, 'm/s', 'A cluster moving with the rover (less than this relative speed) is a view artefact.')
_f(T, N, 'mover_chain_gap_m', 0.2, 0.0, 1.0, 0.01, 'm', 'Clusters whose edges are this close are merged (a wall = long chain, a wide barrel = two pieces).')
_f(T, N, 'mover_min_net_m', 0.2, 0.0, 1.0, 0.01, 'm', 'Net world displacement over the 2.5 s track history needed.')
N = 'local_planner_node'
_b(T, N, 'movers_enabled', False, 'Treat moving obstacles as movers (bands, wait and dash). Off (PoC): every obstacle is an ordinary LiDAR-memory obstacle.', False)
_f(T, N, 'mover_min_diameter_m', 0.1, 0.02, 1.0, 0.01, 'm', 'Smallest cluster size of a mover.', False)
_f(T, N, 'mover_max_diameter_m', 0.8, 0.1, 2.0, 0.05, 'm', 'Largest cluster size of a mover.', False)
_f(T, N, 'mover_view_half_angle_rad', 1.2, 0.3, 1.6, 0.05, 'rad', 'A mover must lie within this bearing of the LiDAR axis (fully in view).', False)
_f(T, N, 'mover_view_max_range_m', 5.8, 1.0, 12.0, 0.1, 'm', 'A mover must lie within this range (fully in view).', False)
_f(T, N, 'mover_corridor_margin_m', 1.0, 0.0, 3.0, 0.1, 'm', 'A mover must lie within the lane half width plus this (or inside boundary_polygon).', False)
_f(T, N, 'mover_max_rover_turn_rad_s', 0.35, 0.05, 1.5, 0.05, 'rad/s', 'No mover is measured while the rover turns faster than this.', False)
_f(T, N, 'mover_min_disp_m', 0.3, 0.05, 2.0, 0.05, 'm', 'Smallest net displacement of a mover ...', False)
_f(T, N, 'mover_min_span_s', 1.0, 0.3, 5.0, 0.1, 's', '... within at least this time.', False)
_f(T, N, 'mover_min_speed', 0.10, 0.02, 1.0, 0.01, 'm/s', 'Slowest mover speed (= the tracker speed_threshold).', False)
_f(T, N, 'mover_max_speed', 0.6, 0.1, 2.0, 0.05, 'm/s', 'Fastest mover speed.', False)
_f(T, N, 'mover_max_step_speed', 1.2, 0.3, 5.0, 0.1, 'm/s', 'A single step between two sightings faster than this means the track jumped to another object.', False)
_f(T, N, 'mover_max_dir_spread_deg', 30.0, 5.0, 90.0, 1.0, 'deg', 'Largest spread of the step directions of a mover.', False)
_f(T, N, 'mover_max_path_rms_m', 0.12, 0.02, 0.5, 0.01, 'm', 'Largest rms distance of the path from a straight line.', False)
_f(T, N, 'mover_cross_min_deg', 37.0, 10.0, 80.0, 1.0, 'deg', 'Crossing class starts at this angle between mover velocity and rover heading.', False)
_f(T, N, 'mover_cross_max_deg', 143.0, 100.0, 170.0, 1.0, 'deg', 'Crossing class ends at this angle; beyond it the mover is head-on and counts as static.', False)
_f(T, N, 'mover_unsure_deg', 8.0, 0.0, 20.0, 1.0, 'deg', 'Within this of a class limit the class is unsure: slow, band shut, no dash.', False)
_f(T, N, 'mover_unsure_speed_cap', 0.25, 0.05, 0.6, 0.05, 'm/s', 'Speed cap while an unsure mover is near.', False)
_f(T, N, 'mover_unsure_range_m', 3.0, 0.5, 8.0, 0.1, 'm', 'An unsure mover this close caps the speed.', False)
_f(T, N, 'mover_unsure_hold_s', 20.0, 2.0, 120.0, 1.0, 's', 'An unsure mover that stays unsure this long becomes a static obstacle.', False)
_f(T, N, 'mover_path_horizon_s', 4.0, 1.0, 10.0, 0.5, 's', 'A mover matters when its predicted track meets the planned path within this time.', False)
_f(T, N, 'mover_path_look_m', 6.0, 1.0, 12.0, 0.5, 'm', 'Length of the planned path (command arc on a curve) the movers are checked against.', False)
_s(T, N, 'mover_zone_tag', 'dynamic zone', 'Optional: with route waypoints whose name holds this, movers run only on the legs to them.')
_s(T, N, 'mover_zone_route_file', '', 'Route yaml with the zone tags; empty = corridor_route_file.')
_f(T, N, 'mover_zone_match_m', 0.25, 0.05, 2.0, 0.05, 'm', 'The target within this of a tagged waypoint = in the zone.')
_f(T, N, 'evade_hold_s', 2.5, 0.0, 10.0, 0.1, 's', 'The evade stays latched this long after the mover track is lost.')
_f(T, N, 'cross_speed_w', 1.0, 0.0, 5.0, 0.1, '', 'Score weight of speed while crossing a mover band.', False)
_b(T, N, 'yield_fsm', False, 'Old stop-wait-resume mover logic (replaced by the band model).', False)
N = 'task_state_machine_node'
_b(T, N, 'movers_enabled', False, 'Use /dynamic_obstacles at all. Off (PoC): ignored.', False)
_b(TAB_SIGNS, N, 'require_route', False, 'True (real rover): no route_file / waypoints_json = ERROR and IDLE, the rover stays still. False: with no route the node drives the built-in SIMULATOR course.')
_b(T, N, 'enable_dynamic_stop', False, 'Stop for any /dynamic_obstacles entry.')
_f(T, N, 'head_on_timeout_s', 8.0, 1.0, 60.0, 0.5, 's', 'Longest wait at a waypoint for the heading to be reached.', False)

# ---------------------------------------------------------------- Signs & state machine
T, N = TAB_SIGNS, 'task_state_machine_node'
_f(T, N, 'max_stop_dist_m', 0.75, 0.2, 5.0, 0.05, 'm', 'Camera range of a STOP sign at which the rover halts.')
_f(T, N, 'stop_hold_s', 5.0, 0.5, 30.0, 0.5, 's', 'Seconds standing still at a STOP sign.', False)
_f(T, N, 'max_signal_dist_m', 3.0, 0.5, 8.0, 0.1, 'm', 'Range at which a traffic signal is acted on.')
_f(T, N, 'signal_hold_max_s', 60.0, 0.0, 300.0, 1.0, 's', 'Longest RED / AMBER hold if GREEN is never read. 0 = wait for GREEN only.')
_f(T, N, 'red_reread_block_s', 20.0, 0.0, 120.0, 1.0, 's', 'After a RED hold ended by its time limit, RED / AMBER reads are ignored this long. 0 = off.', False)
_f(T, N, 'max_arrow_dist_m', 2.0, 0.5, 8.0, 0.1, 'm', 'Range at which an arrow sign is acted on.')
_f(T, N, 'max_speed_dist_m', 2.5, 0.5, 8.0, 0.1, 'm', 'Range at which a speed-limit sign is acted on.')
_f(T, N, 'min_sign_dist_m', 0.35, 0.0, 2.0, 0.05, 'm', 'Closer sign reads are ignored.')
_f(T, N, 'stop_extrapolate_s', 8.0, 0.0, 30.0, 0.5, 's', 'A STOP sign that left the view is acted on this long from its last range. 0 = off.', False)
_i(T, N, 'sign_confirm_count', 2, 1, 10, 'reads', 'Reads needed to confirm a sign.')
_f(T, N, 'sign_confirm_window_s', 0.8, 0.1, 10.0, 0.1, 's', 'Time window for those reads (STOP, RED, AMBER).')
_f(T, N, 'sign_confirm_window_green_s', 5.0, 0.1, 20.0, 0.5, 's', 'Time window for GREEN (it is read less often).')
_i(T, N, 'amber_slow_ticks', 10, 0, 100, 'ticks', 'Ticks of slow driving after AMBER.')
_f(T, N, 'amber_slow_speed_mps', 0.2, 0.05, 0.6, 0.01, 'm/s', 'Speed during that slow phase.')
_f(T, N, 'terrain_speed_mps', 0.3, 0.05, 0.6, 0.01, 'm/s', 'Speed cap while crossing terrain.')
_f(T, N, 'decision_timeout_s', 20.0, 1.0, 120.0, 1.0, 's', 'No readable QR in the decision zone after this: take the default branch.')
_b(T, N, 'decision_wait_only', True, 'Wait for the QR route without the old 5 s timeout.')
_f(T, N, 'qr_route_radius_m', 8.0, 1.0, 30.0, 0.5, 'm', 'A route QR counts only within this distance of the decision zone.', False)
_f(T, N, 'pass_through_lateral_m', 0.8, 0.1, 3.0, 0.05, 'm', 'Corner waypoint accepted within this distance of the leg line.', False)
_f(T, N, 'pass_through_radius_m', 1.2, 0.1, 5.0, 0.05, 'm', '... and within this distance of the waypoint (corner acceptance).', False)
_f(T, N, 'park_tol_m', 0.08, 0.01, 0.5, 0.01, 'm', 'Parking position tolerance.')
_f(T, N, 'park_yaw_tol_rad', 0.1, 0.01, 0.6, 0.01, 'rad', 'Parking heading tolerance.')
_f(T, N, 'park_timeout_s', 40.0, 5.0, 300.0, 1.0, 's', 'Parking gives up after this time.')
_s(T, N, 'route_file', '', 'Route file for the mission (empty = built-in).')
_s(T, N, 'checkpoint_file', '', 'Checkpoint file passed by the launch file.')
_b(T, N, 'arm_enabled', False, 'Arm fitted. Off for the PoC (no stow, no pick and place).')
_f(T, N, 'grip_min_current_a', 0.3, 0.0, 3.0, 0.05, 'A', 'Grip current below this after closing = nothing gripped. Halfway between empty and loaded (guide 10.5).', False)
N = 'camera_node'
_b(T, N, 'lane_enabled', True, 'This camera also does the lane / tape (/lane_offset). Off when the down camera does it (launch argument down_camera): this camera then does signs, light and QR only.')
_b(T, N, 'enable_sign_detection', True, 'Detect traffic signs in the camera image.')
_b(T, N, 'enable_consensus_filter', True, 'Confirm a sign over several frames.')
_i(T, N, 'consensus_window_size', 5, 1, 30, 'frames', 'Frames in the consensus window.')
_b(T, N, 'enable_homography_warp', True, 'Straighten the QR code before decoding.')
_f(T, N, 'qr_code_side_m', 0.221, 0.05, 1.0, 0.001, 'm', 'Printed QR code side (ASSUMED). Needed for the QR range.')
_b(T, N, 'publish_debug_image', True, 'Publish the annotated debug image (costs CPU on the Pi).')
_f(T, N, 'sign_red_ground_cut_m', 1.0, 0.3, 3.0, 0.05, 'm', 'Nearest visible ground. Red below this row is ignored.', False)
_f(T, N, 'sign_ground_obj_max_h_m', 1.5, 0.3, 3.0, 0.05, 'm', 'A blue blob that fits a ground object this tall is not an arrow board.', False)
_i(T, N, 'sign_arm_mask_pad_px', 40, 0, 200, 'px', 'Arm mask padding for sign detection.', False)
_f(T, N, 'sign_arm_hist_s', 2.5, 0.0, 10.0, 0.1, 's', 'Sign detection masks every arm pose of this window.', False)
_i(T, N, 'sign_red_min_val', 30, 5, 120, '', 'Lowest brightness (V) of a red pixel. The sim STOP face renders at V about 52.', False)
_i(T, N, 'sign_min_px', 14, 6, 60, 'px', 'Smallest sign width and height that is looked at.', False)
_f(T, N, 'sign_min_dist_m', 0.3, 0.0, 3.0, 0.05, 'm', 'Nearest real distance a sign may have (physical gate).', False)
_f(T, N, 'sign_max_dist_m', 8.0, 1.0, 30.0, 0.5, 'm', 'Farthest real distance a sign may have (physical gate).', False)
_f(T, N, 'sign_height_min_m', 0.05, -0.5, 2.0, 0.05, 'm', 'Lowest height of a sign centre above the ground.', False)
_f(T, N, 'sign_height_max_m', 2.2, 0.2, 5.0, 0.1, 'm', 'Highest height of a sign centre above the ground.', False)
_f(T, N, 'sign_range_basis_m', 0.35, 0.1, 1.0, 0.01, 'm', 'Sign size used for the published distance (state machine gates on it).', False)
_f(T, N, 'stop_size_m', 0.45, 0.1, 1.0, 0.01, 'm', 'Real width of a STOP sign (physical gate).', False)
_f(T, N, 'stop_min_score', 0.55, 0.2, 1.0, 0.02, '', 'Lowest shape score for a STOP sign.', False)
_f(T, N, 'stop_min_solidity', 0.85, 0.5, 1.0, 0.01, '', 'Lowest solidity (area / hull area) of a STOP candidate.', False)
_f(T, N, 'stop_min_red_fill', 0.45, 0.2, 1.0, 0.01, '', 'Lowest share of red inside the candidate hull.', False)
_f(T, N, 'stop_min_white', 0.03, 0.0, 0.3, 0.005, '', 'Lowest share of non-red inner area (the letters).', False)
_f(T, N, 'speed_size_m', 0.35, 0.1, 1.0, 0.01, 'm', 'Real diameter of a speed-limit sign (physical gate).', False)
_f(T, N, 'ring_min_circularity', 0.82, 0.5, 1.0, 0.01, '', 'Lowest circularity of the speed-limit ring.', False)
_f(T, N, 'ring_max_red_fill', 0.6, 0.2, 0.9, 0.01, '', 'Highest share of red inside the ring hull.', False)
_f(T, N, 'ring_min_white', 0.4, 0.0, 1.0, 0.02, '', 'Lowest share of white inside the ring.', False)
_i(T, N, 'speed_digit_min_px', 36, 10, 120, 'px', 'Smallest ring diameter for which the digits are read.', False)
_f(T, N, 'speed_digit_min_corr', 0.35, 0.0, 1.0, 0.02, '', 'Lowest template match for a digit read.', False)
_f(T, N, 'speed_digit_margin', 0.04, 0.0, 0.5, 0.01, '', 'Best match must beat the second best by this much.', False)
_i(T, N, 'light_min_sat', 100, 20, 255, '', 'Lowest saturation of a lit lens.', False)
_i(T, N, 'light_min_val', 100, 20, 255, '', 'Lowest brightness of a lit lens.', False)
_f(T, N, 'light_lens_m', 0.15, 0.02, 0.5, 0.01, 'm', 'Real diameter of a lamp lens (physical gate).', False)
_i(T, N, 'light_min_lens_px', 5, 3, 40, 'px', 'Smallest lens diameter that is looked at.', False)
_f(T, N, 'light_max_dist_m', 12.0, 1.0, 40.0, 0.5, 'm', 'Farthest real distance of a lamp.', False)
_f(T, N, 'light_height_min_m', 0.15, -0.5, 3.0, 0.05, 'm', 'Lowest height of a lit lens above the ground.', False)
_f(T, N, 'light_height_max_m', 2.5, 0.2, 6.0, 0.1, 'm', 'Highest height of a lit lens above the ground.', False)
_i(T, N, 'light_housing_dark_v', 110, 10, 200, '', 'Brightness below which a pixel counts as housing.', False)
_f(T, N, 'light_housing_dark_frac', 0.55, 0.2, 1.0, 0.02, '', 'Share of dark pixels around the lens that counts as a housing.', False)
_b(T, N, 'light_slot_check', True, 'Cross-check the lit slot (top red, middle amber, bottom green) with the colour.', False)
_f(T, N, 'light_max_cross', 2.8, 1.2, 8.0, 0.1, 'x lens', 'Widest housing across its axis, in lens diameters.', False)
_f(T, N, 'light_min_fill', 0.55, 0.1, 1.0, 0.05, '', 'Lowest share of the lens hull that is lit.', False)
_i(T, N, 'light_lens_min_v', 120, 20, 255, '', 'Lowest median brightness of a lit lens.', False)
_f(T, N, 'light_min_contrast', 2.0, 1.0, 10.0, 0.1, 'x', 'Lens brightness / housing brightness. A dim red sign face is not a lamp.', False)
_f(T, N, 'sign_track_match_px', 60.0, 5.0, 300.0, 5.0, 'px', 'Distance within which two detections are the same sign.', False)
_i(T, N, 'sign_track_expire', 3, 0, 30, 'frames', 'Frames a track survives without a detection.', False)
_b(T, N, 'sign_annotate_rejects', True, 'Draw rejected candidates in grey with the reason.', False)
_f(T, N, 'sign_stage1_scale', 0.5, 0.25, 1.0, 0.05, 'x', 'Scale of the copy of the frame on which candidate boxes are found.', False)
_i(T, N, 'sign_idle_every_n', 2, 1, 10, 'frames', 'Nothing tracked: sign and lamp detection runs on 1 frame in N.', False)
_i(T, N, 'qr_full_every_n', 10, 1, 100, 'frames', 'QR: whole-frame decode on 1 frame in N when no candidate box gave a code.', False)

# ---------------------------------------------------------------- Serial bridge (all read at start)
T, N = TAB_SERIAL, 'serial_bridge_node'
_s(T, N, 'port', '/dev/ttyMEGA', 'Serial port of the Arduino Mega.')
_i(T, N, 'baud_rate', 115200, 9600, 2000000, 'baud', 'Serial speed. Must equal the firmware.')
_b(T, N, 'enable_imu_serial', True, 'Publish /imu/data from the Mega 0x20 frames.')
_b(T, N, 'arm_enabled', False, 'Send arm frames to the Mega. Off for the PoC.')
_b(T, N, 'enable_ultrasonic', True, 'Publish the 5 ultrasonic ranges (/ultrasonic/*) from the Mega frames. Needs the sensors wired.')
_b(T, N, 'enable_flow_vo', False, 'Publish /vo_speed from the flow sensor frames (0x04). Turn on after the bench test (guide 5).')
_f(T, N, 'flow_height_offset_m', 0.0, -0.5, 0.5, 0.005, 'm', 'Offset added to the flow sensor height.')
_b(T, N, 'flow_swap_axes', False, 'Swap the flow x and y axes (mount rotated).')
_f(T, N, 'flow_sign_x', 1.0, -1.0, 1.0, 1.0, '', 'Flow x sign: 1 or -1. Push the rover forward: x must be positive (guide 5.2).')
_f(T, N, 'flow_sign_y', 1.0, -1.0, 1.0, 1.0, '', 'Flow y sign: 1 or -1. Push the rover left: y must be positive (guide 5.2).')
_f(T, N, 'flow_pos_x', 0.0, -1.0, 1.0, 0.005, 'm', 'Flow sensor position ahead of base_link.')
_f(T, N, 'flow_pos_y', 0.0, -1.0, 1.0, 0.005, 'm', 'Flow sensor position to the left of base_link.')

CATALOG_BY_KEY = OrderedDict(((p.node, p.name), p) for p in CATALOG)
assert len(CATALOG_BY_KEY) == len(CATALOG), 'duplicate catalogue entry'


def params_for_tab(tab):
    return [p for p in CATALOG if p.tab == tab]


def params_for_node(node):
    return [p for p in CATALOG if p.node == node]


def tab_counts():
    return OrderedDict((t, len(params_for_tab(t))) for t in TABS)


def restart_names():
    return [(p.node, p.name) for p in CATALOG if p.restart]


def monitor_state(topic, lo, hz, last, pubs):
    """('green'|'amber'|'red'|'grey', text). Pure function (tested)."""
    if lo is None:
        if topic == '/vo_speed':
            if last is None or hz <= 0.0:
                return 'red', 'no data'
            return ('green', 'ok') if last.vector.z >= 0.3 else ('amber', 'low quality')
        if topic == '/estop':
            if last is None:
                return 'grey', 'no event yet'
            return ('red', 'E-STOP LATCHED') if last.data else ('green', 'clear')
        return ('grey', 'no event yet') if last is None else ('grey', 'event')
    if pubs == 0:
        return 'red', 'no publisher'
    ratio = hz / float(lo)
    if hz <= 0.0:
        return 'red', 'no data'
    if ratio >= 0.9:
        return 'green', 'ok'
    if ratio >= 0.5:
        return 'amber', 'slow'
    return 'red', 'too slow'


# =============================================================================================== help texts
# One source for the GUI help panel and for docs/bringup/TUNING_PARAMETERS.md (generated by tools/tuning/gen_tuning_docs.py).
# Three parts per parameter: what it does, how to find or calculate it, how to set it. "how to set" is composed from the catalogue
# (live or restart, node, limits, step) plus an optional order note. Sources: docs/REAL_ROVER_TUNING_GUIDE.md (TG), docs/bringup/BRINGUP_GUIDE.md (BG),
# CLAUDE.md (CM), the comments of declare_parameter in the node, ros2-troubleshooting references (frames.md, calibration.md).
NODOC = 'No documented method. '
HELP = {}


def _h(node, name, what, find, order=''):
    assert (node, name) in CATALOG_BY_KEY, (node, name)
    HELP[(node, name)] = (what, find, order)


PE, SL, CC, LP, TS, LE, LO, DO, CAM, SB = ('pose_estimator_node', 'slip_detector_node', 'checkpoint_correction_node', 'local_planner_node',
                                           'task_state_machine_node', 'lane_estimator_node', 'lidar_obstacle_node', 'dynamic_obstacle_node',
                                           'camera_node', 'serial_bridge_node')

# ---- Drive / motor model
_h(PE, 'speed_source', 'Chooses where the forward speed of the pose estimate comes from: "flow" (optical-flow sensor + IMU, the default) or "fused" (see the pose_estimator_node docstring). The rover has no wheel encoders, so "encoders" is refused at start.',
   'Not measured. Keep "flow". Change it only after the flow sensor passes guide step 5 (TG 5).', 'After the flow sensor works (TG 5).')
_h(PE, 'motor_gain', 'Share of the commanded speed that the rover really reaches at nominal voltage. The motor model feeds the speed filter when the flow sensor drops out. Too high: the model overestimates speed and the position runs ahead. Too low: it underestimates.',
   'tools/calibration/motor_calibration.py --confirm straight: gain = speed measured with the tape / commanded speed. Three runs, use the median (TG 3c).',
   'After the battery divider (TG 2) and the motor direction check (TG 3a). Then copy the value to slip_detector_node.')
_h(PE, 'motor_tau', 'Lag between a speed command and the speed the rover reaches (drive and inertia). Too small: the model reacts faster than the rover. Too large: it reacts late.',
   'motor_calibration.py --confirm step --w 0.8: tau = time to reach 63 percent of the final yaw rate (TG 3c).', 'With motor_gain. Then copy it to slip_detector_node.')
_h(PE, 'motor_turn_k', 'Forward speed lost in a turn: v_model = v / (1 + k x |w|). Too low: the model is too fast in turns. Too high: too slow.',
   'Drive an arc at a known v and w and measure the speed (TG 3c). From the formula: k = (v_cmd / v_measured - 1) / |w|. motor_calibration.py --confirm spin gives the spin behaviour.', 'After motor_gain.')
_h(PE, 'nominal_voltage', 'Battery voltage at which motor_gain was measured. The model scales the speed by V_batt / nominal_voltage.',
   'Keep 12.0, or set it to the battery voltage you read during the motor_gain test (TG 3c; the multimeter or /battery_voltage).', 'Set it before motor_gain is measured and keep the same battery state.')
_h(PE, 'use_battery_voltage', 'Scales the motor model with /battery_voltage. Off: the model ignores a falling battery.',
   'Check first: ros2 topic echo /battery_voltage --once must be within 0.1 V of the multimeter (TG 2). Then turn it on.', 'After BATTERY_DIVIDER_RATIO is set in config.h and flashed (TG 2).')
_h(PE, 'icr_x', 'Skid-steer side-slip: distance of the point without sideways speed ahead of base_link. Shifts the position when the rover turns. Wrong value: a circle does not close.',
   'TG 6: drive a taped circle of 2 m radius at 0.3 m/s and tune icr_x between 0 and 0.15 until the end pose meets the start. The default 0.04 comes from Gazebo, not from the real floor.', 'Last of the odometry values: after steps 3 to 5 (TG 6).')
_h(PE, 'pitch_correction', 'Horizontal distance = ground distance x cos(IMU pitch). Matters on ramps.',
   NODOC + 'Keep True.', '')
_h(PE, 'cmd_timeout_s', 'The motor model assumes the rover has stopped after this long without /cmd_vel. It copies the Mega watchdog.',
   'Keep equal to the firmware watchdog: 500 ms (CM section 5).', 'Change only together with the firmware watchdog.')
_h(PE, 'wheel_radius', 'Wheel radius for the speed model. A wrong value scales every model speed.',
   'Measure the wheel diameter and divide by 2. Better: roll the wheel one full turn on the floor, radius = distance / (2 x pi) (TG 1). Edit it in robot_geometry.yaml (Geometry tab); this row only shows the node copy.',
   'Set the radius before the track width (calibration.md: radius first). After a change run gen_firmware_geometry.py and flash the Mega.')
_h(SL, 'slip_threshold', 'Slip ratio at or above this counts as traction loss. Too low: false slip warnings. Too high: real slip is missed.',
   NODOC + 'Keep 0.25 (CM section 3 gives the metric s = |v_enc - v_imu| / (v_enc + eps)).', 'After the motor model is calibrated.')
_h(SL, 'motor_gain', 'Copy of the motor model gain inside the slip detector.', 'Use the same value as pose_estimator_node (TG 3c).', 'Set together with pose_estimator_node.')
_h(SL, 'motor_tau', 'Copy of the motor model lag inside the slip detector.', 'Use the same value as pose_estimator_node (TG 3c).', 'Set together with pose_estimator_node.')
_h(SL, 'nominal_voltage', 'Copy of the nominal voltage inside the slip detector.', 'Use the same value as pose_estimator_node.', 'Set together with pose_estimator_node.')
_h(SL, 'q_min', 'Flow samples with a quality below this are ignored by the slip detector.', 'Use the same value as flow_q_min of pose_estimator_node (TG 5.4).', 'With flow_q_min.')
_h(SL, 'vo_timeout', 'No flow sample for this long: the slip detector gives no estimate.', NODOC + 'Keep 0.5 s.', '')
_h(SL, 'tau_s', 'Smoothing time of the slip ratio. Larger: calmer but slower to show slip.', NODOC + 'Keep 0.5 s.', '')

# ---- Localization
_h(PE, 'flow_scale_init', 'Start value of the flow-sensor scale (true speed / sensor speed). A 2 percent error is 2 m over a 100 m course.',
   'python3 tools/validation/robust/flow_calib.py real --distance 6.0. Three runs on the real surface, use the median (TG 5.3).', 'After the flow sensor signs are right (TG 5.2).')
_h(PE, 'flow_q_min', 'Flow samples below this quality are ignored. Too low: bad samples make the speed jump. Too high: good samples are thrown away.',
   'Look at /vo_speed z on the competition surface: it must be above 0.3. Raise the value if the speed jumps on a low-texture surface (TG 5.4).', 'Test on grass, concrete and in shade (TG 5.2).')
_h(PE, 'flow_sigma', 'Noise of the flow speed at quality 1. Smaller: the filter trusts the flow sensor more.',
   NODOC + 'Keep 0.03 m/s (TG 5.4 only names it).', 'After flow_scale_init.')
_h(PE, 'flow_model_sigma', 'Noise of the motor model in the speed filter. Larger: the flow sensor gets more weight (about 10 : 1 at 0.12).',
   NODOC + 'Keep 0.12 m/s.', 'After motor_gain.')
_h(PE, 'flow_timeout', 'No accepted flow sample for this long: the motor model and the IMU carry the speed.', NODOC + 'Keep 0.3 s.', '')
_h(PE, 'flow_accel_has_gravity', 'Tells the speed filter whether the IMU acceleration still contains gravity. Wrong: the filter predicts +-9.8 m/s^2 on slopes.',
   'Read what the firmware sends: raw accelerometer = True, linear acceleration = False (TG 4.7). UNVERIFIED on the real Mega.', 'Before the dead-reckoning check (TG 7).')
_h(PE, 'start_yaw', 'Heading of the rover at the start line in the course frame (0 = facing +x). Wrong: every waypoint is rotated.',
   'Measure the heading of the start line in the course frame at the venue (TG 12). Positive = turned left (REP 103).', 'Set at the venue, before the run.')
_h(PE, 'yaw_tare_at_start', 'Takes the first IMU yaw as the start heading.', NODOC + 'Keep True.', '')
_h(PE, 'yaw_tare_samples', 'IMU samples averaged for that start heading. More: calmer, but needs a longer still time at start.', NODOC + 'Keep 25.', '')
_h(CC, 'scan_match_enabled', 'LiDAR landmark fix that resets the position drift. With a wrong landmark map it pulls the pose to a wrong place.',
   'Turn it off until a real landmark map of the venue exists; survey the fixed structures for tools/geometry/gen_landmark_map.py (TG 12).', 'Venue work (TG 12).')
_h(CC, 'landmark_map_file', 'Landmark map file. Empty = igvc_bringup/config/landmark_map.yaml, which is the simulator arena.',
   'Survey the real fixed structures and write a map (TG 12). Otherwise turn scan_match_enabled off.', 'Before scan_match_enabled is turned on.')
_h(CC, 'scan_match_period_s', 'Time between two landmark fix attempts.', NODOC + 'Keep 0.5 s.', '')
_h(CC, 'scan_match_gain', 'Share of the measured offset applied per fix. 1.0 snaps at once, lower is smoother.', NODOC + 'Keep 0.5.', '')
_h(CC, 'scan_match_search_m', 'Half-width of the coarse search for the match. Too small: a large drift is not found. Too large: more wrong matches.',
   'About the largest position error you expect (TG 7 gives the dead-reckoning error: under 0.4 m). Default 2.0 m.', '')
_h(CC, 'scan_match_gate_m', 'Largest distance between a LiDAR point and a map feature to count as a match.', NODOC + 'Keep 0.15 m.', '')
_h(CC, 'scan_match_min_inliers', 'Fewest matched points for a fix. Too low: weak fixes. Too high: no fixes.', NODOC + 'Keep 15.', '')
_h(CC, 'scan_match_max_rms', 'Largest match error (RMS) for a fix.', NODOC + 'Keep 0.06 m.', '')
_h(CC, 'scan_match_min_eig', 'Information needed per direction before that direction is corrected (about the number of matched points along it).', NODOC + 'Keep 8.', '')
_h(CC, 'scan_match_pole_min_features', 'POLE mode: fewest separate posts for a fix.', NODOC + 'Keep 3.', '')
_h(CC, 'scan_match_pole_min_inliers', 'POLE mode: fewest matched points.', NODOC + 'Keep 6.', '')
_h(CC, 'scan_match_pole_min_eig', 'POLE mode: information needed per direction.', NODOC + 'Keep 1.5.', '')
_h(CC, 'scan_match_min_step_m', 'Offsets smaller than this are not published.', NODOC + 'Keep 0.03 m.', '')
_h(CC, 'scan_match_max_jump_m', 'A fix that would move the pose more than this is held back until scan_match_confirm_k fixes in a row agree. Stops one wrong match (an alias on an unmapped object or a repeated structure) from throwing the pose off by metres.',
   'Set it above the largest drift you saw between two fixes in a still-good run (TG 7 gives under 0.4 m over the course). Default 0.35 m.', 'With scan_match_confirm_k.')
_h(CC, 'scan_match_confirm_k', 'Number of consecutive big fixes that must agree before a big jump is accepted. 1 turns the confirmation off.',
   NODOC + 'Keep 3 (about 1.5 s of agreement at the 0.5 s period).', '')
_h(CC, 'scan_match_confirm_tol_m', 'Two big fixes agree when their offsets differ by less than this.', NODOC + 'Keep 0.25 m.', '')
_h(CC, 'scan_match_max_step_m', 'A confirmed big jump is applied in steps of at most this per fix, so the pose does not snap.', NODOC + 'Keep 0.25 m.', '')
_h(CC, 'scan_match_ambig_ratio', 'The fix is rejected when another distant offset scores at least this fraction of the best score (the scan fits two places).',
   'Lower it to reject more; 0.8 rejected the aliases seen in the sim. Check the log lines "LiDAR fix skipped: ambiguous".', '')
_h(CC, 'scan_match_one_axis_max_m', 'A match that fixes only one direction (a single wall or a row of posts) can slide along the structure. Above this offset it needs scan_match_one_axis_min_eig.',
   NODOC + 'Keep 0.6 m.', '')
_h(CC, 'scan_match_one_axis_min_eig', 'Information a one-direction match needs to correct more than scan_match_one_axis_max_m (about the number of well-spread wall points).',
   'Keep 40: a long wall gives more than 100, a few unmapped objects give under 20 (map 3 alias: 17).', '')
_h(CC, 'scan_match_max_tilt_deg', 'No fix when the scan plane tilts more than this (ramps and bridge ends).', NODOC + 'Keep 2.5 deg.', '')
_h(CC, 'scan_match_max_gyro', 'No fix while the rover turns faster than this (the scan sweep is skewed).', NODOC + 'Keep 0.3 rad/s.', '')
_h(CC, 'slip_block_ratio', 'No fix while /slip_ratio is at or above this.', 'Use the same level as slip_threshold of slip_detector_node.', '')
_h(CC, 'slip_hold_s', 'No fix for this long after the last bad slip sample.', NODOC + 'Keep 3 s.', '')

# ---- Planner
_h(LP, 'max_v', 'Top speed of the planner. Too high: the controller has no headroom (the motors cannot reach it). Too low: the course takes longer.',
   'Measure the real top speed with the straight test of motor_calibration.py (TG 3c). Reference: 60 RPM x r 0.10 m = 0.628 m/s at 100 percent duty. Keep max_v below it (TG 11).', 'After the motor model (TG 3c).')
_h(LP, 'max_w', 'Top turn rate of the planner.', 'From the real spin test: motor_calibration.py --confirm spin --w 0.8 (TG 3c, 11).', 'After the motor model.')
_h(LP, 'safety_margin', 'Free space kept around the footprint. Too low: contacts when localization is off. Too high: the rover refuses narrow gaps.',
   'Raise it if the real localization error is large: use the error of the 20 m loop (TG 7, 11). Default 0.07 m.', 'After the dead-reckoning check (TG 7).')
_h(LP, 'goal_tolerance', 'A waypoint counts as reached inside this distance. Too small: the rover circles a waypoint. Too large: stops short.',
   'Stop accuracy of the straight-run test: error under 0.15 m (TG 13.1). Default 0.07 m was tuned in the simulator.', '')
_h(LP, 'horizon_s', 'Length of every rollout arc in seconds. Longer: sees further, costs more CPU on the Pi.', NODOC + 'Keep 3 s.', '')
_h(LP, 'max_decel', 'Braking used in the stop check of every arc. Too high: the planner thinks it can stop sooner than it can, so it touches obstacles. Too low: it stops far too early.',
   'Measure the stopping distance from 0.6 m/s with the E-stop and with a zero /cmd_vel (TG 3d). max_decel = v^2 / (2 x stopping distance). The code default and CLAUDE.md both say 1.2 m/s^2 (not measured on the rover yet).', 'After the acceleration check (TG 3d).')
_h(LP, 'max_accel', 'Speed ramp-up limit. 100 = off.', NODOC + 'Keep 100 (off). TG 3d suggests lowering MOTOR_ACCEL_SLEW_PER_S / MOTOR_DECEL_SLEW_PER_S in the firmware when the rover jerks.', '')
_h(LP, 'approach_v_min', 'Slowest approach speed near a waypoint: v cap = max(approach_v_min, approach_gain x distance). Too low: crawls into every waypoint.', NODOC + 'Keep 0.15 m/s.', 'With approach_gain.')
_h(LP, 'approach_gain', 'Approach speed cap per metre of goal distance.', NODOC + 'Keep 0.9 1/s.', 'With approach_v_min.')
_h(LP, 'speed_score_w', 'Weight of speed in the rollout score. Higher: the planner prefers fast arcs.', NODOC + 'Keep 0.15.', '')
_h(LP, 'speed_change_w', 'Weight of speed change in the rollout score. 0 = off.', NODOC + 'Keep 0 (off).', '')
_h(LP, 'w_slew', 'Largest turn-rate change per cycle before an arc pays a steep penalty.', NODOC + 'Keep 0.5 rad/s.', '')
_h(LP, 'stand_still_pen', 'Penalty for standing still with a far goal. Too low: the rover waits forever in front of a cone.', NODOC + 'Keep 0.4.', '')
_h(LP, 'rev_accel', 'Ramp of the reverse speed. 0 = off.', NODOC + 'Keep 0.25 m/s^2.', '')
_h(LP, 'early_detour', 'Lean around parked obstacles without waiting for the 6 s stall.', NODOC + 'Keep True.', '')
_h(LP, 'rev_commit_enabled', 'Blocked nose: reverse straight first, then pass on one committed side.', 'Planner log lines "reverse-commit:" and the trace v < 0 at a barrel in the lane centre (map 2, 2026-12-08).', 'Keep True.')
_h(LP, 'rev_commit_trigger_m', 'Nose gap below which a still rover reverses straight first.', 'Nose gap = block x in the "plan:" log minus the front edge 0.477 m; the barrel stall showed 0.12 m.', 'Keep 0.35 m: above it the normal arcs can still turn.')
_h(LP, 'rev_commit_turn_clear_m', 'Nose gap the straight reverse aims for.', 'Rotate the real rover on the spot beside a post and note the nose gap at which the corners clear it.', 'Keep 0.70 m.')
_h(LP, 'rev_commit_max_m', 'Longest straight reverse.', 'Free lane length behind the rover on the real floor.', 'Keep 1.0 m.')
_h(LP, 'rev_commit_min_m', 'Least free room behind that still allows the reverse.', 'Rear ultrasonic / LiDAR range behind the rover in a tight lane.', 'Keep 0.15 m.')
_h(LP, 'rev_commit_still_s', 'Time the rover stands still with a blocked nose before the reverse starts.', 'Planner log "stop:" durations at obstacles.', 'Keep 1.5 s.')
_h(LP, 'rev_commit_max_tries', 'Straight reverses at one obstacle within 90 s.', 'Count "reverse-commit:" lines per obstacle in the planner log.', 'Keep 3.')
_h(LP, 'side_hold_s', 'Time the side chosen at the reverse is kept.', 'Planner log: "detour to the left/right" lines must not alternate at one obstacle.', 'Keep 12 s.')
_h(LP, 'side_commit_max_s', 'Total age up to which the static-obstacle side commitment is renewed while the obstacle still blocks.', 'Planner log "obstacle ahead: side=" lines: a change of side at one obstacle after 14 s is the fault.', 'Keep 90 s.')
_h(LP, 'look_ext_w', 'Penalty for an arc whose straight continuation meets an obstacle. 0 = off.', NODOC + 'Keep 0.3.', 'With look_ext_m.')
_h(LP, 'look_ext_m', 'Length of that straight continuation.', NODOC + 'Keep 1.2 m.', 'With look_ext_w.')
_h(LP, 'apf_enabled', 'Repulsion term in the rollout score. It only ranks safe arcs; hard vetoes stay.', NODOC + 'Keep True.', '')
_h(LP, 'apf_w', 'Weight of that repulsion.', NODOC + 'Keep 0.6.', '')
_h(LP, 'apf_range_m', 'Obstacles farther than this from the arc end do not push.', NODOC + 'Keep 1.5 m.', '')
_h(LP, 'apf_front_gain', 'Repulsion gain for an obstacle straight ahead.', NODOC + 'Keep 0.5.', '')
_h(LP, 'apf_rear_gain', 'Repulsion gain for an obstacle behind. Larger than the front gain on purpose: it pushes the rover past an obstacle.', NODOC + 'Keep 2.0.', '')
_h(LP, 'obstacle_memory_s', 'How long a LiDAR point is remembered. 1e9 = the whole run; a point is dropped only when the LiDAR sees that spot empty or the pose jumps.', NODOC + 'Keep 1e9 (user decision 2026-12-03, CM section 4.C).', '')
_h(LP, 'memory_inside_shrink_m', 'A remembered point deeper than this inside the footprint is a ghost and is dropped. Not shallower: the real body is smaller than the nominal footprint.', NODOC + 'Keep 0.2 m.', '')
_h(LP, 'pose_jump_reset_m', 'A pose step above this between two ticks counts as a teleport: all world-frame memory is dropped.', 'Larger than the biggest landmark fix you allow (scan_match_search_m is 2.0).', '')
_h(LP, 'scan_timeout_s', 'No /scan for this long: the rover holds still.', NODOC + 'Keep 0.6 s (the LiDAR is 10 Hz).', '')
_h(LP, 'boundary_margin_m', 'Distance kept from the edge of boundary_polygon.', NODOC + 'Keep 0.10 m.', 'Only used when boundary_polygon is set.')
_h(LP, 'pitch_gate_deg', 'Nose-down angle above which far LiDAR returns are ignored (floor hits on ramps). 0 = off.', NODOC + 'Keep 1.0 deg.', '')
_h(LP, 'corridor_mode', 'Two parallel walls (tunnel): centre between them and drive straight.', NODOC + 'Keep True.', '')
_h(LP, 'corridor_hold_s', 'The last corridor command is held this long when the wall fit fails.', NODOC + 'Keep 1.5 s.', '')
_h(LP, 'corridor_release_s', 'Longest standstill on the corridor centre line before the normal planner gets a cycle.', NODOC + 'Keep 4 s.', '')
_h(LP, 'narrow_entry_m', 'Distance before a narrow surface (bridge, ramp) where line tracking starts. Needs narrow_zones.', NODOC + 'Keep 1.5 m.', '')
_h(LP, 'narrow_lookahead_m', 'Pure-pursuit look-ahead on a narrow surface.', NODOC + 'Keep 0.6 m.', '')
_h(LP, 'narrow_v', 'Speed on a narrow surface.', NODOC + 'Keep 0.25 m/s.', '')
_h(LP, 'narrow_stop_margin', 'A LiDAR disc this close along the tracked line stops the narrow mode.', NODOC + 'Keep 0.02 m.', '')
_h(LP, 'narrow_stop_release_s', 'Longest narrow-mode stop on a straight line.', NODOC + 'Keep 4 s.', '')
_h(LP, 'narrow_centre_enabled', 'Steer on the opening centre measured by the LiDAR (curbs, ramp sides) instead of only the map line.', 'Run the bridge with it off and on; /rosout "narrow:" lines show measured_offset next to cross. A large gap between them with a known real offset proves it works.', 'Keep on. Off = the old map-line-only behaviour.')
_h(LP, 'narrow_half_gap_m', 'Distance from the opening centre to each inner edge. Used when only one side is measured.', 'Measure the inside width between the two curbs with a tape and halve it (the simulated bridge is 1.2 m, so 0.60).', 'Set to half the measured inner width. Wrong values bias a one-sided measurement by the same amount.')
_h(LP, 'narrow_gap_tol_m', 'A two-sided gap that differs from 2 x narrow_half_gap_m by more than this is not the opening and is ignored.', 'Look at the width= value of the "narrow:" log lines while crossing a bridge with good fits: the spread is the tolerance you need.', 'Spread of the measured width plus 0.05 m. Too big accepts a cone and a wall as an opening.')
_h(LP, 'narrow_meas_min_pts', 'LiDAR returns needed on a side before it counts. They must also spread 0.15 m along the path (a curb, not a post).', 'Count the n= values in the "narrow:" log lines at 1 m from the curb: at least twice the setting is safe.', 'Keep 4 for the 0.9 deg simulator scan; raise it on a denser real scan.')
_h(LP, 'narrow_meas_ahead_m', 'How far ahead of the rover the opening is looked for.', 'The distance at which the LiDAR first returns curb or ramp points (log: n= becomes non-zero).', 'Keep 2 m; shorter reacts later, longer mixes in things beyond the bridge.')
_h(LP, 'turn_cap_w_free', 'Turn rate up to which an arc may use full speed. Above it the speed limit falls linearly to turn_cap_v at max_w.', 'Log the commanded v and w (trace.csv cmd_v, cmd_w): a swing shows as v 0.6 with w near max_w (map 5, 2026-12-07).', 'Keep 0.9 rad/s; lower slows every bend, 0 turns the cap off.')
_h(LP, 'turn_cap_v', 'Speed limit of an arc that turns at max_w, so a sharp turn is nearly on the spot.', 'Watch the footprint corners in a full-rate turn: the swing radius is about v / max_w.', 'Keep 0.2 m/s.')
_h(LP, 'max_lat_accel', 'Upper limit of v x w for every arc (not the mover dash). In a bend of radius R the speed is at most sqrt(max_lat_accel x R).', 'Drive a marked bend of known radius at rising /speed_limit; note the speed where the rover starts to run wide or the camera loses the tape; set max_lat_accel to about v*v/R at 80 % of that speed.', 'Keep 0.25 m/s^2 (simulator: 0.42 left the lane in the first bend of PoC maps 2/4).')
_h(LP, 'parking_slow_radius_m', 'Distance to a goal with a wanted heading (/target_heading) inside which parking_v_cap applies.', 'The distance at which the rover can still stop and turn to the bay yaw inside the lane: measure it on the real rover.', 'Keep 2.5 m.')
_h(LP, 'parking_v_cap', 'Speed limit near a goal with a wanted heading.', 'Slowest speed at which the rover still reaches the bay within the parking timeout.', 'Keep 0.3 m/s.')
_h(LP, 'tape_tilt_gate', 'Switch for the tilt gate on the tape map. On: no tape point is recorded while the rover is tilted.', 'Compare the tape map after a ramp run with the switch on and off (a ramp run with it off leaves tape cells metres off the real tape).', 'Keep on.')
_h(LP, 'tape_tilt_angle_rad', 'Pitch or roll above which no tape point is recorded.', 'Pitch / roll from /imu/data on level ground at rest (noise) and on the ramp (about 0.2 rad).', 'Above the level-ground noise, far below the ramp angle: 0.05 rad.')
_h(LP, 'tape_tilt_rate_rad_s', 'Pitch rate above which no tape point is recorded.', 'Pitch rate when the rover enters a ramp at crawl speed, from /imu/data.', 'About half of that rate; 0 turns it off.')
_h(LP, 'tape_tilt_settle_s', 'Time after the tilt ends during which no tape point is recorded.', 'Time the body needs to stop rocking after a ramp, from /imu/data pitch.', 'Keep 0.8 s.')
_h(LP, 'sensor_use_log_s', 'Period of the "sensor use:" counter line in the planner log.', 'Not measured: it is a log period.', 'Keep 30 s.')
_h(LP, 'narrow_shift_alpha', 'Low-pass gain of the measured shift per planner cycle (10 Hz). 1 = no filtering.', 'Watch shift= in the log: it should settle in about 1 s without jumping.', 'Lower for a noisy scan, higher for a faster correction.')
_h(LP, 'narrow_shift_hold_s', 'The last measured shift is held this long when the measurement drops out; then the map line is used again.', 'Time the gaps in the measurement (centre=held in the log) on a real bridge.', 'Keep 2 s.')
_h(LP, 'narrow_max_shift_m', 'Largest sideways shift of the map line. Bigger measured offsets are clamped.', 'The largest odom drift you expect between the map and the real bridge (0.29 m was seen in simulation).', 'A little above that drift; never above half the bridge slack.')
_h(LP, 'narrow_enter_tol_m', 'Before the bridge zone, a measured offset above this slows the approach to narrow_enter_v until it is lined up.', 'Footprint width 0.733 m on a 1.2 m deck leaves 0.23 m per side: use about a third of the slack.', 'Keep 0.08 m.')
_h(LP, 'narrow_enter_v', 'Approach speed while the rover is off the measured centre before the zone.', 'Slowest speed at which the rover still turns smoothly.', 'Keep 0.08 m/s.')
_h(LP, 'narrow_guard_stop_m', 'A LiDAR or front-ultrasonic point inside the footprint corridor this close ahead of the nose stops the rover and starts a back-off.', 'Measure the stopping distance at narrow_v (0.25 m/s) with a hand brake test; add 0.05 m.', 'Larger than the stopping distance, smaller than the obstacle spacing you must pass.')
_h(LP, 'narrow_guard_margin_m', 'Margin added to the half width of the guard corridor.', 'Pose and sensor error of the real rover (a few cm).', 'Keep 0.03 m.')
_h(LP, 'narrow_guard_back_m', 'Back-off distance straight back before the retry. Only done with the rear ultrasonic clear.', 'Enough to re-see the curb ends: about the sensor view distance minus the nose distance.', 'Keep 0.25 m.')
_h(LP, 'narrow_guard_retries', 'Back-off retries before the guard holds the stop for 5 s.', 'Count "narrow guard" lines in the log for one crossing.', 'Keep 2.')
_h(LP, 'narrow_stall_s', 'Commanded forward speed >= 0.1 m/s with measured speed below narrow_stall_v for this long counts as a hit (a wheel against a curb the scan plane cannot see).', 'Time from a hand-held wheel to the first "narrow guard" line.', 'Keep 2 s; below 1 s the start-up acceleration triggers it.')
_h(LP, 'narrow_stall_v', 'Measured speed below this is standing still.', 'Noise of the speed estimate at rest (/odometry/filtered_own twist, 20 s at rest).', 'Three times the rest noise.')
_h(LP, 'narrow_stage_enabled', 'Stage before a narrow zone: drive to a point on the bridge axis, turn there, stand still, measure the opening, re-align, then cross. Off = the old direct entry.', 'Run a bridge map with it off and on; with it on the log shows "narrow staging:" lines before "narrow surface mode started".', 'Keep on. Off only to compare.')
_h(LP, 'narrow_stage_dist_m', 'Staging point on the bridge axis this far before the ramp foot (the zone entry edge). The rover turns and measures there.', 'Needs room for the 0.6 m turning radius of the body and for the LiDAR to see the ramp sides (they start this far ahead).', 'Keep 1.2 m. Shorter: the turn swings onto the ramp. Longer: the curb ends are far for the LiDAR.')
_h(LP, 'narrow_stage_trigger_m', 'Staging starts when the rover is this close to a narrow zone and the goal is at or past it.', 'The distance at which the rover starts to head for the bridge in the log.', 'Keep 4 m.')
_h(LP, 'narrow_stage_tol_m', 'Measured offset of the opening centre from the rover that counts as aligned. Above it the rover does an S-move.', 'Slack of the deck: the footprint 0.733 m on a 1.2 m deck leaves 0.23 m per side. Pick well below it.', 'Keep 0.06 m; lower = more S-moves, higher = a worse entry.')
_h(LP, 'narrow_stage_measure_s', 'Stand still this long at the staging point and collect the opening measurement (median).', 'Count the measured_offset samples in the log at 10 Hz: at least 5 are enough.', 'Keep 1 s.')
_h(LP, 'narrow_stage_measure_timeout_s', 'No usable measurement after this long: go on with the map line (and log it). Never holds forever.', 'Look for "no measurement: map line" in the log.', 'Keep 4 s.')
_h(LP, 'narrow_stage_max_tries', 'S-moves (sideways re-alignments) tried at the staging point before the rover goes on with the best offset.', 'Count "align_turn" lines in the log for one crossing.', 'Keep 3.')
_h(LP, 'narrow_stage_retries', 'Times the rover may go back to the staging point after a guard hit or a bad state in the zone. Then it holds and logs.', 'Count "retreat" lines in the log for one crossing.', 'Keep 2.')
_h(LP, 'narrow_stage_hold_s', 'Hold time after the retries are used up. Then one more round of retries starts.', 'The time an operator needs to step in.', 'Keep 15 s.')
_h(LP, 'narrow_stage_meas_ahead_m', 'Look-ahead of the staging measurement (from the rover), longer than narrow_meas_ahead_m because the ramp starts 1.2 m ahead.', 'The distance at which curb ends and ramp sides give LiDAR returns (log: n= is non-zero).', 'Keep 2.5 m.')
_h(LP, 'narrow_stage_retreat_max_m', 'No retreat to the staging point from deeper than this on the deck: the old short back-off is used there.', 'Length of the ramp that is safe to reverse.', 'Keep 3 m.')
_h(LP, 'narrow_stage_bad_yaw_deg', 'Inside the zone, a heading error above this to the tracked line sends the rover back out to the staging point.', 'Heading error at which the log shows the wheels leaving the deck.', 'Keep 25 deg.')
_h(LP, 'narrow_stage_bad_cross_m', 'Inside the zone, an offset from the tracked line above this sends the rover back out to the staging point.', 'Deck slack per side (0.23 m for the 1.2 m deck).', 'Keep 0.22 m.')
_h(LP, 'narrow_ramp_pitch_rad', 'IMU pitch above this means the rover is on the ramp: the yaw rate is limited to narrow_ramp_w_max.', 'Pitch in the trace while climbing (-0.17 rad on the sim ramp).', 'Keep 0.08 rad.')
_h(LP, 'narrow_ramp_w_max', 'Yaw rate limit on the ramp. The slope allows no turning; the lateral error is fixed before the ramp.', 'Compare commanded w and real yaw change on the ramp in the trace.', 'Keep 0.15 rad/s.')

# ---- Lane
_h(LE, 'cam_pitch', 'Camera nose-down angle used to project the image onto the ground. A 0.02 rad error moves the tape about 0.1 m at 2 m.',
   'Measure the mount angle (guide 1), then check: two tape strips 1.76 m apart, rover centred, /lane_offset_v2 x must be about 0; move 0.3 m left and x must read about +0.3 (TG 9.2). Pitch + = nose down (REP 103, y left).',
   'Edit it in robot_geometry.yaml camera_pitch (Geometry tab). Do not change it without redoing TG 9.2.')
_h(LE, 'down_camera', 'true = this node reads the downward front camera (/camera_down/image_raw) with the down_* values below. false = the main camera.',
   'Set by the launch argument down_camera (simulation.launch.py default true, rover_bringup.launch.py default false until the second webcam is fitted).', 'Keep it equal to tape_view_down of local_planner_node.')
_h(LE, 'down_cam_x', 'Down camera lens ahead of base_link, for the ground projection.', 'Tape-measure from the middle of the wheel axles (on the ground) to the lens, along x forward (TG 1; frames.md).', 'Edit in the Geometry tab (camera_down_x).')
_h(LE, 'down_cam_y', 'Down camera lens left of base_link (+ = left).', 'Tape-measure from the rover centre line to the lens (0 when it is on the centre line).', 'Edit in the Geometry tab (camera_down_y).')
_h(LE, 'down_cam_z', 'Down camera lens height above the ground.', 'Tape-measure the lens height above the floor (TG 1).', 'Edit in the Geometry tab (camera_down_z).')
_h(LE, 'down_cam_pitch', 'Down camera nose-down angle used to project the image onto the ground. 0.02 rad moves the tape about 0.05 m.',
   'Put a phone level on the camera body and read the angle below the horizontal. Check: lay two tape strips 1.76 m apart, rover centred, /lane_offset_v2 x about 0; move the rover 0.3 m left, x about +0.3.',
   'Edit in the Geometry tab (camera_down_pitch). Set the lens height first.')
_h(LE, 'down_hfov', 'Down camera horizontal field of view. Sets the width of the ground view.', 'Calibrate the webcam with a checkerboard (camera_calibration package): hfov = 2 x atan((width / 2) / focal_px). The webcam field of view is not published.', 'Edit in the Geometry tab (camera_down_hfov).')
_h(LE, 'down_x_min', 'Nearest ground distance (ahead of base_link) of the bird eye view of the down camera.', 'About the ground distance of the bottom image row: x = camera_down_x + camera_down_z / tan(pitch + half vertical FOV). Default 0.55 m.', 'Keep it just beyond the bottom row; a smaller value only adds black rows.')
_h(LE, 'down_x_max', 'Farthest ground distance of the down camera view that is used.', 'The far ground rows are stretched and noisy; the default 2.1 m is just under the top image row of the default mount.', '')
_h(LE, 'down_assumed_width', 'Real lane width for the down camera. The view shows both tapes only at the far end, so the width cannot be learned.', 'Measure the distance between the two tape centre lines on the real course (TG 9.5). Keep it equal to 2 x lane_half_width of local_planner_node.', '')
_h(LE, 'down_min_len_m', 'Shortest tape piece (m) the Hough step keeps with the down camera. The down view is only 1.5 m deep.', NODOC + 'Keep 0.30 (main camera: 0.45).', '')
_h(LE, 'down_stripe_min_len_m', 'Shortest thin-stripe tape piece (m) kept with the down camera.', NODOC + 'Keep 0.20 (main camera: 0.30).', '')
_h(LE, 'down_single_min_len', 'Tape length (m) at which one visible tape fixes the lane alone, down camera. Too low: a short piece of anything gives a lane.', NODOC + 'Keep 0.50 (main camera: 0.90).', '')
_h(LE, 'down_full_len', 'Tape length (m) at which a side counts as fully seen (confidence), down camera.', NODOC + 'Keep 0.80 (main camera: 1.20).', '')
_h(LE, 'cam_x', 'Camera lens position ahead of base_link, for the ground projection.', 'Tape-measure from the middle of the wheel axles (on the ground) to the lens, along x forward (TG 1; frames.md).', 'Edit in the Geometry tab (camera_x).')
_h(LE, 'cam_z', 'Camera lens height above the ground.', 'Tape-measure the lens height above the floor (TG 1).', 'Edit in the Geometry tab (camera_z).')
_h(LE, 'hfov', 'Camera horizontal field of view, for the ground projection.', 'Calibrate the camera with a checkerboard (camera_calibration package) and compute hfov = 2 x atan((width / 2) / focal_px) (TG 9.1).', 'Set hfov and camera_focal_px together.')
_h(LE, 'intrinsics_file', 'Calibration file (camera_info YAML) of the main camera. With it the lane projection uses the measured focal length and image centre and removes the lens distortion. Empty = off.',
   'Run Calibration tab > Top camera: intrinsics. It saves src/igvc_description/config/camera_top_intrinsics.yaml. Use the full path of that file.', 'Restart the lane_estimator_node after setting it. Calibrate at the image size the camera runs at.')
_h(LE, 'down_intrinsics_file', 'Calibration file (camera_info YAML) of the down camera. With it the lane projection uses the measured focal length and image centre and removes the lens distortion. Empty = off.',
   'Run Calibration tab > Bottom camera: intrinsics. It saves src/igvc_description/config/camera_bottom_intrinsics.yaml. Use the full path of that file.', 'Restart the lane_estimator_node after setting it. Calibrate at the image size the camera runs at.')
_h(LE, 'x_max', 'Farthest ground distance the lane estimator uses. Larger sees further but is less accurate.', NODOC + 'Keep 2.4 m (the simulator view ends about 2.41 m, TG 9.3).', '')
_h(LE, 'assumed_width', 'Real lane width. With it the detector refuses a pair of lines of the wrong width at once. 0 = learn it from frames that show both lines.',
   'Measure the tape-to-tape distance of the real course (TG 9.5). Its test lane is 1.76 m.', 'After the camera pose is checked (TG 9.2).')
_h(LE, 'max_rate_hz', 'Most camera frames processed per second. Higher: more CPU on the Pi.', NODOC + 'Keep 10 Hz.', '')
_h(LE, 'publish_rate_hz', 'Rate of /lane_offset_v2 between camera frames (the kept lane is re-predicted from /pose).', 'CM section 3 lists /lane_offset_v2 at 20 Hz.', '')
_h(LE, 'hold_s', 'How long the last lane is kept when the tape is lost.', NODOC + 'Keep 1.0 s.', '')
_h(LE, 'use_scan', 'Ignore image regions that the LiDAR reports as obstacles.', NODOC + 'Keep True.', '')
_h(LE, 'lidar_x', 'LiDAR position ahead of base_link, used to place LiDAR points in the base frame.', 'Tape-measure from the mid-axle point on the ground to the LiDAR centre (TG 1).', 'Edit in the Geometry tab (lidar_x).')
_h(LP, 'lane_enabled', 'Use the camera lane cue as soft guidance. The LiDAR rollouts keep the veto.', NODOC + 'Keep True.', '')
_h(LP, 'lane_gain', 'Sideways goal shift per metre of lane offset. Higher: returns to the lane centre faster, can oscillate.', NODOC + 'Keep 1.5.', 'With lane_ki.')
_h(LP, 'lane_ki', 'Integral gain of the lane offset: pulls out a slowly varying drift bias.', NODOC + 'Keep 0.4 1/s.', 'With lane_gain.')
_h(LP, 'lane_max_shift', 'Largest sideways goal shift.', NODOC + 'Keep 0.8 m.', '')
_h(LP, 'lane_goal_cone', 'The lane cue acts only when the goal lies within this angle of the lane direction (not at a turn-off).', NODOC + 'Keep 1.05 rad.', '')
_h(LP, 'lane_max_abs_lat', 'A reported offset beyond this would put the rover outside the lane and is ignored.', 'About half the real lane width plus a little (lane width: TG 9.5).', '')
_h(LP, 'lane_score_w', 'Rollout score weight of the arc-end offset from the lane centre. 0 = off.', NODOC + 'Keep 1.0.', 'With lane_score_hw.')
_h(LP, 'lane_score_hw', 'Same for the arc-end heading against the lane.', NODOC + 'Keep 0.5.', 'With lane_score_w.')
_h(LP, 'lane_cue_timeout_s', 'A lane sample older than this is stale and not used.', NODOC + 'Keep 0.5 s.', '')
_h(LP, 'lane_edge_enabled', 'Treat the tape as a hard edge for the footprint (a rollout that crosses it is cut).', NODOC + 'Keep True.', '')
_h(LP, 'lane_half_width', 'Distance from a tape centre line to the lane centre. Wrong value: the rover thinks it is outside the lane or has too much room.',
   'Half of the tape-to-tape distance measured on the real course (TG 9.5). Sim value 0.88 m (a 1.76 m lane).', 'Same number as assumed_width / 2.')
_h(LP, 'lane_edge_margin_m', 'Closest the footprint may come to the tape centre line. Too low: touches the tape. Too high: cannot pass a cone in a narrow lane.', NODOC + 'Keep 0.05 m (half tape width 0.045).', '')
_h(LP, 'lane_edge_hold_m', 'The lane edge is held this far past the last sighting (an obstacle can hide the tape).', NODOC + 'Keep 3.0 m.', '')
_h(LP, 'lane_edge_hold_s', 'Time cap of that hold.', NODOC + 'Keep 60 s.', '')
_h(LP, 'lane_edge_stale_cone', 'A held edge is ignored when the goal bearing differs from the edge direction by more than this (U-turn). 0 = off.', NODOC + 'Keep 0.6 rad.', '')
_h(LP, 'lane_carrot_m', 'Aim this far ahead along the lane arc instead of straight at a far goal. 0 = off.', NODOC + 'Keep 2.5 m.', '')
_h(LP, 'tape_only_cap_m', 'Soft pass past the tape margin when no LiDAR obstacle is in the lane. 0 = off.', 'User decision 2026-12-04 (soft pass): keep the default 0.8 m (TG 11).', '')
_h(LP, 'lane_soft_cap_m', 'How far past the tape margin the rover may cross while an obstacle blocks the lane.', 'User decision 2026-12-04: keep 0.25 m (TG 11).', '')
_h(LP, 'lane_soft_w', 'Penalty per metre of that crossing.', NODOC + 'Keep 4.0.', '')
_h(LP, 'lane_soft_ahead_m', 'An obstacle this close ahead in the lane allows the soft pass.', NODOC + 'Keep 2.5 m.', '')
_h(LP, 'squeeze_pad_use_m', 'Part of the LiDAR cluster pad that the cone side may use in a squeeze.', NODOC + 'Keep 0.03 m.', '')
_h(LP, 'tape_map_enabled', 'Keep every seen tape point in a world-frame wall map for the whole run.', NODOC + 'Keep True.', '')
_h(LP, 'tape_confirm_hits', 'Camera frames that must see a tape cell before it becomes a wall. Too low: glare artefacts become walls.', NODOC + 'Keep 3.', '')
_h(LP, 'tape_view_down', 'true = the tape comes from the downward front camera, so a tape cell fades only when it lies in that camera ground footprint (camera_down_* geometry) and in the band 0.65-1.9 m ahead.', 'Set by the launch argument down_camera. Keep it equal to down_camera of lane_estimator_node.', '')
_h(LP, 'tape_curvature', 'Lane curvature from a circle fit to the tape map.', NODOC + 'Keep True.', '')
_h(LP, 'goal_chord_curvature', 'Bend prior from a goal far off the lane direction (only with an obstacle ahead).', NODOC + 'Keep True.', '')
_h(LP, 'gap_aim', 'Shift the goal into the legal gap beside the static obstacles ahead.', NODOC + 'Keep True.', '')

# ---- Obstacles / movers
_h(LO, 'min_range', 'LiDAR returns closer than this are dropped. Too high: close obstacles are missed.', 'The RPLiDAR minimum range of your model plus the self-hit check: no points inside the footprint with nothing near (TG 8.3).', '')
_h(LO, 'max_range', 'LiDAR returns farther than this are dropped.', NODOC + 'Keep 8 m (the sensor range of your model is the upper limit).', '')
_h(LO, 'gap_threshold', 'Distance jump that splits two obstacle clusters.', NODOC + 'Keep 0.25 m.', '')
_h(LO, 'min_cluster_points', 'Fewest points for an obstacle cluster. Too high: a thin cone leg or a black cone is missed.', 'Put a real cone 3 m ahead and check that it is seen (TG 8.5); lower the value if it is not.', '')
_h(LO, 'scan_fov_deg', 'Field of view used. Anything outside is dropped.', 'Set it to what the mount really sees; the arm and the chassis may block parts (TG 8.4). Mounted rover: 160 deg in rover_params.yaml.', 'With min_angle_deg and max_angle_deg (a FOV below 359 deg overrides them).')
_h(LO, 'min_angle_deg', 'Lowest scan angle used (only when the FOV is 360).', 'See scan_fov_deg (TG 8.4). Angles follow REP 103: 0 = forward, + = left.', '')
_h(LO, 'max_angle_deg', 'Highest scan angle used (only when the FOV is 360).', 'See scan_fov_deg (TG 8.4).', '')
_h(DO, 'speed_threshold', 'Slowest mover speed. Too low: wall jitter looks like a mover. Too high: slow movers are missed.', 'Owner 2026-12-23: about 0.1 m/s. The ray-cast sweep (tests/test_mover_tracker.py) finds 0.12 m/s movers only part of the time.', '')
_h(DO, 'match_dist_limit', 'Largest distance to match a cluster to a track between two frames.', NODOC + 'Keep 0.6 m.', '')
_h(DO, 'consecutive_frames_req', 'Frames of motion needed to confirm a mover.', NODOC + 'Keep 4.', '')
_h(DO, 'confirm_clear_frames', 'Clear frames before the mover lock is released (15 frames = about 1.5 s).', NODOC + 'Keep 15.', '')
_h(DO, 'movers_enabled', 'Treat moving obstacles as movers. Off: this node publishes no /dynamic_obstacles, so nothing is a mover.', 'Rover launch default true since 2026-12-23 (owner: movers can appear anywhere); false = PoC. The launch argument movers_enabled sets it and also does not start the node when false.', 'Set the same value on local_planner_node and task_state_machine_node.')
_h(DO, 'mover_min_diameter_m', 'Smallest cluster diameter (2 x radius) that can be a mover. Smaller: LiDAR noise.', NODOC + 'Keep 0.1 m.', 'The planner checks the same limit.')
_h(DO, 'mover_max_diameter_m', 'Largest cluster diameter that can be a mover. Larger: a wall or a big fixed object.', NODOC + 'Keep 0.8 m.', 'The planner checks the same limit.')
_h(DO, 'mover_max_speed', 'A track faster than this is not a mover (a cluster that jumps to another object).', NODOC + 'Keep 0.6 m/s (the rover top speed).', '')
_h(DO, 'mover_view_half_angle_rad', 'The WHOLE cluster (bearing plus its half width) must lie within this bearing. At the edge of the view only part of an object is seen and its centroid slides.', 'A little less than the half field of view of the mount (160 deg = 1.4 rad): 1.2 rad.', 'The planner has its own mover_view_half_angle_rad.')
_h(DO, 'mover_view_max_range_m', 'The whole cluster (range plus its extent) must lie within this range: a piece cut by the range limit slides.', NODOC + 'Keep 5.8 m (below the 8 m obstacle range).', '')
_h(DO, 'mover_max_rover_turn_rad_s', 'While the rover turns faster than this no motion is counted and every track is reset (the scan sweeps static things; pose and scan are never exactly in step).', 'Block 2b ray-cast sweep (tools/validation/mover_sweep.py, 230 deg): 0.35 rad/s with the turn compensation (pose at the scan stamp, ego margin, rotating-frame ego lock, wall-line memory): 25/25 on curves, 0 false movers. Was 0.15 (0/25 on curves).', '')
_h(DO, 'mover_ego_sigma_s', 'Timing error between the pose and the scan that is left after the pose is interpolated (or extrapolated) to the scan stamp. In a turn at yaw rate w it moves a static point at range r by r x w x this; twice that over the velocity baseline is added to the speed gate.', NODOC + 'Keep 0.03 s. Higher: fewer false movers in turns, slow movers on curves found later.', '')
_h(DO, 'mover_coast_s', 'A confirmed mover that is not seen (hidden behind another mover or a pole, a dropout) is kept this long at its predicted position, with a wider association gate. Found again there, it keeps its confirmation at once.', NODOC + 'Keep 1.5 s.', '')
_h(DO, 'mover_dir_tol_deg', 'Largest change of the velocity direction between two frames for the motion to count as consistent.', NODOC + 'Keep 35 deg.', '')
_h(DO, 'mover_ego_min_rel_speed', 'A cluster whose world velocity is within this of the rover velocity keeps its place in the rover frame: a view artefact (the visible end of a wall), not a mover.', NODOC + 'Keep 0.12 m/s.', '')
_h(DO, 'mover_chain_gap_m', 'Clusters whose edges are closer than this are merged first: a wall comes as a chain of 0.45 m pieces (then too big), a 0.5 m barrel as two pieces (then one).', NODOC + 'Keep 0.2 m.', 'Below gap_threshold of lidar_obstacle_node.')
_h(DO, 'mover_min_net_m', 'Net world displacement over the 2.5 s track history needed. The cut point of a 0.45 m piece slides a few cm along a short wall; a mover goes farther.', NODOC + 'Keep 0.2 m.', '')
_h(LP, 'movers_enabled', 'Treat moving obstacles as movers: bands, wait and dash, evade. Off: /dynamic_obstacles is ignored, no track or band exists, every obstacle is an ordinary LiDAR-memory obstacle.', 'Keep False for the PoC (user decision 2026-12-06). The launch argument movers_enabled sets it.', 'Set the same value on dynamic_obstacle_node and task_state_machine_node.')
_h(LP, 'mover_min_diameter_m', 'Smallest cluster diameter that can be a mover.', NODOC + 'Keep 0.1 m.', '')
_h(LP, 'mover_max_diameter_m', 'Largest cluster diameter that can be a mover. Too high: a wall piece becomes a mover.', NODOC + 'Keep 0.8 m.', '')
_h(LP, 'mover_view_half_angle_rad', 'The cluster must lie within this bearing of the LiDAR axis. At the edge of the field of view only part of a cluster is seen and its centre jumps.', 'A little less than the half field of view of the real mount (TG 8.4). Mounted rover: 160 deg = 1.4 rad, so 1.2 rad.', '')
_h(LP, 'mover_view_max_range_m', 'The cluster must lie within this range (fully in view).', NODOC + 'Keep 5.8 m.', '')
_h(LP, 'mover_corridor_margin_m', 'A mover counts only within the lane half width plus this distance (or inside boundary_polygon when it is set). With no lane cue and no polygon the place is not checked.', NODOC + 'Keep 1.0 m.', 'With lane_half_width.')
_h(LP, 'mover_path_horizon_s', 'A measured mover matters only when its track, predicted at constant velocity, meets the planned path corridor within this time (mover_relevance.py).', NODOC + 'Keep 4 s.', '')
_h(LP, 'mover_path_look_m', 'Length of the planned path (the arc of the command on a curve, else the line to the goal) the movers are checked against.', NODOC + 'Keep 6 m (about the LiDAR range used).', '')
_h(LP, 'mover_zone_tag', 'Optional: when route waypoints have names holding this text, the mover stack runs only on the legs to those waypoints. No such waypoint = movers everywhere.', 'Default "dynamic zone". Leave the route untagged for movers everywhere (owner 2026-12-23).', 'With mover_zone_route_file.')
_h(LP, 'mover_zone_route_file', 'Route yaml read for the zone tags; empty = corridor_route_file (rover_bringup passes route_file).', NODOC + 'Keep empty.', '')
_h(LP, 'mover_zone_match_m', 'The current target within this distance of a tagged waypoint = inside the zone.', NODOC + 'Keep 0.25 m.', '')
_h(LP, 'mover_max_rover_turn_rad_s', 'No mover is measured while the rover turns faster than this: a turning scan makes static things look like movers.', NODOC + 'Keep 0.35 rad/s (= the tracker; Block 2b).', '')
_h(LP, 'mover_min_disp_m', 'Smallest net displacement of a mover within mover_min_span_s. Smaller: centroid jitter.', NODOC + 'Keep 0.3 m.', '')
_h(LP, 'mover_min_span_s', 'Time over which the net displacement must reach mover_min_disp_m.', NODOC + 'Keep 1.0 s.', '')
_h(LP, 'mover_min_speed', 'Slowest speed of a mover. The history window grows up to 6 s for a slow track (mover_definition.motion_window).', 'Block 2b sweep: 0.10 m/s (= the tracker speed_threshold); slow class 23/25 at the planner (was 0/25 with 0.15).', '')
_h(LP, 'mover_max_speed', 'Fastest speed of a mover. Faster movers are out of scope (faster than the rover).', NODOC + 'Keep 0.6 m/s.', '')
_h(LP, 'mover_max_step_speed', 'A single step between two sightings faster than this means the track jumped to another object (an ID swap in a slalom).', NODOC + 'Keep 1.2 m/s.', '')
_h(LP, 'mover_max_dir_spread_deg', 'Largest spread of the step directions of the track. A real mover walks a straight line.', NODOC + 'Keep 30 deg.', '')
_h(LP, 'mover_max_path_rms_m', 'Largest rms distance of the path from a straight line fit.', NODOC + 'Keep 0.12 m.', '')
_h(LP, 'mover_cross_min_deg', 'Angle between mover velocity and rover heading where the crossing class starts. Below it the mover goes the same way and counts as static.', NODOC + 'Keep 37 deg.', '')
_h(LP, 'mover_cross_max_deg', 'Angle where the crossing class ends. Beyond it the mover comes head-on and counts as static.', NODOC + 'Keep 143 deg.', '')
_h(LP, 'mover_unsure_deg', 'Within this angle of a class limit the class is unsure: the rover slows, the band stays shut, no dash.', NODOC + 'Keep 8 deg.', '')
_h(LP, 'mover_unsure_speed_cap', 'Speed cap while an unsure mover is near.', NODOC + 'Keep 0.25 m/s.', '')
_h(LP, 'mover_unsure_range_m', 'An unsure mover closer than this caps the speed.', NODOC + 'Keep 3 m.', '')
_h(LP, 'mover_unsure_hold_s', 'An unsure mover that stays unsure this long becomes a static obstacle (the rover must not wait for ever).', NODOC + 'Keep 20 s.', '')
_h(TS, 'movers_enabled', 'Use /dynamic_obstacles at all. Off: ignored (also the enable_dynamic_stop stop).', 'Keep False for the PoC (user decision 2026-12-06).', 'Set the same value on local_planner_node.')
_h(LP, 'evade_hold_s', 'The evade stays latched this long after the mover track is lost.', NODOC + 'Keep 2.5 s.', '')
_h(LP, 'cross_speed_w', 'Score weight of speed while crossing a mover band: short time in the mover path.', NODOC + 'Keep 1.0.', '')
_h(LP, 'yield_fsm', 'Old stop-wait-resume mover logic (replaced by the band and door model).', NODOC + 'Keep False.', '')
_h(TS, 'enable_dynamic_stop', 'Stop for any entry of /dynamic_obstacles. Off: the planner handles movers.', NODOC + 'Keep False.', '')
_h(TS, 'head_on_timeout_s', 'Longest wait at a waypoint for the final heading to be reached.', NODOC + 'Keep 8 s.', '')

# ---- Signs & state machine
_h(TS, 'max_stop_dist_m', 'Camera range of a STOP sign at which the rover halts. The camera is ahead of base_link, so the stop distance from the sign is larger.', 'Try a STOP sign: the rover must halt within 1 m of the sign (TG 13.4). The sim value 0.75 gave 1.3 to 1.4 m from the sign.', '')
_h(TS, 'stop_hold_s', 'Seconds the rover stands still at a STOP sign.', NODOC + 'Keep 5.0 s (competition STOP sign hold).', '')
_h(TS, 'max_signal_dist_m', 'Range at which a traffic signal is acted on.', NODOC + 'Keep 3.0 m.', '')
_h(TS, 'signal_hold_max_s', 'Longest RED/AMBER hold when GREEN is never read. 0 = wait for GREEN only.', NODOC + 'Keep 60 s.', '')
_h(TS, 'require_route', 'Safety switch for the route. True: with no route_file and no waypoints_json the node logs an ERROR, goes to IDLE and publishes zero /cmd_vel. False (default): it then drives the built-in table, which is the Gazebo course, so the real rover must set True.', 'Test: start the stack with True and no route_file; the log says "IDLE: no route given" and /cmd_vel stays zero (BRINGUP_GUIDE step l0).', 'Set True in the params copy of the real rover before any floor run. Needs a node restart.')
_h(TS, 'red_reread_block_s', 'When a RED hold ends because signal_hold_max_s ran out (no GREEN read), new RED / AMBER reads are ignored for this long, so one false or far lamp read cannot latch the hold again for ever.', 'Set it to the time the rover needs to drive past the place of the false read: about 20 s at 0.3 m/s covers 6 m. 0 turns it off. Default 20 s.', 'With signal_hold_max_s.')
_h(TS, 'max_arrow_dist_m', 'Range at which an arrow sign is acted on.', NODOC + 'Keep 2.0 m.', '')
_h(TS, 'max_speed_dist_m', 'Range at which a speed-limit sign is acted on.', NODOC + 'Keep 2.5 m.', '')
_h(TS, 'min_sign_dist_m', 'Sign reads closer than this are ignored.', NODOC + 'Keep 0.35 m.', '')
_h(TS, 'stop_extrapolate_s', 'A STOP sign that left the (narrow) view is still acted on this long (plus 5 s per metre of range still to drive), from its last range minus the distance driven. 0 = off.', NODOC + 'Keep 8 s (sim result, poc_bench 2026-12-05).', '')
_h(TS, 'sign_confirm_count', 'Reads needed to confirm a sign.', NODOC + 'Keep 2.', 'With sign_confirm_window_s.')
_h(TS, 'sign_confirm_window_s', 'Time window for those reads (STOP, RED, AMBER).', NODOC + 'Keep 0.8 s.', 'With sign_confirm_count.')
_h(TS, 'sign_confirm_window_green_s', 'Time window for GREEN, which is read only every 2 to 4 s.', NODOC + 'Keep 5 s.', '')
_h(TS, 'amber_slow_ticks', 'Ticks of slow driving after AMBER.', NODOC + 'Keep 10.', '')
_h(TS, 'amber_slow_speed_mps', 'Speed during that slow phase.', NODOC + 'Keep 0.2 m/s.', '')
_h(TS, 'terrain_speed_mps', 'Speed cap while crossing terrain.', NODOC + 'Keep 0.3 m/s.', '')
_h(TS, 'decision_timeout_s', 'No readable QR in the decision zone after this long: take the default branch (RIGHT).', NODOC + 'Keep 20 s.', '')
_h(TS, 'decision_wait_only', 'Wait for the QR route without the old 5 s timeout.', NODOC + 'Keep True.', '')
_h(TS, 'qr_route_radius_m', 'A route QR counts only within this distance of the decision zone entry.', NODOC + 'Keep 8 m.', '')
_h(TS, 'pass_through_lateral_m', 'A corner waypoint is accepted when the rover passes within this distance of the leg line.', NODOC + 'Keep 0.8 m.', 'With pass_through_radius_m.')
_h(TS, 'pass_through_radius_m', '... and within this distance of the waypoint.', NODOC + 'Keep 1.2 m.', 'With pass_through_lateral_m.')
_h(TS, 'park_tol_m', 'Parking position tolerance.', 'Final check: parking position under 0.15 m and heading under 5 deg (TG 13.5). Default 0.08 m.', '')
_h(TS, 'park_yaw_tol_rad', 'Parking heading tolerance.', 'See park_tol_m (TG 13.5: heading under 5 deg = 0.087 rad). Default 0.10 rad.', '')
_h(TS, 'park_timeout_s', 'Parking gives up after this time.', NODOC + 'Keep 40 s.', '')
_h(TS, 'route_file', 'Route file for the mission. Empty = built-in.', 'Write your own from measured positions (BG section on a route file; the poc_bench_* routes are for simulated maps).', 'Set before the node starts.')
_h(TS, 'checkpoint_file', 'Checkpoint file passed by the launch file. Not used here.', NODOC + 'Leave empty.', '')
_h(TS, 'arm_enabled', 'Arm fitted: stow at start, pick and place. Off for the PoC.', 'Turn on only with the arm fitted and tested (TG 10).', 'Set the same value on serial_bridge_node.')
_h(TS, 'grip_min_current_a', 'Grip current below this after closing = nothing in the gripper = a real failure.', 'Measure the current with nothing in the gripper and with the payload; set it halfway between (TG 10.5). Default 0.30 A.', 'Only with the arm on.')
_h(CAM, 'enable_sign_detection', 'Detect traffic signs in the camera image. Off saves CPU.', NODOC + 'Keep True.', '')
_h(CAM, 'enable_consensus_filter', 'Confirm a sign over several frames before it is reported.', NODOC + 'Keep True.', 'With consensus_window_size.')
_h(CAM, 'consensus_window_size', 'Frames in the consensus window.', NODOC + 'Keep 5.', 'With enable_consensus_filter.')
_h(CAM, 'enable_homography_warp', 'Straighten the QR code before decoding.', NODOC + 'Keep True.', '')
_h(CAM, 'qr_code_side_m', 'Printed QR code side (ASSUMED). It sets the QR range estimate.', 'Measure the printed QR code side with a ruler, without the quiet zone.', '')
_h(CAM, 'publish_debug_image', 'Publish the annotated debug image. Costs CPU on the Pi.', NODOC + 'Turn off on the rover if the CPU is busy.', '')
_h(CAM, 'sign_red_ground_cut_m', 'Nearest visible ground. Red below this image row is ignored when looking for a STOP sign.', 'About the nearest ground distance the camera sees (TG 9.3 measures the view window).', '')
_h(CAM, 'sign_ground_obj_max_h_m', 'A blue blob that fits a ground-standing object this tall is not an arrow board.', NODOC + 'Keep 1.5 m.', '')
_h(CAM, 'sign_arm_mask_pad_px', 'Padding of the arm mask for sign detection.', NODOC + 'Keep 40 px. Not needed with the arm off.', '')
_h(CAM, 'sign_arm_hist_s', 'Sign detection masks every arm pose of this window (servo lag).', NODOC + 'Keep 2.5 s. Not needed with the arm off.', '')
_h(CAM, 'sign_red_min_val', 'Lowest brightness (HSV V) that still counts as red for STOP and speed-limit signs. A dark-lit STOP face is below the old 60 and was not seen at all (maps 3 and 5).', 'Hold a STOP sign in the camera in the worst light of the arena and read the V of its red in the annotated image tool. Set it about 10 below that. Lower values let dark red clutter in.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'sign_min_px', 'Smallest sign size in pixels. Smaller red blobs are ignored.', 'Set it to the pixel size of a sign at the farthest distance you want to react to (size_m x focal_px / distance).', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'sign_min_dist_m', 'Physical gate: a sign that would be nearer than this is rejected (computed from the known real sign size).', 'Use the distance at which the sign fills the picture. Default 0.3 m.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'sign_max_dist_m', 'Physical gate: a sign that would be farther than this is rejected. It also sets the smallest sign size that can pass.', 'Use the farthest distance at which the digits and letters can still be read in your camera. Default 8 m.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'sign_height_min_m', 'Physical gate: height of the sign centre above the floor from the pinhole model (camera height and pitch). Red things lower than this (crates on the floor, tape) are not signs.', 'Measure the lowest sign centre in the arena with a tape measure. Set it a little below.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'sign_height_max_m', 'Physical gate: height of the sign centre above the floor. Red things higher than this are not signs.', 'Measure the highest sign centre in the arena. Set it a little above.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'sign_range_basis_m', 'Size used for the distance in the sign event (distance = size x focal / height in pixels). The state machine halts on this number, so change it only together with max_stop_dist_m. It is not the size gate.', 'Keep 0.35 m. It reproduces the old output.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'stop_size_m', 'Real STOP sign width. It turns the pixel size into a distance for the physical gate.', 'Measure the real sign across the flats with a ruler. The sim sign is 0.45 m.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'stop_min_score', 'Score of the octagon test (vertex count, roundness, solidity, inner letters, red fill). Higher = fewer false STOPs, more missed ones.', 'Look at the grey rejected boxes in /camera/image_annotated/compressed. Raise it while real STOP signs still pass with margin.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'stop_min_solidity', 'A STOP sign is a solid shape. Torn or clutter shapes have a lower value.', 'Default 0.85. Lower it only if a partly hidden sign is missed.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'stop_min_red_fill', 'A STOP sign is mostly red (the letters take about 15 %). A ring or a frame has less.', 'Default 0.45 (the tested default; change it only when real signs fail).', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'stop_min_white', 'The STOP letters are low saturation. A plain red blob (lamp, crate) has none.', 'Default 0.03. Raise it if red crates are read as STOP.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'speed_size_m', 'Real outer diameter of the red ring.', 'Measure the sign with a ruler. The sim sign is about 0.35 m.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'ring_min_circularity', 'How round the ring must be. Perspective makes it elliptic.', 'Default 0.82 passes +-30 deg yaw. Raise it if round red things are read as speed signs.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'ring_max_red_fill', 'A ring is mostly hollow. A solid red disc is not a speed sign.', 'Default 0.6. Raise it for a thick red ring.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'ring_min_white', 'The inside of the ring must be light (low saturation).', 'Default 0.40 (the tested default; change it only when real signs fail).', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'speed_digit_min_px', 'Below this the result is the plain SPEED_LIMIT (no number). The digits need about 12 px of height.', 'Default 36 px (the tested default; change it only when real signs fail).', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'speed_digit_min_corr', 'cv2.matchTemplate score of the best digit pair (20 / 30 / 50).', 'Default 0.35. Raise it if wrong numbers are published.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'speed_digit_margin', 'Otherwise the result is the plain SPEED_LIMIT (never a wrong number).', 'Default 0.04 (the tested default; change it only when real signs fail).', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'light_min_sat', 'A lit lens is bright and saturated. Pale blobs are ignored.', 'Default 100 (the tested default; change it only when real signs fail).', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'light_min_val', 'A lit lens is bright. Dim colour blobs are ignored.', 'Default 100. Lower it if the lamp is dim in the camera.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'light_lens_m', 'Real lens diameter. It gives the distance and the published range of a lamp.', 'Measure the lit lens with a ruler. The sim lens is 0.15 m.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'light_min_lens_px', 'Smaller coloured dots are ignored.', 'Default 5 px (the tested default; change it only when real signs fail).', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'light_max_dist_m', 'Physical gate from the lens size.', 'Default 12 m (the tested default; change it only when real signs fail).', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'light_height_min_m', 'Physical gate: lens height from the pinhole model.', 'Measure the lowest lens in the arena. Set it a little below.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'light_height_max_m', 'Physical gate: lens height from the pinhole model.', 'Measure the highest lens in the arena. Set it a little above.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'light_housing_dark_v', 'A lit lens must sit in a dark housing. A red lamp without housing is not a traffic light.', 'Read the V of the housing in the image. Set it about 30 above.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'light_housing_dark_frac', 'Higher = stricter housing test.', 'Default 0.55 (the tested default; change it only when real signs fail).', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'light_slot_check', 'For housings with three lenses the lit position must agree with the hue. Turn it off for a housing with another order.', 'Keep True unless the real lamp has another order.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'light_max_cross', 'Widest dark housing across its long axis, in lens diameters (a signal housing is about 1.6). A car body or a wall is wider and is not a lamp.', 'Measure housing width / lens diameter on the real lamp. Set it about 1.5 times that.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'light_min_fill', 'A lit lens is a filled disc. The speckled outline of a dim red sign face passes the colour mask only in scattered pixels, so its lit share is low.', 'Look at the grey rejected boxes ("lens not filled"). Raise it if dim red signs are read as lamps, lower it if a real lamp with a big glare core is rejected. Default 0.55.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'light_lens_min_v', 'A lit lens is bright in absolute terms: its median brightness (HSV V) must reach this value. A STOP sign face in a dark tunnel reaches only about 100.', 'Read the V of a lit lens in the image at the farthest distance you need (blur lowers it). Set it about 20 below that. Default 120.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'light_min_contrast', 'A lit lens is much brighter than its dark housing and background: lens brightness / housing brightness must reach this value. A sign face is as dark as its surroundings (ratio about 1).', 'Divide the V of the lit lens by the V of the housing in the image. Set it to about half of that. Default 2.0.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'sign_track_match_px', 'Per-sign consensus: a detection joins the track of the same tag within this distance (or 0.6 x its size). Two signs farther apart stay two tracks.', 'Default 60 px (the tested default; change it only when real signs fail).', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'sign_track_expire', 'After this many missed frames the track is dropped.', 'Default 3 (the tested default; change it only when real signs fail).', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'sign_annotate_rejects', 'Shows why a blob was not a sign in /camera/image_annotated/compressed. Costs a little CPU.', 'Keep True while tuning.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'sign_stage1_scale', 'Stage 1 of the sign detector finds coloured candidate boxes on a copy of the frame at this scale; the shape tests run only inside those boxes at full resolution. Smaller = faster, but thin rings and small lenses can disappear.', 'Lower it until a small far sign (about 20 px) is no longer found, then go one step back up. Default 0.5 is tested in the bank.', 'Part of the shape-first sign detector (sign_detect.py).')
_h(CAM, 'sign_idle_every_n', 'While no sign or lamp is tracked, the detector looks at only 1 frame in N (every frame once something is tracked). It saves CPU on the Pi.', 'Raise it while the CPU is busy. A sign needs 2 looked-at frames to be confirmed, so N = 2 at 15 Hz adds about 0.13 s. Default 2.', 'Part of the CPU budget.')
_h(CAM, 'qr_full_every_n', 'QR codes are decoded inside candidate boxes (dense black/white blocks). When no box gives a code, the whole frame is decoded on 1 frame in N, so a small or low-contrast code is still found.', 'Raise it to save CPU. A code that stage 1 misses is then found N frames later at the latest. Default 10.', 'Part of the CPU budget.')

# ---- Serial bridge
_h(SB, 'port', 'Serial port of the Arduino Mega.', 'Use the udev alias (BG, SETUP_RASPBERRY_PI): /dev/ttyMEGA. Port names like ttyUSB0 change between boots.', 'Before the stack starts.')
_h(SB, 'baud_rate', 'Serial speed to the Mega. A mismatch gives no data.', 'Must equal the firmware: 115200 (SETUP_FIRMWARE).', 'Change firmware and bridge together.')
_h(SB, 'enable_imu_serial', 'Publish /imu/data from the Mega 0x20 frames.', 'On when the BNO085 is wired to the Mega (BG section on the IMU).', '')
_h(SB, 'arm_enabled', 'Send arm frames to the Mega. Off for the PoC.', 'Turn on only with the arm fitted (TG 10).', 'Same value as task_state_machine_node.')
_h(SB, 'enable_flow_vo', 'Publish /vo_speed from the flow sensor frames (0x04). Default off.', 'Turn on after the bench test: /vo_speed rate, x positive when pushed forward, y positive when pushed left, z above 0.3 (TG 5.2).', 'Set before flow_scale_init.')
_h(SB, 'flow_height_offset_m', 'Offset added to the flow sensor height.', 'Bench item (BG appendix B). Measure the sensor height above the floor with a ruler.', '')
_h(SB, 'flow_swap_axes', 'Swap the flow x and y axes (sensor mounted rotated).', 'Push the rover forward by hand: x must be positive. If the forward push shows in y, swap (TG 5.2).', 'Before the signs.')
_h(SB, 'flow_sign_x', 'Sign of the flow x axis (1 or -1).', 'Push the rover forward by hand: /vo_speed x must be positive (TG 5.2). If it is negative, set -1.', 'After flow_swap_axes.')
_h(SB, 'flow_sign_y', 'Sign of the flow y axis (1 or -1).', 'Push the rover left by hand: /vo_speed y must be positive (TG 5.2). REP 103: y is left.', 'After flow_swap_axes.')
_h(SB, 'flow_pos_x', 'Flow sensor position ahead of base_link.', 'Tape-measure from the mid-axle point on the ground to the sensor, x forward (BG appendix B bench item).', '')
_h(SB, 'flow_pos_y', 'Flow sensor position to the left of base_link.', 'Tape-measure to the left of the centre line, y left (REP 103).', '')

_h(LP, 'ultrasonic_enabled', 'Use the 5 ultrasonic ranges as obstacle points in the planner. Off: LiDAR only. They see low curbs and close objects the LiDAR plane misses.', 'Not measured. Turn off only if the sensors are not fitted or give false echoes.', 'Keep True when the sensors are wired. Never ran on real sensors (only simulation and unit tests).')
_h(LP, 'ultrasonic_mem_s', 'An ultrasonic point is kept this long after the last echo, so the rover remembers a close object it just passed.', 'Time from last echo to when the object leaves the sensor view at your speed.', 'Keep 2 s.')
_h(LP, 'ultrasonic_range_max_use_m', 'Echoes farther than this are not used. Far echoes are wide and noisy.', 'Put a post at known distances in front of one sensor; use the range where the reading is stable.', 'Keep 1.8 m.')
_h(LP, 'ultrasonic_point_radius_m', 'Radius given to an ultrasonic obstacle point when the footprint is checked.', 'Ranging noise of the sensor on a post (a few cm).', 'Keep 0.05 m.')
_h(LP, 'ultrasonic_clear_margin_m', 'A stored ultrasonic point is dropped when a newer reading of a sensor that covers it measures free space more than this beyond the point.', 'Mount and range error of the sensor (a few cm).', 'Keep 0.12 m.')
_h(SB, 'enable_ultrasonic', 'Publish the 5 ultrasonic ranges (/ultrasonic/*) from the Mega frames.', 'Bench: ros2 topic echo /ultrasonic/<name> with a hand in front of each sensor.', 'Turn off if the sensors are not wired.')
_h(CAM, 'lane_enabled', 'true = this camera also fits the lane / tape and publishes /lane_offset. false = it does signs, traffic light and QR only.', 'Set by the launch argument down_camera: true down camera = this value false. One camera does the lane, never both.', 'Keep it opposite to down_camera of lane_estimator_node.')


def help_set_text(p):
    """Third part of the help: how to set it. Composed from the catalogue so it can never disagree with the restart flags."""
    if p.restart:
        how = 'Restart needed. %s reads this value once, at start. Set it, then restart %s (a live Set is stored but not used).' % (p.node, p.node)
    else:
        how = 'Live. Press Set: %s uses the new value on its next cycle.' % p.node
    if p.kind in ('float', 'int'):
        u = (' ' + p.unit) if p.unit else ''
        rng = 'Editor range %g to %g%s (not a hard node limit). Change by steps of %g%s.' % (p.lo, p.hi, u, p.step, u)
    elif p.kind == 'bool':
        rng = 'True or False.'
    elif p.kind == 'choice':
        rng = 'One of: %s.' % ', '.join(p.choices)
    else:
        rng = 'Text.'
    order = HELP[p.key][2]
    return ' '.join(x for x in (how, rng, ('Order: ' + order) if order else '') if x)


def help_for(p):
    """(what, find, set) for a catalogue entry."""
    what, find, _ = HELP[p.key]
    return what, find, help_set_text(p)
