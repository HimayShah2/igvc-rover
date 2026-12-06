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
    ('lane_estimator_node', n) for n in ('publish_rate_hz', 'cam_x', 'cam_z', 'cam_pitch', 'hfov', 'x_max', 'assumed_width')
} | {('task_state_machine_node', 'arm_enabled')}      # arm_enabled: __init__ decides the stow / grasp set-up, later reads only gate it
# Parameters read only in __init__ but kept live by an add_on_set_parameters_callback.
LIVE_VIA_CALLBACK = {('local_planner_node', 'boundary_margin_m')}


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

# ---------------------------------------------------------------- Lane (guide step 9, planner lane terms)
T, N = TAB_LANE, 'lane_estimator_node'
_f(T, N, 'cam_pitch', 0.08, -0.5, 0.8, 0.005, 'rad', 'Camera nose-down angle. Critical: 0.02 rad moves the tape about 0.1 m at 2 m (guide 9.2).')
_f(T, N, 'cam_x', 0.325, 0.0, 1.0, 0.005, 'm', 'Camera lens position ahead of base_link.')
_f(T, N, 'cam_z', 0.4, 0.05, 1.0, 0.005, 'm', 'Camera lens height above the ground.')
_f(T, N, 'hfov', 1.229, 0.5, 2.5, 0.005, 'rad', 'Camera horizontal field of view. From the checkerboard calibration (guide 9.1).')
_f(T, N, 'x_max', 2.4, 1.0, 6.0, 0.1, 'm', 'Farthest ground distance the estimator uses.')
_f(T, N, 'assumed_width', 0.0, 0.0, 4.0, 0.01, 'm', 'Real lane width. 0 = learn it (guide 9.5).')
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
_f(T, N, 'speed_threshold', 0.18, 0.02, 2.0, 0.01, 'm/s', 'A track faster than this is a mover.')
_f(T, N, 'match_dist_limit', 0.6, 0.1, 2.0, 0.05, 'm', 'Largest distance to match a cluster to a track.')
_i(T, N, 'consecutive_frames_req', 4, 1, 30, 'frames', 'Frames of motion needed to confirm a mover.')
_i(T, N, 'confirm_clear_frames', 15, 1, 100, 'frames', 'Clear frames before the mover lock is released.')
N = 'local_planner_node'
_f(T, N, 'evade_hold_s', 2.5, 0.0, 10.0, 0.1, 's', 'The evade stays latched this long after the mover track is lost.')
_f(T, N, 'cross_speed_w', 1.0, 0.0, 5.0, 0.1, '', 'Score weight of speed while crossing a mover band.', False)
_b(T, N, 'yield_fsm', False, 'Old stop-wait-resume mover logic (replaced by the band model).', False)
N = 'task_state_machine_node'
_b(T, N, 'enable_dynamic_stop', False, 'Stop for any /dynamic_obstacles entry.')
_f(T, N, 'head_on_timeout_s', 8.0, 1.0, 60.0, 0.5, 's', 'Longest wait at a waypoint for the heading to be reached.', False)

# ---------------------------------------------------------------- Signs & state machine
T, N = TAB_SIGNS, 'task_state_machine_node'
_f(T, N, 'max_stop_dist_m', 0.75, 0.2, 5.0, 0.05, 'm', 'Camera range of a STOP sign at which the rover halts.')
_f(T, N, 'max_signal_dist_m', 3.0, 0.5, 8.0, 0.1, 'm', 'Range at which a traffic signal is acted on.')
_f(T, N, 'signal_hold_max_s', 60.0, 0.0, 300.0, 1.0, 's', 'Longest RED / AMBER hold if GREEN is never read. 0 = wait for GREEN only.')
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

# ---------------------------------------------------------------- Serial bridge (all read at start)
T, N = TAB_SERIAL, 'serial_bridge_node'
_s(T, N, 'port', '/dev/ttyMEGA', 'Serial port of the Arduino Mega.')
_i(T, N, 'baud_rate', 115200, 9600, 2000000, 'baud', 'Serial speed. Must equal the firmware.')
_b(T, N, 'enable_imu_serial', True, 'Publish /imu/data from the Mega 0x20 frames.')
_b(T, N, 'arm_enabled', False, 'Send arm frames to the Mega. Off for the PoC.')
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
