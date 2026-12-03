import math
import random
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Twist, PoseStamped, Vector3
from std_msgs.msg import Bool, Float32
from igvc_msgs.msg import ObstacleList
from sensor_msgs.msg import LaserScan, Imu
from rclpy.qos import qos_profile_sensor_data
try:
    from igvc_description.geometry import geo
except ImportError:  # geometry yaml package not installed: keep the built-in defaults
    def geo(name, default, logger=None):
        return default


def parse_boundary(values):
    """Flat [x0, y0, x1, y1, ...] -> ((N, 2) array, None), or (None, None) when empty (boundary off), or (None, error text)."""
    v = [float(q) for q in (values if values is not None else [])]
    if not v:
        return None, None
    if len(v) % 2 or len(v) < 6:
        return None, 'boundary_polygon needs an even count of values and at least 3 vertices'
    return np.array(v, dtype=float).reshape(-1, 2), None


def footprint_polygon_gap(poly, cx, cy, th, half_l, half_w):
    """Gap (m) between the footprint rectangle at each world pose (cx, cy, th: equal-length arrays) and the boundary of `poly`
    ((N, 2) vertices). Positive = the footprint is inside, by that distance to the nearest edge. Negative = outside, or an edge
    touches it (-1e-9). Exact: the distance is taken from every polygon edge to the rectangle, the sign from its centre."""
    cx, cy, th = np.asarray(cx, float), np.asarray(cy, float), np.asarray(th, float)
    a, b = poly, np.roll(poly, -1, axis=0)
    c, s = np.cos(th)[:, None], np.sin(th)[:, None]

    def local(px, py):
        dx, dy = px[None, :] - cx[:, None], py[None, :] - cy[:, None]
        return dx * c + dy * s, -dx * s + dy * c
    ax, ay = local(a[:, 0], a[:, 1])                       # (poses, edges): edge ends in the footprint frame
    bx, by = local(b[:, 0], b[:, 1])

    def to_box(px, py):
        return np.hypot(np.maximum(np.abs(px) - half_l, 0.0), np.maximum(np.abs(py) - half_w, 0.0))
    d = np.minimum(to_box(ax, ay), to_box(bx, by))
    ex, ey = bx - ax, by - ay
    den = np.maximum(ex * ex + ey * ey, 1e-12)
    for kx, ky in ((half_l, half_w), (half_l, -half_w), (-half_l, half_w), (-half_l, -half_w)):   # box corners to each edge
        t = np.clip(((kx - ax) * ex + (ky - ay) * ey) / den, 0.0, 1.0)
        d = np.minimum(d, np.hypot(kx - (ax + t * ex), ky - (ay + t * ey)))
    # an edge that crosses the rectangle has distance 0: separating-axis test (box x, box y, edge normal)
    sep = (np.maximum(ax, bx) < -half_l) | (np.minimum(ax, bx) > half_l) | (np.maximum(ay, by) < -half_w) | (np.minimum(ay, by) > half_w)
    nx, ny = -ey, ex
    sep |= np.abs(nx * ax + ny * ay) > half_l * np.abs(nx) + half_w * np.abs(ny)
    touch = ~sep
    d = np.where(touch, 0.0, d).min(axis=1)
    # centre inside polygon (even-odd rule)
    x0, y0, x1, y1 = a[:, 0][None, :], a[:, 1][None, :], b[:, 0][None, :], b[:, 1][None, :]
    py_, px_ = cy[:, None], cx[:, None]
    crossing = ((y0 > py_) != (y1 > py_)) & (px_ < (x1 - x0) * (py_ - y0) / np.where(y1 == y0, 1e-12, y1 - y0) + x0)
    inside = (crossing.sum(axis=1) % 2) == 1
    return np.where((d <= 0.0) | ~inside, -np.maximum(d, 1e-9), d)


def points_outside_zones(P, rx, ry, yaw, zones):
    """P = (N, 2) scan points in base_link; zones = (x0, y0, x1, y1) rectangles in odom. Returns the points that lie outside every zone."""
    if not zones or P.shape[0] == 0:
        return P
    c, s = math.cos(yaw), math.sin(yaw)
    wx = rx + c * P[:, 0] - s * P[:, 1]
    wy = ry + s * P[:, 0] + c * P[:, 1]
    inside = np.zeros(P.shape[0], dtype=bool)
    for z in zones:
        inside |= (wx >= z[0]) & (wx <= z[2]) & (wy >= z[1]) & (wy <= z[3])
    return P[~inside]


def pitch_range_gate(pitch, lidar_h, gate_deg, r_min=0.8):
    """Range (m from the LiDAR) beyond which a return is not trusted while the nose points down (REP 103: pitch > 0 = nose down).
    The scan plane is rigid with the body. Pitched down by `pitch` on a ramp end or crest, it meets the floor `lidar_h / tan(pitch)` ahead
    (more where the floor is lower than the ramp): a straight 'wall' that is no obstacle, and, as the rover moves, a 'mover'. Inactive
    (inf) below `gate_deg` or when gate_deg <= 0; otherwise 0.9 * lidar_h / tan(pitch), never below r_min."""
    if gate_deg <= 0.0 or pitch < math.radians(gate_deg):
        return math.inf
    return max(r_min, 0.9 * lidar_h / math.tan(min(pitch, 1.2)))


def lane_end_cost(lat, hdg, xe, ye, te, lat_ref=0.8):
    """Lane-keeping cost of an arc end pose (xe, ye, te in base_link). lat / hdg = camera lane cue (rover offset left of the
    lane centre in m, rover heading left of the lane in rad). Returns (|lateral offset of the end|/lat_ref capped at 1, |end heading error|/pi)."""
    lat_e = lat + xe * math.sin(hdg) + ye * math.cos(hdg)
    h_e = math.atan2(math.sin(hdg + te), math.cos(hdg + te))
    return min(abs(lat_e) / lat_ref, 1.0), abs(h_e) / math.pi


class LocalPlannerNode(Node):
    """
    Sample-and-score local planner (Dynamic-Window / DWB style, the Nav2 default family).

    Every cycle it:
      1. keeps obstacles in a world-frame memory (the 160 deg LiDAR only sees ahead of the rover, so an
         obstacle that is beside the body must not be forgotten),
      2. rolls out candidate constant-(v, w) arcs over a short horizon,
      3. rejects arcs whose swept rover footprint (0.954 x 0.733 m rectangle) would hit an obstacle
         or that cannot be stopped before the contact point,
      4. picks the arc with the best weighted score of goal progress, end-heading, clearance and speed.

    The old artificial-potential-field force law is gone; a stall detector still injects an escape
    waypoint for the local-minimum case (report section 4.4).
    """

    # rover footprint in base_link (wheels outermost). Overall 0.954 x 0.733 m (document, p.3)
    HALF_L = geo('footprint_length', 0.954) / 2.0
    HALF_W = geo('footprint_width', 0.733) / 2.0
    LIDAR_X = geo('lidar_x', 0.425)         # lidar_link offset ahead of base_link

    def __init__(self):
        super().__init__('local_planner_node')
        geo('footprint_length', 0.954, self.get_logger())   # warns once when robot_geometry.yaml is missing
        self.declare_parameter('max_v', 0.6)               # m/s (60 RPM x r 0.10 m = 0.628 m/s ceiling)
        self.declare_parameter('max_w', 1.4)               # rad/s
        # approach slow-down: v_cap = max(approach_v_min, approach_gain * goal distance). Was 0.12 / 0.9: the rover crawled into
        # every intermediate waypoint (S9 e00 2026-12-02: mean 0.21 m/s). Precise stops (pick, parking) set /speed_limit or drive themselves.
        self.declare_parameter('approach_v_min', 0.15)     # m/s
        self.declare_parameter('approach_gain', 0.9)       # 1/s
        self.declare_parameter('speed_score_w', 0.15)      # rollout score weight of v / max_v
        self.declare_parameter('goal_tolerance', 0.15)     # m
        self.declare_parameter('horizon_s', 3.0)
        self.declare_parameter('safety_margin', 0.07)      # m of free space kept around the footprint
        self.declare_parameter('max_decel', 0.8)           # m/s^2 used for the stoppability check
        self.declare_parameter('max_accel', 100.0)         # m/s^2 ramp-up limit (100 = OFF: the 0.8 window starved the rollouts beside obstacles, S9 e00 2026-12-03) on the published forward speed (braking is not limited)
        self.declare_parameter('speed_change_w', 0.0)      # 0 = OFF; rollout score weight of |v - last v| / max_v: holds a steady speed (cmd jumped 0.1<->0.5 each cycle)
        self.declare_parameter('obstacle_memory_s', 30.0)
        self.declare_parameter('pose_jump_reset_m', 1.5)   # pose step between two ticks above this = teleport: drop all world-frame state
        # A 2D LiDAR cannot tell a climbable ramp from a wall. Rectangles [xmin, ymin, xmax, ymax, ...] (world frame)
        # where LiDAR returns are NOT treated as obstacles. Empty by default: nothing about the field layout is assumed.
        # The mission/state-machine layer (or a test) declares a climbable structure here; all-zero = no zone.
        self.declare_parameter('traversable_zones', [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('lane_topic', '/lane_offset_v2')  # camera lane cue from the colour-agnostic lane_estimator_node
        self.declare_parameter('lane_enabled', True)       # camera lane cue ON: passes s1c 160/160 (docs/UPDATES.md); LiDAR rollouts still veto unsafe arcs
        # Camera lane cue = soft path guidance: the goal is moved sideways (along the lane normal) by
        #   -(lane_gain * lat + lane_ki * integral(lat dt)), clamped to lane_max_shift,
        # so a waypoint that is off by localisation drift (a slowly varying bias: hence the integral) is pulled back to the lane
        # centre. The LiDAR rollouts still decide what is admissible, so the camera can never steer into an obstacle.
        self.declare_parameter('lane_gain', 1.5)
        self.declare_parameter('lane_ki', 0.4)             # 1/s
        self.declare_parameter('lane_max_shift', 0.8)      # m
        self.declare_parameter('lane_goal_cone', 1.05)     # rad: only when the goal lies roughly along the lane (not a turn-off)
        # Arena boundary: flat [x0, y0, x1, y1, ...] in the odom frame; empty = off. A rollout whose swept footprint comes within
        # boundary_margin_m of an edge, or leaves the polygon, is cut at that point like an obstacle hit; escape waypoints must lie inside.
        self.declare_parameter('boundary_polygon', Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('boundary_margin_m', 0.10)
        self.declare_parameter('evade_hold_s', 2.5)        # s the evade stays latched (mover predicted from its last measured state) after the measured track is lost
        self.declare_parameter('lane_score_w', 1.0)        # rollout score weight of the arc END offset from the lane centre (0 = off); needs the lane cue
        self.declare_parameter('lane_score_hw', 0.5)       # same for the arc end heading versus the lane direction
        self.declare_parameter('lane_max_abs_lat', 0.9)    # m: a reported offset beyond this would put the rover outside the lane: ignore

        self.max_v = self.get_parameter('max_v').value
        self.max_w = self.get_parameter('max_w').value
        self.approach_v_min = float(self.get_parameter('approach_v_min').value)
        self.approach_gain = float(self.get_parameter('approach_gain').value)
        self.speed_score_w = float(self.get_parameter('speed_score_w').value)
        self.goal_tol = self.get_parameter('goal_tolerance').value
        self.lane_w = self.get_parameter('lane_score_w').value
        self.lane_hw = self.get_parameter('lane_score_hw').value
        self.T = self.get_parameter('horizon_s').value
        self.margin = self.get_parameter('safety_margin').value
        self.a_dec = self.get_parameter('max_decel').value
        self.a_acc = float(self.get_parameter('max_accel').value)
        self.speed_change_w = float(self.get_parameter('speed_change_w').value)
        self.mem_s = self.get_parameter('obstacle_memory_s').value
        self.pose_jump_m = float(self.get_parameter('pose_jump_reset_m').value)
        z = list(self.get_parameter('traversable_zones').value)
        self.zones = [tuple(z[i:i + 4]) for i in range(0, len(z) - 3, 4) if any(abs(v) > 1e-9 for v in z[i:i + 4])]
        self.boundary, err = parse_boundary(self.get_parameter_or('boundary_polygon', Parameter('boundary_polygon', Parameter.Type.DOUBLE_ARRAY, [])).value)   # unset = off
        if err:
            self.get_logger().error(err)
        self.boundary_margin = float(self.get_parameter('boundary_margin_m').value)
        self.add_on_set_parameters_callback(self._params_cb)   # the mission layer may declare the bridge/ramp zone at run time
        self.rev_cycles = 0
        self.meas_speed, self.prev_pose_t = 0.0, None
        self.heading = None                # (x, y, yaw): final heading wanted at the waypoint (x, y), from /target_heading
        self.dyn_last_raw = None
        self.yield_state, self.yield_t0 = 'GO', 0.0
        self.yield_seen_t = 0.0
        self.evading = False
        self.evade_hold_s = float(self.get_parameter('evade_hold_s').value)
        self.evade_ghost = None            # last measured intruder track (x, y, vx, vy, r, t): predicted at constant velocity during the hold
        self.evade_last_t = -1e9           # last time a MEASURED intruder was seen
        self.unmeasured_ok_after = 0.0     # until this time an UNMEASURED track cannot start a stop (it already timed out once: a wall edge)
        self.cl_hist = []                  # (t, wx, wy, cx, cy): nearest scan point straight ahead + centroid of its cluster
        self.dyn_pad = 0.20                # m extra radius around a moving obstacle (prediction error)

        self.dt = 0.15
        self.steps = int(round(self.T / self.dt))
        self.v_samples = np.array([0.0, 0.10, 0.20, 0.30, 0.40, 0.50, 0.60]) * (self.max_v / 0.6)
        fr = np.array([0.02, 0.05, 0.10, 0.18, 0.28, 0.4, 0.55, 0.7, 0.85, 1.0])   # dense near 0 for corridors
        self.w_samples = np.concatenate([-self.max_w * fr[::-1], [0.0], self.max_w * fr])
        self.rev_v = -0.15

        self.current_pose = None
        self.target_waypoint = None
        self.obstacles = []
        self.mem = {}                      # cell -> (wx, wy, t_last_seen): raw LiDAR points in the world frame
        self.scan_pts = np.zeros((0, 2))   # latest scan in base_link
        self.CELL = 0.06
        self.PT_R = 0.04                   # radius given to every LiDAR point

        self.lane_lat_err = 0.0
        self.lane_hdg_err = 0.0
        self.lane_conf = 0.0
        self.lane_hist = []               # recent (lat, hdg) samples: the camera is only trusted while it is self-consistent

        self.lane_shift = 0.0              # m, low-passed lateral goal correction from the camera
        self.lane_cost_cue = None          # (lat, hdg) while the lane cue is in use this cycle, else None
        self.lane_int = 0.0                # m*s, integral of the camera lateral offset (leaks away while the camera is not usable)
        self.last_plan_t = None
        self.prev_w = 0.0
        self.prev_v = 0.0
        self.prev_v_t = None
        # Skid-steer scrub: the rover turns slower than commanded (measured ~0.65x in sim; real 6WD skid-steers vary with
        # ground). The rollouts assume the commanded w is achieved, so the achieved/commanded yaw-rate ratio is learned
        # from the IMU heading and the command is scaled by its inverse (feed-forward, slow low-pass, clamped).
        self.yaw_gain = 1.0
        self.last_cmd = (0.0, 0.0)         # (v, w) actually sent last cycle
        self.last_yaw = None               # (yaw, t)
        self.progress_ref = None           # (distance, time)
        self.escape_goal = None            # (x, y, expiry_time)
        self.arrived = None                # (x, y): waypoint with a heading requirement that the rover has reached (latched)
        self.creep_ref = None              # (dist, t): final-approach creep progress reference
        self.creep_t = -1e9                # last time the final creep was commanded
        self.backout_until = 0.0           # after a stall escape: reverse arcs are candidates until this time
        self.detour = None                 # (side, expiry): lean the goal bearing to one side to pass an obstacle that sits on the goal line

        self.create_subscription(PoseStamped, '/pose', self.pose_cb, 10)
        self.create_subscription(PoseStamped, '/target_waypoint', self.wp_cb, 10)
        self.create_subscription(ObstacleList, '/obstacle_list', self.obs_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.declare_parameter('pitch_gate_deg', 4.0)      # nose down by more than this: ignore LiDAR returns beyond pitch_range_gate (floor hits); 0 = off
        self.pitch_gate_deg = float(self.get_parameter('pitch_gate_deg').value)
        self.lidar_h = geo('wheel_radius', 0.10) + 0.05    # scan plane height above the support plane (URDF lidar_joint)
        self.gate_r = math.inf                             # current range gate (from /imu/data pitch)
        self.pitch_hist = []                               # last ~1 s of IMU pitch samples (rad)
        self.tilted = False                                # pitched or rocking: the scan plane sweeps static walls, so they look like movers
        self.create_subscription(Imu, '/imu/data', self.imu_cb, qos_profile_sensor_data)
        self.create_subscription(Vector3, self.get_parameter('lane_topic').value, self.lane_cb, 10)
        # moving obstacles: world-frame tracks with a velocity estimate; rollouts are scored against where each one WILL be
        self.dyn_tracks = []               # dicts x, y, vx, vy, r, t (world frame)
        self.dyn_pending = None            # latest /dynamic_obstacles message not yet consumed
        self.create_subscription(ObstacleList, '/dynamic_obstacles', self.dyn_cb, 10)
        self.speed_limit = 0.0             # m/s from /speed_limit (<= 0 means no limit)
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        self.create_subscription(Vector3, '/target_heading', self.heading_cb,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Float32, '/speed_limit', self.speed_limit_cb,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # /planner_pause (latched): True = another node (the vision grasp) drives /cmd_vel; the planner then publishes nothing
        self.paused = False
        self.create_subscription(Bool, '/planner_pause', self.pause_cb,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.create_timer(0.1, self.plan_step)   # 10 Hz
        self.get_logger().info('LocalPlannerNode (rollout planner with obstacle memory) running at 10 Hz.')

    # ---------------------------------------------------------------- callbacks
    def _params_cb(self, params):
        for p in params:
            if p.name == 'traversable_zones':
                z = [float(v) for v in p.value]
                self.zones = [tuple(z[i:i + 4]) for i in range(0, len(z) - 3, 4) if any(abs(v) > 1e-9 for v in z[i:i + 4])]
            elif p.name == 'boundary_polygon':
                poly, err = parse_boundary(p.value)
                if err:
                    return SetParametersResult(successful=False, reason=err)
                self.boundary = poly
            elif p.name == 'boundary_margin_m':
                self.boundary_margin = float(p.value)
        return SetParametersResult(successful=True)

    def _boundary_gap(self, x, y, th, pose):
        """Footprint-to-boundary gap along a base-frame rollout (x, y, th) from world pose (rx, ry, yaw). Positive = inside."""
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return footprint_polygon_gap(self.boundary, pose[0] + c * x - s * y, pose[1] + s * x + c * y, pose[2] + th, self.HALF_L, self.HALF_W)

    def _escape_in_bounds(self, rx, ry, ang):
        """True when a straight 1.5 m escape leg at world bearing `ang` keeps the footprint inside the boundary by the margin."""
        if self.boundary is None:
            return True
        st = np.arange(1, 16) * 0.1
        gap = footprint_polygon_gap(self.boundary, rx + st * math.cos(ang), ry + st * math.sin(ang), np.full(st.shape, ang), self.HALF_L, self.HALF_W)
        return bool(gap.min() >= self.boundary_margin)

    def pause_cb(self, msg):
        self.paused = bool(msg.data)

    def speed_limit_cb(self, msg):
        self.speed_limit = float(msg.data)

    def pose_cb(self, msg):
        self.current_pose = msg

    def wp_cb(self, msg):
        if self.target_waypoint is None or math.hypot(
            msg.pose.position.x - self.target_waypoint.pose.position.x,
            msg.pose.position.y - self.target_waypoint.pose.position.y,
        ) > 0.20:
            self.progress_ref = None
            self.escape_goal = None
            self.detour = None
            self.arrived = None
            self.creep_ref = None
        self.target_waypoint = msg

    def heading_cb(self, msg):
        self.heading = (float(msg.x), float(msg.y), float(msg.z))

    def obs_cb(self, msg):
        self.obstacles = msg.obstacles

    def dyn_cb(self, msg):
        cur = [(float(o.x), float(o.y), float(o.radius)) for o in msg.obstacles]
        if cur == self.dyn_last_raw:
            return                       # dynamic_obstacle_node re-sends its last detection (lidar frame) for ~1.5 s: stale, not a sighting
        self.dyn_last_raw = cur
        self.dyn_pending = cur

    def _update_dyn(self, rx, ry, yaw, now):
        """Track /dynamic_obstacles (lidar frame) in the world frame. A 2D LiDAR sees a different arc of a cylinder as the viewpoint
        changes, so a centroid measured from a MOVING rover drifts like the rover itself. Velocity is therefore learned only while the
        rover is (nearly) stationary: a new track is 'unmeasured' (vok False) until it has 4 such updates. A track survives 3 s
        without a detection."""
        c, s = math.cos(yaw), math.sin(yaw)
        still = self.meas_speed < 0.08 and not self.tilted   # tilted scan plane: wall hit points shift, no velocity learning
        if still and self.last_yaw is not None and now - self.last_yaw[1] > 1e-3:
            # last_yaw still holds the previous tick's (yaw, t) here: it is overwritten later in the same tick
            yaw_rate = abs(math.atan2(math.sin(yaw - self.last_yaw[0]), math.cos(yaw - self.last_yaw[0]))) / (now - self.last_yaw[1])
            still = yaw_rate < 0.15                     # turning on the spot also sweeps the LiDAR arc: no velocity learning
        if self.dyn_pending is not None:
            for ox, oy, orad in self.dyn_pending:
                if math.hypot(ox, oy) > self.gate_r:
                    continue                 # nose down: floor beyond the ramp end, not an object
                bx = ox + self.LIDAR_X
                wx, wy = rx + c * bx - s * oy, ry + s * bx + c * oy
                if any(z[0] <= wx <= z[2] and z[1] <= wy <= z[3] for z in self.zones):
                    continue                 # ramp / bridge edge seen by the LiDAR: not a mover
                best, bd = None, 0.8
                for tr in self.dyn_tracks:
                    d = math.hypot(wx - tr['x'], wy - tr['y'])
                    if d < bd and tr['t'] != now:
                        best, bd = tr, d
                if best is None:
                    self.dyn_tracks.append(dict(x=wx, y=wy, vx=0.0, vy=0.0, r=max(orad, 0.2), t=now, n=1, ns=0, vok=False, ref=(wx, wy, now)))
                else:
                    if still:
                        m0 = best.setdefault('m0', (wx, wy, now))   # first still sample: net displacement check below
                        rx0, ry0, rt0 = best['ref']
                        span = now - rt0
                        if span >= 0.4:                        # velocity from a 0.4 s+ baseline: centroid jitter / span stays small
                            vx, vy = (wx - rx0) / span, (wy - ry0) / span
                            sp = math.hypot(vx, vy)
                            if sp > 2.0:
                                vx, vy = vx * 2.0 / sp, vy * 2.0 / sp
                            if best['vok'] and math.hypot(vx - best['vx'], vy - best['vy']) > 0.25:
                                best['vok'], best['ns'] = False, 1           # it turned round or changed speed: measure again
                                best['m0'] = (wx, wy, now)
                            a = 0.5 if best['ns'] >= 1 else 1.0
                            best['vx'] += a * (vx - best['vx']); best['vy'] += a * (vy - best['vy'])
                            best['ns'] += 1
                            best['ref'] = (wx, wy, now)
                            # Net displacement must agree with the velocity: a wall fragment whose centroid jitters between
                            # neighbouring fragments gets 0.2 m/s from 0.4 s baselines but does not go anywhere (S1 tunnel 2026-12-01).
                            mspan = now - m0[2]
                            disp = math.hypot(wx - m0[0], wy - m0[1])
                            sp_est = math.hypot(best['vx'], best['vy'])
                            moved = disp >= max(self.VOK_MIN_DISP, self.VOK_DISP_FRAC * sp_est * mspan)
                            if best['ns'] >= 3 and moved:
                                best['vok'] = True
                            elif best['vok'] and mspan >= 2.0 and not moved:
                                best['vok'], best['ns'] = False, 1           # velocity not borne out by its position: unmeasured again
                                best['m0'] = (wx, wy, now)
                    else:
                        best.pop('m0', None)
                        best['ref'] = (wx, wy, now)             # moving rover: restart the baseline, keep the old velocity
                    best.update(x=wx, y=wy, r=max(orad, 0.2), t=now, n=best['n'] + 1)
            self.dyn_pending = None
        self.dyn_tracks = [t for t in self.dyn_tracks if now - t['t'] < 3.0]

    def _track_base(self, tr, rx, ry, yaw):
        """Track position and velocity in the base frame."""
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = tr['x'] - rx, tr['y'] - ry
        return (dx * c + dy * s, -dx * s + dy * c, tr['vx'] * c + tr['vy'] * s, -tr['vx'] * s + tr['vy'] * c)

    VOK_MIN_DISP = 0.10      # m: a track must move this far (rover still) before its velocity counts
    VOK_DISP_FRAC = 0.5      # net displacement >= this x speed x time since the first still sample
    EVADE_T = 10.0
    PROBE_CLUSTER_R = 0.5    # m: scan points this close to the probe's nearest point form its cluster (centroid direction check)
    YIELD_STILL_S = 6.0      # s: a yield track that moved less than YIELD_STILL_M in this time is not a mover
    YIELD_STILL_M = 0.30     # m: a real mover at >= 0.10 m/s covers >= 0.6 m in 6 s
    YIELD_UNMEASURED_MAX_S = 20.0   # s: longest hold for a moving but unmeasured track in or near the corridor

    def _closing_probe(self, rx, ry, yaw, now):
        """Direct check for something coming at us along our heading, independent of the cluster tracker (a head-on mover is split
        into fragments that never become a measured track). Follows the nearest scan point inside a narrow cone ahead in the WORLD
        frame: a wall or parked object stays put (speed ~0), a mover coming at the rover moves towards it. A consistent track of that
        point at 0.12-1.0 m/s towards the rover becomes a synthetic measured track, so the evade rule sees it."""
        P = self.scan_pts
        self.dyn_tracks = [t for t in self.dyn_tracks if not t.get('syn')]
        P = points_outside_zones(P, rx, ry, yaw, self.zones)   # a ramp / bridge slope is not a mover: its nearest point 'closes in' as the rover pitches onto it
        if P.shape[0]:
            sel = P[(P[:, 0] > 0.5) & (np.abs(P[:, 1]) < 0.6)]
        else:
            sel = P
        if sel.shape[0] == 0:
            self.cl_hist = []
            return
        k = int(np.argmin(sel[:, 0] ** 2 + sel[:, 1] ** 2))
        c, s_ = math.cos(yaw), math.sin(yaw)
        wx = rx + c * sel[k, 0] - s_ * sel[k, 1]
        wy = ry + s_ * sel[k, 0] + c * sel[k, 1]
        awx = rx + c * P[:, 0] - s_ * P[:, 1]
        awy = ry + s_ * P[:, 0] + c * P[:, 1]
        near = (awx - wx) ** 2 + (awy - wy) ** 2 < self.PROBE_CLUSTER_R ** 2
        cx, cy = (float(np.mean(awx[near])), float(np.mean(awy[near]))) if np.any(near) else (wx, wy)
        if self.cl_hist and math.hypot(wx - self.cl_hist[-1][1], wy - self.cl_hist[-1][2]) > 0.35:
            self.cl_hist = []                                       # a different object: start again
        self.cl_hist = [h for h in self.cl_hist if now - h[0] <= 1.5] + [(now, wx, wy, cx, cy)]
        t0, x0, y0, cx0, cy0 = self.cl_hist[0]
        span = now - t0
        if span < 1.0 or len(self.cl_hist) < 6:
            return
        # a real mover has LEFT its earlier position: the scan must show nothing there now. A wall (or tunnel edge) the nearest point
        # merely slid along is still there.
        if int(np.count_nonzero((awx - x0) ** 2 + (awy - y0) ** 2 < 0.15 ** 2)) >= 2:
            return
        ux, uy = rx - wx, ry - wy
        un = math.hypot(ux, uy)
        if un < 0.3:
            return
        # Both the nearest point AND the centroid of the points around it must come at us. A mover crossing the cone makes the
        # nearest point slide along its surface towards the rover (a false head-on); its centroid moves sideways (S3 2026-12-01).
        for qx, qy in ((wx - x0, wy - y0), (cx - cx0, cy - cy0)):
            q = math.hypot(qx, qy) / span
            if not 0.12 <= q <= 1.0 or (qx * ux + qy * uy) / (q * span * un) < 0.8:
                return                                              # not coming at us
        vx, vy = (cx - cx0) / span, (cy - cy0) / span
        ex, ey = (wx - rx) / un, (wy - ry) / un
        self.dyn_tracks.append(dict(x=wx + 0.25 * ex, y=wy + 0.25 * ey, vx=vx, vy=vy, r=0.25, t=now, n=10, ns=3, vok=True,
                                    ref=(wx, wy, now), syn=True))

    def _intruder(self, rx, ry, now):
        """True when a measured mover, at constant velocity, will pass within reach of the rover's CURRENT spot inside EVADE_T seconds
        (head-on along the lane, or a patrol sweeping over us). Waiting is wrong then: the rover must get out of the way."""
        reach = max(self.HALF_L, self.HALF_W) + self.dyn_pad + 0.25
        for tr in self.dyn_tracks:
            if not tr['vok'] or now - tr['t'] > 1.0:
                continue
            if tr['n'] < 10 and not tr.get('syn'):
                continue                         # a short-lived fragment (wall edge) is not a mover
            sp2 = tr['vx'] ** 2 + tr['vy'] ** 2
            if sp2 < 0.20 ** 2:
                continue                         # slower than a walking-pace mover: measurement noise on a wall fragment (~0.1 m/s)
            px, py = rx - tr['x'], ry - tr['y']                  # mover -> rover
            t = max(0.0, min(self.EVADE_T, (px * tr['vx'] + py * tr['vy']) / sp2))
            if t > 0.0 and math.hypot(px - tr['vx'] * t, py - tr['vy'] * t) < reach + tr['r']:
                self.evade_ghost = dict(x=tr['x'], y=tr['y'], vx=tr['vx'], vy=tr['vy'], r=tr['r'], t=tr['t'], syn=bool(tr.get('syn')))
                self.evade_last_t = now
                return True
        return False

    def _ghost_active(self, rx, ry, yaw, now):
        """True while the evade is latched: a measured intruder was seen within evade_hold_s and, predicted at constant velocity from
        its last measured state, it has not yet passed the rover (more than 1 m behind, or past closest approach and > 1 m away).
        A re-association to a fresh fragment (no velocity) must not end the evade mid-pass."""
        g = self.evade_ghost
        if g is None:
            return False
        if now - self.evade_last_t > self.evade_hold_s:
            self.evade_ghost = None
            return False
        lag = min(now - g['t'], 3.0)
        dx, dy = g['x'] + g['vx'] * lag - rx, g['y'] + g['vy'] * lag - ry
        bx = dx * math.cos(yaw) + dy * math.sin(yaw)
        if bx < -1.0 or (dx * g['vx'] + dy * g['vy'] > 0.0 and math.hypot(dx, dy) > 1.0):
            self.evade_ghost = None
            return False
        return True

    def _yield_hold(self, rx, ry, yaw, now):
        """Stop -> wait -> resume for moving obstacles. True = hold still this tick.
        GO -> YIELD: a moving obstacle is ahead of the nose, close, and we can still stop before it. A mover already beside the body
        (blind, past the nose) never triggers a stop: keep going out of its way.
        YIELD -> GO: nothing seen for 1.5 s, or every mover has a measured velocity (rover standing still) and is outside the
        corridor and either moving away from it or too far from it to arrive before we have crossed."""
        was_evading = self.evading
        self.evading = self._intruder(rx, ry, now) or self._ghost_active(rx, ry, yaw, now)
        if self.evading != was_evading:
            g = self.evade_ghost
            self.get_logger().info('evade: ' + (f'mover at ({g["x"]:.2f},{g["y"]:.2f}) v=({g["vx"]:.2f},{g["vy"]:.2f}) '
                                                f'{"closing probe" if g.get("syn") else "tracker"} -> get out of its way'
                                                if self.evading and g else 'ended'))
        if self.evading:
            if self.yield_state != 'GO':
                self.yield_state = 'GO'
            return False                                   # a mover is coming for the spot we stand on: waiting is the collision
        half_w = self.HALF_W + 0.15
        cross_v = max(self.max_v, 0.2)
        ahead = []
        for tr in self.dyn_tracks:
            bx, by, vbx, vby = self._track_base(tr, rx, ry, yaw)
            ahead.append((tr, bx, by, vbx, vby))
        if self.yield_state == 'GO':
            for tr, bx, by, vbx, vby in ahead:
                if tr['vok'] and math.hypot(tr['vx'], tr['vy']) < 0.10:
                    continue                                # measured stationary: not a mover
                gap = bx - tr['r'] - self.HALF_L
                if not tr['vok'] and (now < self.unmeasured_ok_after or self.tilted):
                    continue                                # an unmeasured track already failed to show any motion: wall edge, not a mover
                if tr['n'] >= 6 and now - tr['t'] < 0.6 and 0.0 < gap < 3.5 and abs(by) < 2.5:   # n>=6: wall edges give 1-3 sighting flickers
                    stop_d = self.meas_speed ** 2 / (2.0 * self.a_dec) + 0.25
                    if gap > stop_d or abs(by) < self.HALF_W + tr['r']:
                        self.yield_state, self.yield_t0 = 'YIELD', now
                        self.yield_seen_t = now
                        for t_ in self.dyn_tracks:
                            t_.pop('y0', None)             # displacement during this yield is measured from here
                        self.get_logger().info(f'yield: moving obstacle {gap:.2f} m ahead, stopping')
                        break
            if self.yield_state == 'GO':
                return False
        # YIELD
        fresh = [a for a in ahead if now - a[0]['t'] <= 1.5]
        if fresh:
            self.yield_seen_t = now
        elif now - self.yield_seen_t > 1.5:
            self.yield_state = 'GO'
            self.get_logger().info('yield: nothing seen for 1.5 s, resuming')
            return False
        else:
            return True                                    # track missing for a short time: keep holding
        if self.meas_speed > 0.1:
            return True                                    # still braking
        for tr, bx, by, vbx, vby in ahead:
            if now - tr['t'] > 1.5:
                continue                                   # a stale track does not hold us
            if tr['vok'] and math.hypot(tr['vx'], tr['vy']) < 0.10:
                continue                                   # measured stationary: a static object, nothing to wait for
            x0, y0, t0 = tr.setdefault('y0', (tr['x'], tr['y'], now))
            if now - t0 > self.YIELD_STILL_S and math.hypot(tr['x'] - x0, tr['y'] - y0) < self.YIELD_STILL_M:
                if not tr.get('still_logged'):
                    tr['still_logged'] = True
                    self.get_logger().info(f'yield: track at ({tr["x"]:.2f},{tr["y"]:.2f}) moved < {self.YIELD_STILL_M:.2f} m in '
                                           f'{now - t0:.1f} s: not a mover, ignored')
                continue                                  # 'velocity' from wall-fragment jitter: it has not moved (S9 2026-12-01: 24 s hold)
            if not tr['vok']:
                if now - self.yield_t0 < 5.0:
                    return True                            # not measured yet: give the stop 5 s to learn its velocity
                # it has visibly moved and sits in or near the corridor: a real mover the tracker could not measure (patrol across the
                # lane, S9 e00 2026-12-02: crossed after 5 s and was rammed). Keep holding, at most YIELD_UNMEASURED_MAX_S.
                moved = math.hypot(tr['x'] - x0, tr['y'] - y0) >= self.YIELD_STILL_M
                if moved and abs(by) - tr['r'] - half_w < 0.5 and now - self.yield_t0 < self.YIELD_UNMEASURED_MAX_S:
                    return True
                self.unmeasured_ok_after = now + 15.0      # still no velocity: it is not behaving like a mover, stop stopping for it
                self.get_logger().info('yield: no velocity after 5 s, treating it as static')
                continue
            edge = abs(by) - tr['r'] - half_w              # lateral distance from the corridor edge to the mover
            if edge <= 0.0:
                return True                                # inside the corridor: wait
            toward = -vby if by > 0 else vby               # speed towards the corridor centre line
            if toward > 0.02:
                t_enter = edge / toward
                t_cross = (max(bx, 0.0) + tr['r'] + self.HALF_L + 0.2) / cross_v
                if t_enter < t_cross + 1.0:
                    return True                            # it would arrive before we are across: keep waiting
        self.yield_state = 'GO'
        self.get_logger().info('yield: mover is clear of the corridor, crossing')
        return False

    def _dyn_clearance(self, x, y, th, rx, ry, yaw, now):
        """Clearance between the rollout footprint and the WHOLE stretch of path every moving obstacle will cover in the next
        DYN_ZONE_T seconds (constant velocity, padded). Time-independent on purpose: the rover must wait OUTSIDE the line the
        mover is about to sweep, not just avoid its position at each instant. -> (steps,) or None when nothing moves."""
        if not self.dyn_tracks:
            return None
        c, s = math.cos(yaw), math.sin(yaw)
        out = np.full(x.shape, 9.0)
        cc, ss = np.cos(th), np.sin(th)
        for tr in self.dyn_dyn_samples(now):
            wx, wy, rad = tr
            bx = (wx - rx) * c + (wy - ry) * s
            by = -(wx - rx) * s + (wy - ry) * c
            dx, dy = bx[None, :] - x[:, None], by[None, :] - y[:, None]
            lx, ly = dx * cc[:, None] + dy * ss[:, None], -dx * ss[:, None] + dy * cc[:, None]
            d = np.hypot(np.maximum(np.abs(lx) - self.HALF_L, 0.0), np.maximum(np.abs(ly) - self.HALF_W, 0.0)) - (rad + self.dyn_pad)
            out = np.minimum(out, d.min(axis=1))
        return out

    DYN_ZONE_T = 4.0

    EVADE_LOOK_T = 10.0

    def _extend_arc(self, v, x, y, th):
        """The rollout only spans the planning horizon (3 s), but a head-on mover 5 m away arrives later: continue the arc STRAIGHT at
        its final heading and speed up to EVADE_LOOK_T, so an arc counts as leaving the mover's path only if it really gets out of it."""
        n = int(round(self.EVADE_LOOK_T / self.dt)) - self.steps
        if n <= 0:
            return x, y, th
        k = np.arange(1, n + 1) * self.dt * max(v, 0.0)
        te = th[-1]
        return (np.concatenate([x, x[-1] + k * math.cos(te)]), np.concatenate([y, y[-1] + k * math.sin(te)]),
                np.concatenate([th, np.full(n, te)]))

    def _dyn_clearance_timed(self, x, y, th, rx, ry, yaw, now):
        """Like _dyn_clearance but TIME-INDEXED: rollout step i is compared with the mover where it will be at step i (constant
        velocity). Used only while evading: an arc that leaves the mover's path in time is admissible. -> (steps,) or None."""
        c, s = math.cos(yaw), math.sin(yaw)
        out = np.full(x.shape, 9.0)
        cc, ss = np.cos(th), np.sin(th)
        tt = self.dt * np.arange(1, x.shape[0] + 1)
        trs = list(self.dyn_tracks)
        if self.evade_ghost is not None and now - self.evade_last_t <= self.evade_hold_s:
            trs.append(dict(self.evade_ghost, vok=True))    # latched mover: constant velocity from its last measured state
        for tr in trs:
            if not tr['vok'] or math.hypot(tr['vx'], tr['vy']) < 0.10:
                continue
            t = tt + min(now - tr['t'], 3.0)
            wx, wy = tr['x'] + tr['vx'] * t, tr['y'] + tr['vy'] * t
            bx = (wx - rx) * c + (wy - ry) * s
            by = -(wx - rx) * s + (wy - ry) * c
            dx, dy = bx - x, by - y
            lx, ly = dx * cc + dy * ss, -dx * ss + dy * cc
            d = np.hypot(np.maximum(np.abs(lx) - self.HALF_L, 0.0), np.maximum(np.abs(ly) - self.HALF_W, 0.0)) - (tr['r'] + self.dyn_pad)
            out = np.minimum(out, d)
        return out

    def dyn_dyn_samples(self, now):
        """(world x samples, world y samples, radius) of the swept path of each track, from its last seen position."""
        res = []
        for tr in self.dyn_tracks:
            lag = now - tr['t']
            if not tr['vok'] or math.hypot(tr['vx'], tr['vy']) < 0.10:
                continue        # unmeasured: the yield stop measures it; measured-stationary: a static object (the LiDAR memory handles it)
            tt = np.arange(0.0, self.DYN_ZONE_T + 1e-9, 0.2) + min(lag, 3.0)
            res.append((tr['x'] + tr['vx'] * tt, tr['y'] + tr['vy'] * tt, tr['r']))
        return res

    def lane_cb(self, msg):
        self.lane_lat_err = float(msg.x)
        self.lane_hdg_err = float(msg.y)
        self.lane_conf = float(msg.z)
        self.lane_hist = (self.lane_hist + [(self.lane_lat_err, self.lane_hdg_err)])[-8:]

    # ------------------------------------------------------------------ memory
    def imu_cb(self, msg):
        q = msg.orientation
        if q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w > 0.5:
            pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
            self.gate_r = pitch_range_gate(pitch, self.lidar_h, self.pitch_gate_deg)
            self.pitch_hist = (self.pitch_hist + [pitch])[-100:]
            self.tilted = abs(pitch) > 0.05 or max(self.pitch_hist) - min(self.pitch_hist) > 0.03

    def scan_cb(self, msg):
        r = np.asarray(msg.ranges, dtype=float)
        ang = msg.angle_min + msg.angle_increment * np.arange(r.size)
        ok = np.isfinite(r) & (r > max(msg.range_min, 0.05)) & (r < min(msg.range_max, 5.0, self.gate_r))
        self.scan_pts = np.stack([r[ok] * np.cos(ang[ok]) + self.LIDAR_X, r[ok] * np.sin(ang[ok])], axis=1)

    def _update_memory(self, rx, ry, yaw, now):
        """World-frame memory of raw LiDAR points (30 s). The 160 deg LiDAR cannot see beside the body, so points
        are kept; a remembered point is dropped only when the LiDAR can see its location now and returns nothing
        near it (moving obstacles leave no ghosts). Points inside `traversable_zones` (ramps) are ignored."""
        c, s = math.cos(yaw), math.sin(yaw)
        P = self.scan_pts
        if P.shape[0]:
            wx = rx + c * P[:, 0] - s * P[:, 1]
            wy = ry + s * P[:, 0] + c * P[:, 1]
            keep = np.ones(wx.shape, dtype=bool)
            for z in self.zones:
                keep &= ~((wx >= z[0]) & (wx <= z[2]) & (wy >= z[1]) & (wy <= z[3]))
            wx, wy = wx[keep], wy[keep]
        else:
            wx = wy = np.zeros(0)
        # drop stale / contradicted points
        cell = self.CELL
        if self.mem:
            keys = list(self.mem.keys())
            arr = np.array([self.mem[k] for k in keys])
            lx = (arr[:, 0] - rx) * c + (arr[:, 1] - ry) * s - self.LIDAR_X
            ly = -(arr[:, 0] - rx) * s + (arr[:, 1] - ry) * c
            rng, brg = np.hypot(lx, ly), np.arctan2(ly, lx)
            visible = (rng > 0.4) & (rng < min(4.0, self.gate_r)) & (np.abs(brg) < math.radians(70))
            alive = (now - arr[:, 2]) <= self.mem_s
            if wx.size == 0:
                pass                       # an empty scan is no evidence that anything is gone (dropout): keep the memory, expire by age only
            elif visible.any():
                near = np.zeros(arr.shape[0], dtype=bool)
                for k in np.nonzero(visible)[0]:
                    near[k] = bool(np.any((wx - arr[k, 0]) ** 2 + (wy - arr[k, 1]) ** 2 < 0.15 ** 2))
                alive &= ~(visible & ~near)
            self.mem = {k: tuple(a) for k, a, ok_ in zip(keys, arr, alive) if ok_}
        for x_, y_ in zip(wx, wy):
            self.mem[(int(x_ // cell), int(y_ // cell))] = (float(x_), float(y_), now)
        if not self.mem:
            return np.zeros((0, 3))
        arr = np.array(list(self.mem.values()))
        dx, dy = arr[:, 0] - rx, arr[:, 1] - ry
        bx, by = dx * c + dy * s, -dx * s + dy * c
        sel = np.hypot(bx, by) < 3.5                       # rollouts reach ~2.3 m + footprint
        return np.stack([bx[sel], by[sel], np.full(sel.sum(), self.PT_R)], axis=1)

    # --------------------------------------------------------------- rollouts
    def _rollout(self, v, w):
        th = w * self.dt * np.arange(1, self.steps + 1)
        if abs(w) < 1e-3:
            x = v * self.dt * np.arange(1, self.steps + 1)
            y = np.zeros_like(x)
        else:
            x = v / w * np.sin(th)
            y = v / w * (1.0 - np.cos(th))
        return x, y, th

    def _clearance(self, x, y, th, obs):
        """Free distance between the footprint rectangle and each obstacle disc, per pose. -> (steps,)"""
        if obs.shape[0] == 0:
            return np.full(x.shape, 9.0)
        dx = obs[None, :, 0] - x[:, None]
        dy = obs[None, :, 1] - y[:, None]
        c, s = np.cos(th)[:, None], np.sin(th)[:, None]
        lx = dx * c + dy * s
        ly = -dx * s + dy * c
        ex = np.maximum(np.abs(lx) - self.HALF_L, 0.0)
        ey = np.maximum(np.abs(ly) - self.HALF_W, 0.0)
        d = np.hypot(ex, ey) - obs[None, :, 2]
        return d.min(axis=1)

    def _best_arc(self, goal_b, obs, heading_bias, pose=None, now=0.0):
        """Score all arcs. goal_b = goal in base_link frame. Returns (v, w, found)"""
        gdist0 = math.hypot(goal_b[0], goal_b[1])
        v_cap = min(self.max_v, max(self.approach_v_min, self.approach_gain * gdist0))
        if self.speed_limit > 0.0:
            v_cap = min(v_cap, self.speed_limit)
        if self.prev_v_t is not None:      # dynamic window: only speeds reachable with max_accel next cycle, so the scored arc is the one published
            dt_w = max(0.1, min(0.3, self.get_clock().now().nanoseconds * 1e-9 - self.prev_v_t))
            v_cap = min(v_cap, max(self.prev_v, 0.0) + self.a_acc * dt_w)
        cands = [(float(v), float(w)) for v in self.v_samples if v <= v_cap + 1e-6 for w in self.w_samples]
        if v_cap < self.v_samples[-1]:
            cands += [(float(v_cap), float(w)) for w in self.w_samples]
        evading = self.evading and pose is not None
        backing = pose is not None and now < self.backout_until
        if evading or backing:
            cands += [(self.rev_v, float(w)) for w in self.w_samples]
        # lane-centre cost only once nothing sits in front of the nose: while an obstacle is being dodged the rover must be free to
        # leave the lane (the cost then made it stop before the cone and stall into the detour); it pulls the rover back after the pass
        lane_cue = self.lane_cost_cue
        if lane_cue is not None and obs.shape[0] and np.any((obs[:, 0] > self.HALF_L) & (obs[:, 0] < self.HALF_L + 1.5) & (np.abs(obs[:, 1]) < self.HALF_W + 0.3)):
            lane_cue = None
        best, best_score = None, -1e9
        horizon_len = max(self.max_v * self.T, 0.3)
        for v, w in cands:
            x, y, th = self._rollout(v, w)
            clr = self._clearance(x, y, th, obs)
            dc = None
            if evading:
                xe_, ye_, te_ = self._extend_arc(v, x, y, th)
                dc = self._dyn_clearance_timed(xe_, ye_, te_, pose[0], pose[1], pose[2], now)
                if np.any(dc < self.margin + 0.30):
                    continue                      # evade: this arc still meets the mover (within EVADE_LOOK_T)
                clr = np.minimum(clr, dc[:self.steps])
            elif pose is not None:
                dc = self._dyn_clearance(x, y, th, pose[0], pose[1], pose[2], now)
                if dc is not None:
                    clr = np.minimum(clr, dc)
            if not evading and pose is not None and dc is not None and v > 0.0 and np.any(dc < self.margin):
                continue                          # yield: never drive into the predicted path of a moving obstacle
            bad = clr < self.margin
            if self.boundary is not None and pose is not None:
                bad = bad | (self._boundary_gap(x, y, th, pose) < self.boundary_margin)   # leaving / hugging the arena edge cuts the arc
            hit = np.nonzero(bad)[0]
            n_ok = len(clr) if hit.size == 0 else int(hit[0])
            if hit.size:
                travelled = v * self.dt * n_ok
                if v > 0.0 and travelled < v * v / (2.0 * self.a_dec) + 0.05:
                    continue                      # cannot stop in time
                if v == 0.0 and n_ok == 0:
                    continue                      # rotating in place would sweep into something
            if n_ok == 0:
                continue
            xe, ye, te = x[n_ok - 1], y[n_ok - 1], th[n_ok - 1]
            dist_end = math.hypot(goal_b[0] - xe, goal_b[1] - ye)
            progress = (gdist0 - dist_end) / min(horizon_len, max(gdist0, 0.3))
            bearing = math.atan2(goal_b[1] - ye, goal_b[0] - xe) + heading_bias
            herr = abs(math.atan2(math.sin(bearing - te), math.cos(bearing - te))) / math.pi
            min_clr = float(clr[:n_ok].min())
            score = (1.6 * progress - 1.1 * herr + 0.7 * min(min_clr, 0.8) / 0.8
                     + self.speed_score_w * v / self.max_v - 0.12 * abs(w - self.prev_w) / self.max_w
                     - self.speed_change_w * abs(v - self.prev_v) / self.max_v)
            if lane_cue is not None:
                cl_, ch_ = lane_end_cost(lane_cue[0], lane_cue[1], xe, ye, te)
                score -= self.lane_w * cl_ + self.lane_hw * ch_
            if hit.size:
                score -= 0.8                      # truncated arc: obstacle ahead
            if backing and v < 0.0:
                score += 1.5                      # stall back-out: reversing must beat a tiny in-place rotation
            if score > best_score:
                best, best_score = (v, w), score
        if best is not None:
            return best[0], best[1], True
        # nothing forward is admissible. If a mover is the reason, stop and WAIT for it to pass (competition rule: stop, wait, resume)
        if pose is not None and self.dyn_tracks:
            x, y, th = self._rollout(0.0, 0.0)
            dcs = self._dyn_clearance(x, y, th, pose[0], pose[1], pose[2], now)
            if dcs is None or dcs.min() >= self.margin * 0.5:
                return 0.0, 0.0, True
        # otherwise back out slowly
        if self.rev_cycles > 10:
            return 0.0, 0.0, False                 # reversed for 1 s already: let the stall escape take over
        for w in (0.0, 0.7, -0.7):
            x, y, th = self._rollout(self.rev_v, w)
            if self._clearance(x, y, th, obs).min() >= self.margin * 0.5:
                return self.rev_v, w, True
        return 0.0, 0.0, False

    @staticmethod
    def _to_base(gx, gy, rx, ry, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        return ((gx - rx) * c + (gy - ry) * s, -(gx - rx) * s + (gy - ry) * c)

    DETOUR_LEAN = 1.3            # rad the goal bearing is rotated while a detour is active
    DETOUR_HOLD_S = 14.0

    def _corridor_clear(self, goal_b, obs):
        """True when the footprint can drive straight at the goal (up to 2.5 m) without coming within the margin of anything."""
        b = math.atan2(goal_b[1], goal_b[0])
        st = np.arange(1, 26) * 0.1
        st = st[st <= max(0.1, math.hypot(goal_b[0], goal_b[1]))]
        clr = self._clearance(st * math.cos(b), st * math.sin(b), np.full(st.shape, b), obs)
        return bool(clr.min() >= self.margin)

    BOXED_IN_GAP = 0.30      # m: an obstacle this close to the nose (inside the footprint width) leaves no forward arc

    def _boxed_in(self, obs):
        """True when something touches or nearly touches the front of the footprint. A detour only leans the goal bearing and every
        forward arc is rejected there, so the rover has to back out first (escape waypoint + reverse). S3 head-on: a mover parked
        against the nose left the rover stuck in detour cycles for 140 s (2026-12-02)."""
        if not obs.shape[0]:
            return False
        return bool(np.any((obs[:, 0] > 0.0) & (obs[:, 0] < self.HALF_L + self.BOXED_IN_GAP) & (np.abs(obs[:, 1]) < self.HALF_W + 0.1)))

    def _detour_side(self, goal_b, obs):
        """Side (+1 left, -1 right) to pass the obstacle that blocks the goal line: the side with more free sweep, ties to the left."""
        best, best_n = 1.0, -1
        b0 = math.atan2(goal_b[1], goal_b[0])
        for side in (1.0, -1.0):
            ang = b0 + side * self.DETOUR_LEAN
            st = np.arange(1, 13) * 0.1
            clr = self._clearance(st * math.cos(ang), st * math.sin(ang), np.full(st.shape, ang), obs)
            n_ok = int(np.sum(np.cumprod(clr >= self.margin)))
            if n_ok > best_n:
                best, best_n = side, n_ok
        return best

    CREEP_V = 0.06

    def _final_creep(self, goal_b, obs):
        """Final approach: the rollout planner may pick v = 0 a few decimetres short of the goal. Offer a slow arc
        straight at the goal, checked against the same LiDAR memory (clearance and stop distance). -> (v, w)"""
        b = math.atan2(goal_b[1], goal_b[0])
        if abs(b) > 0.6:
            return 0.0, 0.0                        # facing away: the normal rotation handles it
        v = self.CREEP_V
        for w in (max(-0.5, min(0.5, 1.5 * b)), 0.0):
            x, y, th = self._rollout(v, w)
            clr = self._clearance(x, y, th, obs)
            hit = np.nonzero(clr < self.margin)[0]
            if hit.size and v * self.dt * int(hit[0]) < v * v / (2.0 * self.a_dec) + 0.05:
                continue
            return v, w
        return 0.0, 0.0

    def _creep_progress(self, dist_goal, now):
        """True while the final creep is active and closes the distance by > 1 cm per second."""
        if self.creep_ref is None or self.creep_t < now - 0.5:
            return False
        dt = now - self.creep_ref[1]
        ok = dt > 0.5 and (self.creep_ref[0] - dist_goal) > 0.01 * dt
        if dt >= 2.0:
            self.creep_ref = (dist_goal, now)      # sliding window: old progress must not excuse a new stall
        return ok

    def _nearest(self, obs):
        if obs.shape[0] == 0:
            return 9.0
        return float(self._clearance(np.zeros(1), np.zeros(1), np.zeros(1), obs).min())

    def _lane_consistent(self):
        """The camera lane estimate is a soft cue. Accept it only when the last few samples agree with each other
        (a detector that flickers between frames reports confidence but carries no information)."""
        if len(self.lane_hist) < 5:
            return False
        a = np.array(self.lane_hist)
        return bool(a[:, 0].std() < 0.08 and a[:, 1].std() < 0.12)

    # ----------------------------------------------------------------- control
    def plan_step(self):
        if self.paused:
            return
        if self.current_pose is None or self.target_waypoint is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        rx = self.current_pose.pose.position.x
        ry = self.current_pose.pose.position.y
        q = self.current_pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        # pose jump (test teleport): world-frame state belongs to the old place. The pose is stored on every tick that reads it.
        if self.prev_pose_t is not None and math.hypot(rx - self.prev_pose_t[0], ry - self.prev_pose_t[1]) > self.pose_jump_m:
            self.mem = {}
            self.dyn_tracks = []
            self.dyn_pending = None
            self.cl_hist = []
            self.escape_goal = None
            self.detour = None
            self.backout_until = 0.0
            self.progress_ref = None
            self.yield_state = 'GO'
            self.yield_seen_t = 0.0
            self.evade_ghost = None
            self.evade_last_t = -1e9
            self.unmeasured_ok_after = 0.0
            self.meas_speed = 0.0
            self.get_logger().info(f'Pose jump > {self.pose_jump_m:.2f} m: planner memory and tracks cleared.')
        elif self.prev_pose_t is not None and 0.02 < now - self.prev_pose_t[2] < 0.5:
            inst = math.hypot(rx - self.prev_pose_t[0], ry - self.prev_pose_t[1]) / (now - self.prev_pose_t[2])
            self.meas_speed += 0.4 * (inst - self.meas_speed)
        self.prev_pose_t = (rx, ry, now)

        gx = self.target_waypoint.pose.position.x
        gy = self.target_waypoint.pose.position.y
        dist_goal = math.hypot(gx - rx, gy - ry)
        hd_active = self.heading is not None and math.hypot(gx - self.heading[0], gy - self.heading[1]) < 0.3
        if hd_active and dist_goal < self.goal_tol:
            self.arrived = (gx, gy)
        arrived = (hd_active and self.arrived is not None and math.hypot(gx - self.arrived[0], gy - self.arrived[1]) < 0.2
                   and dist_goal < max(self.goal_tol, 0.30))
        if hd_active and (dist_goal < self.goal_tol or arrived):
            err = math.atan2(math.sin(self.heading[2] - yaw), math.cos(self.heading[2] - yaw))
            if abs(err) > math.radians(6.0):                  # close to the waypoint: turn on the spot to the requested heading
                w = math.copysign(max(0.25, min(0.8, 1.5 * abs(err))), err)
                x, y, th = self._rollout(0.0, w)
                if self._clearance(x, y, th, self._update_memory(rx, ry, yaw, now)).min() >= self.margin * 0.5:
                    cmd = Twist()
                    cmd.angular.z = float(max(-self.max_w, min(self.max_w, w / self.yaw_gain)))
                    self.cmd_pub.publish(cmd)
                    self.prev_w = 0.0
                    self.prev_v = 0.0
                    self.last_cmd = (0.0, cmd.angular.z)
                    return
        if dist_goal < self.goal_tol:
            self.cmd_pub.publish(Twist())
            self.prev_w = 0.0
            self.prev_v = 0.0
            self.last_cmd = (0.0, 0.0)
            return

        obs = self._update_memory(rx, ry, yaw, now)
        self._update_dyn(rx, ry, yaw, now)
        self._closing_probe(rx, ry, yaw, now)

        if self.last_yaw is not None and 0.05 < now - self.last_yaw[1] < 0.3:
            w_meas = math.atan2(math.sin(yaw - self.last_yaw[0]), math.cos(yaw - self.last_yaw[0])) / (now - self.last_yaw[1])
            if abs(self.last_cmd[1]) > 0.15 and self.last_cmd[0] > 0.05:
                ratio = max(0.3, min(1.5, w_meas / self.last_cmd[1]))
                self.yaw_gain += 0.05 * (ratio - self.yaw_gain)
        self.last_yaw = (yaw, now)

        if self.yield_state != 'GO':
            self.progress_ref = (dist_goal, now, gx, gy)      # waiting for a mover is not a stall
        # stall detector -> escape waypoint (local minima, report 4.4)
        # Progress is measured against the goal that was current when the reference was taken: a goal that keeps
        # moving (a carrot fed every tick in small steps) is a new goal, not a stall, even though no single step
        # exceeds the 0.20 m jump that wp_cb checks for.
        if (self.progress_ref is None or dist_goal < self.progress_ref[0] - 0.15
                or math.hypot(gx - self.progress_ref[2], gy - self.progress_ref[3]) > 0.20):
            self.progress_ref = (dist_goal, now, gx, gy)
        elif self.detour is not None:
            self.progress_ref = (dist_goal, now, gx, gy)      # a detour is the stall response: it ends by itself (goal line clear or timeout)
        elif now - self.progress_ref[1] > 6.0 and self._creep_progress(dist_goal, now):
            self.progress_ref = (dist_goal, now, gx, gy)      # final creep is closing the last centimetres: not a stall
        elif (now - self.progress_ref[1] > 6.0 and dist_goal > 0.8 and not self._boxed_in(obs)
              and not self._corridor_clear(self._to_base(gx, gy, rx, ry, yaw), obs)):
            gb0 = self._to_base(gx, gy, rx, ry, yaw)
            side = self._detour_side(gb0, obs)
            self.detour = (side, now + self.DETOUR_HOLD_S)
            self.progress_ref = (dist_goal, now, gx, gy)
            self.get_logger().info(f'No progress for 6 s with the goal line blocked: detour to the {"left" if side > 0 else "right"}.')
        elif now - self.progress_ref[1] > 6.0:
            # try the freer side first (fewer remembered obstacles within 2 m on that side), not a coin flip:
            # a random side made runs unrepeatable and sometimes turned the rover into the blockage
            near = obs[(np.abs(obs[:, 0]) < 2.0) & (np.abs(obs[:, 1]) < 2.0)] if obs.shape[0] else obs
            n_left = int(np.sum(near[:, 1] > 0.0)) if near.shape[0] else 0
            sign = -1.0 if n_left > near.shape[0] - n_left else 1.0
            base = math.atan2(gy - ry, gx - rx)
            ang = base
            for k in range(6):                      # alternate sides; accept the first candidate whose straight path is clear
                ang = base + sign * math.radians(random.uniform(60.0, 100.0))
                rel = ang - yaw
                st = np.arange(1, 16) * 0.1
                clr = self._clearance(st * math.cos(rel), st * math.sin(rel), np.full(st.shape, rel), obs)
                if float(clr.min()) >= self.margin and self._escape_in_bounds(rx, ry, ang):
                    break
                sign = -sign
            else:
                self.get_logger().info('Escape waypoint: no clear candidate in 6 tries, using the last one.')
                if not self._escape_in_bounds(rx, ry, ang):
                    ang = None                      # never aim outside the arena boundary: back out only
            if ang is not None:
                self.escape_goal = (rx + 1.5 * math.cos(ang), ry + 1.5 * math.sin(ang), now + 3.5)
            self.backout_until = now + 3.0
            self.progress_ref = (dist_goal, now, gx, gy)
            self.get_logger().info(f'No progress for 6 s: escape waypoint at {math.degrees(ang):.0f} deg.' if ang is not None
                                   else 'No progress for 6 s: no escape direction stays inside the boundary, backing out.')
        tx, ty = gx, gy
        if self.escape_goal is not None:
            if now < self.escape_goal[2]:
                tx, ty = self.escape_goal[0], self.escape_goal[1]
            else:
                self.escape_goal = None

        c, s = math.cos(yaw), math.sin(yaw)
        goal_b = (( tx - rx) * c + (ty - ry) * s, -(tx - rx) * s + (ty - ry) * c)

        # camera lane-keeping: shift the goal towards the lane centre (soft; obstacles still veto arcs)
        shift = 0.0
        dt = 0.1 if self.last_plan_t is None else max(0.0, min(0.5, now - self.last_plan_t))
        self.last_plan_t = now
        use = False
        if (self.get_parameter('lane_enabled').value and self.lane_conf >= 0.5 and self.escape_goal is None and self._lane_consistent()
                and abs(self.lane_lat_err) <= self.get_parameter('lane_max_abs_lat').value):
            h = self.lane_hdg_err
            gbear = math.atan2(goal_b[1], goal_b[0])
            use = abs(math.atan2(math.sin(gbear + h), math.cos(gbear + h))) < self.get_parameter('lane_goal_cone').value
        self.lane_cost_cue = (self.lane_lat_err, self.lane_hdg_err) if use else None
        lim = self.get_parameter('lane_max_shift').value
        ki = self.get_parameter('lane_ki').value
        if use:
            wgt = max(0.0, min(1.0, (self.lane_conf - 0.45) / 0.15))
            self.lane_int += wgt * self.lane_lat_err * dt
            if ki > 0.0:
                self.lane_int = max(-lim / ki, min(lim / ki, self.lane_int))      # anti-windup
            shift = wgt * max(-lim, min(lim, -self.get_parameter('lane_gain').value * self.lane_lat_err - ki * self.lane_int))
        else:
            # no usable lane cue (lost, escape leg, sharp turn): no sideways shift. The old code kept steering by the
            # integral for ~15 s with no lane data, which pulled escape legs and turns off course.
            self.lane_int *= math.exp(-dt / 2.0)
            shift = 0.0
        # a sideways correction only makes sense for a goal well AHEAD: next to a near goal it would just turn the rover on the spot
        shift *= max(0.0, min(1.0, (goal_b[0] - 0.5) / 1.0))
        self.lane_shift += 0.3 * (shift - self.lane_shift)
        if abs(self.lane_shift) > 1e-3:
            h = self.lane_hdg_err
            goal_b = (goal_b[0] + self.lane_shift * math.sin(h), goal_b[1] + self.lane_shift * math.cos(h))   # lane left normal in base_link

        if self._yield_hold(rx, ry, yaw, now):
            self.rev_cycles = 0
            self.prev_w = 0.0
            self.prev_v = 0.0
            self.last_cmd = (0.0, 0.0)
            self.cmd_pub.publish(Twist())
            return
        bias = 0.0
        if self.detour is not None:
            if now > self.detour[1] or self._corridor_clear(goal_b, obs):
                self.get_logger().info('Detour ended.')
                self.detour = None
            elif obs.shape[0] and np.any((obs[:, 0] > 0.2) & (obs[:, 0] < self.HALF_L + 1.2) & (np.abs(obs[:, 1]) < self.HALF_W + 0.15)):
                bias = self.detour[0] * self.DETOUR_LEAN      # something still sits in front of the nose: keep leaning past it
        v, w, ok = self._best_arc(goal_b, obs, bias, (rx, ry, yaw), now)
        if v < 0.02 and self.goal_tol < dist_goal < 0.6 and self.escape_goal is None:
            cv, cw = self._final_creep(goal_b, obs)
            if cv > 0.0:
                v, w, ok = cv, cw, True
                self.creep_t = now
                if self.creep_ref is None:
                    self.creep_ref = (dist_goal, now)
        if self.creep_t < now - 0.5:
            self.creep_ref = None
        self.rev_cycles = self.rev_cycles + 1 if v < 0.0 else 0
        blk = ''
        if v < 0.02 and obs.shape[0]:
            front = obs[(obs[:, 0] > 0.0) & (obs[:, 0] < self.HALF_L + 2.0) & (np.abs(obs[:, 1]) < self.HALF_W + 0.15)]
            if front.shape[0]:
                p = front[np.argmin(front[:, 0])]
                blk = f' block=({p[0]:.2f},{p[1]:.2f}) n_front={front.shape[0]}'      # nearest point in the straight-ahead strip (base frame)
        self.get_logger().info(
            f'plan: goal_b=({goal_b[0]:.2f},{goal_b[1]:.2f}) n_obs={len(obs)} dyn={len(self.dyn_tracks)} nearest={self._nearest(obs):.2f} -> v={v:.2f} w={w:.2f} ok={ok} yaw_gain={self.yaw_gain:.2f} lane_shift={self.lane_shift:.2f}{blk}',
            throttle_duration_sec=3.0)
        if self.dyn_tracks:
            self.get_logger().info('DYN ' + ' | '.join(f"({t['x']:.2f},{t['y']:.2f}) v=({t['vx']:.2f},{t['vy']:.2f}) n={t['n']} vok={t['vok']} age={now - t['t']:.1f}" for t in self.dyn_tracks)
                                   + f' rover=({rx:.2f},{ry:.2f}) cmd=({v:.2f},{w:.2f})', throttle_duration_sec=0.5)
        cmd = Twist()
        t_now = self.get_clock().now().nanoseconds * 1e-9
        if v > self.prev_v and v > 0.0 and self.prev_v_t is not None:   # safety net for paths that bypass _best_arc; keep the arc curvature
            v_r = min(v, max(self.prev_v, 0.0) + self.a_acc * max(0.1, min(0.3, t_now - self.prev_v_t)))
            w = w * v_r / v
            v = v_r
        self.prev_v, self.prev_v_t = float(v), t_now
        cmd.linear.x = float(v)
        w_out = w / self.yaw_gain if v >= 0.0 else w
        cmd.angular.z = float(max(-self.max_w, min(self.max_w, w_out)))
        self.prev_w = float(max(-self.max_w, min(self.max_w, w)))
        self.last_cmd = (cmd.linear.x, cmd.angular.z)
        self.cmd_pub.publish(cmd)


# kept so older imports keep working
LocalPlannerAPFNode = LocalPlannerNode


def main(args=None):
    rclpy.init(args=args)
    node = LocalPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
