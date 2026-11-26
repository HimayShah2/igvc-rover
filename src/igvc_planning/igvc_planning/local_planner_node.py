import math
import random
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped, Vector3
from igvc_msgs.msg import ObstacleList
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data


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
    HALF_L = 0.477
    HALF_W = 0.3665
    LIDAR_X = 0.425          # lidar_link offset ahead of base_link

    def __init__(self):
        super().__init__('local_planner_node')
        self.declare_parameter('max_v', 0.6)               # m/s (60 RPM x r 0.10 m = 0.628 m/s ceiling)
        self.declare_parameter('max_w', 1.4)               # rad/s
        self.declare_parameter('goal_tolerance', 0.15)     # m
        self.declare_parameter('horizon_s', 3.0)
        self.declare_parameter('safety_margin', 0.07)      # m of free space kept around the footprint
        self.declare_parameter('max_decel', 0.8)           # m/s^2 used for the stoppability check
        self.declare_parameter('obstacle_memory_s', 30.0)
        # A 2D LiDAR cannot tell a climbable ramp from a wall. Rectangles [xmin, ymin, xmax, ymax, ...] (world frame)
        # where LiDAR returns are NOT treated as obstacles. Empty by default: nothing about the field layout is assumed.
        # The mission/state-machine layer (or a test) declares a climbable structure here; all-zero = no zone.
        self.declare_parameter('traversable_zones', [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('lane_topic', '/lane_offset')  # camera lane cue; the colour-agnostic estimator publishes /lane_offset_v2
        self.declare_parameter('lane_enabled', False)      # camera lane bias is OFF until the lane estimator passes s1b (see docs/UPDATES.md)

        self.max_v = self.get_parameter('max_v').value
        self.max_w = self.get_parameter('max_w').value
        self.goal_tol = self.get_parameter('goal_tolerance').value
        self.T = self.get_parameter('horizon_s').value
        self.margin = self.get_parameter('safety_margin').value
        self.a_dec = self.get_parameter('max_decel').value
        self.mem_s = self.get_parameter('obstacle_memory_s').value
        z = list(self.get_parameter('traversable_zones').value)
        self.zones = [tuple(z[i:i + 4]) for i in range(0, len(z) - 3, 4) if any(abs(v) > 1e-9 for v in z[i:i + 4])]
        self.rev_cycles = 0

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

        self.prev_w = 0.0
        self.progress_ref = None           # (distance, time)
        self.escape_goal = None            # (x, y, expiry_time)

        self.create_subscription(PoseStamped, '/pose', self.pose_cb, 10)
        self.create_subscription(PoseStamped, '/target_waypoint', self.wp_cb, 10)
        self.create_subscription(ObstacleList, '/obstacle_list', self.obs_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(Vector3, self.get_parameter('lane_topic').value, self.lane_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.create_timer(0.1, self.plan_step)   # 10 Hz
        self.get_logger().info('LocalPlannerNode (rollout planner with obstacle memory) running at 10 Hz.')

    # ---------------------------------------------------------------- callbacks
    def pose_cb(self, msg):
        self.current_pose = msg

    def wp_cb(self, msg):
        if self.target_waypoint is None or math.hypot(
            msg.pose.position.x - self.target_waypoint.pose.position.x,
            msg.pose.position.y - self.target_waypoint.pose.position.y,
        ) > 0.20:
            self.progress_ref = None
            self.escape_goal = None
        self.target_waypoint = msg

    def obs_cb(self, msg):
        self.obstacles = msg.obstacles

    def lane_cb(self, msg):
        self.lane_lat_err = float(msg.x)
        self.lane_hdg_err = float(msg.y)
        self.lane_conf = float(msg.z)
        self.lane_hist = (self.lane_hist + [(self.lane_lat_err, self.lane_hdg_err)])[-8:]

    # ------------------------------------------------------------------ memory
    def scan_cb(self, msg):
        r = np.asarray(msg.ranges, dtype=float)
        ang = msg.angle_min + msg.angle_increment * np.arange(r.size)
        ok = np.isfinite(r) & (r > max(msg.range_min, 0.05)) & (r < min(msg.range_max, 5.0))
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
            visible = (rng > 0.4) & (rng < 4.0) & (np.abs(brg) < math.radians(70))
            alive = (now - arr[:, 2]) <= self.mem_s
            if visible.any() and wx.size:
                near = np.zeros(arr.shape[0], dtype=bool)
                for k in np.nonzero(visible)[0]:
                    near[k] = bool(np.any((wx - arr[k, 0]) ** 2 + (wy - arr[k, 1]) ** 2 < 0.15 ** 2))
                alive &= ~(visible & ~near)
            elif visible.any():
                alive &= ~visible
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

    def _best_arc(self, goal_b, obs, heading_bias):
        """Score all arcs. goal_b = goal in base_link frame. Returns (v, w, found)"""
        gdist0 = math.hypot(goal_b[0], goal_b[1])
        v_cap = min(self.max_v, max(0.12, 0.9 * gdist0))
        cands = [(float(v), float(w)) for v in self.v_samples if v <= v_cap + 1e-6 for w in self.w_samples]
        if v_cap < self.v_samples[-1]:
            cands += [(float(v_cap), float(w)) for w in self.w_samples]
        best, best_score = None, -1e9
        horizon_len = max(self.max_v * self.T, 0.3)
        for v, w in cands:
            x, y, th = self._rollout(v, w)
            clr = self._clearance(x, y, th, obs)
            hit = np.nonzero(clr < self.margin)[0]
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
                     + 0.15 * v / self.max_v - 0.12 * abs(w - self.prev_w) / self.max_w)
            if hit.size:
                score -= 0.8                      # truncated arc: obstacle ahead
            if score > best_score:
                best, best_score = (v, w), score
        if best is not None:
            return best[0], best[1], True
        # nothing forward is admissible: back out slowly
        if self.rev_cycles > 10:
            return 0.0, 0.0, False                 # reversed for 1 s already: let the stall escape take over
        for w in (0.0, 0.7, -0.7):
            x, y, th = self._rollout(self.rev_v, w)
            if self._clearance(x, y, th, obs).min() >= self.margin * 0.5:
                return self.rev_v, w, True
        return 0.0, 0.0, False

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
        if self.current_pose is None or self.target_waypoint is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        rx = self.current_pose.pose.position.x
        ry = self.current_pose.pose.position.y
        q = self.current_pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        gx = self.target_waypoint.pose.position.x
        gy = self.target_waypoint.pose.position.y
        dist_goal = math.hypot(gx - rx, gy - ry)
        if dist_goal < self.goal_tol:
            self.cmd_pub.publish(Twist())
            self.prev_w = 0.0
            return

        obs = self._update_memory(rx, ry, yaw, now)

        # stall detector -> escape waypoint (local minima, report 4.4)
        if self.progress_ref is None or dist_goal < self.progress_ref[0] - 0.15:
            self.progress_ref = (dist_goal, now)
        elif now - self.progress_ref[1] > 6.0:
            sign = random.choice((-1.0, 1.0))
            ang = math.atan2(gy - ry, gx - rx) + sign * math.radians(random.uniform(60.0, 100.0))
            self.escape_goal = (rx + 1.5 * math.cos(ang), ry + 1.5 * math.sin(ang), now + 3.5)
            self.progress_ref = (dist_goal, now)
            self.get_logger().info(f'No progress for 6 s: escape waypoint at {math.degrees(ang):.0f} deg.')
        tx, ty = gx, gy
        if self.escape_goal is not None:
            if now < self.escape_goal[2]:
                tx, ty = self.escape_goal[0], self.escape_goal[1]
            else:
                self.escape_goal = None

        c, s = math.cos(yaw), math.sin(yaw)
        goal_b = (( tx - rx) * c + (ty - ry) * s, -(tx - rx) * s + (ty - ry) * c)

        # gentle camera lane-keeping as a heading bias, only when the way is open
        bias = 0.0
        if self.get_parameter('lane_enabled').value and self.lane_conf >= 0.5 and self.escape_goal is None and self._lane_consistent():
            gain = 1.0 if self.lane_conf >= 0.9 else 0.65
            bias = gain * max(-0.35, min(0.35, -0.5 * self.lane_lat_err - 0.3 * self.lane_hdg_err))

        v, w, ok = self._best_arc(goal_b, obs, bias)
        self.rev_cycles = self.rev_cycles + 1 if v < 0.0 else 0
        self.get_logger().info(
            f'plan: goal_b=({goal_b[0]:.2f},{goal_b[1]:.2f}) n_obs={len(obs)} nearest={self._nearest(obs):.2f} -> v={v:.2f} w={w:.2f} ok={ok}',
            throttle_duration_sec=3.0)
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(max(-self.max_w, min(self.max_w, w)))
        self.prev_w = cmd.angular.z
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
