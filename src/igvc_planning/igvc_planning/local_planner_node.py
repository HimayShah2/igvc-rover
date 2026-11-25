import math
import random
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped, Vector3
from igvc_msgs.msg import ObstacleList


class LocalPlannerAPFNode(Node):
    """
    Artificial Potential Field (APF) Motion Planner (Report Section 4.4):
    Total force: F_total = F_att + F_rep

    - Attractive Force:
      F_att = k_att * (p_goal - p_rover)

    - Repulsive Force:
      For each obstacle cluster j within d0 influence radius:
      F_rep,j = k_rep * (1/d_j - 1/d_0) * (1 / d_j^2) * u_hat(rover -> obstacle, j)

    - Local Minima Mitigation (Section 4.4):
      If ||F_total|| < epsilon while ||p_goal - p_rover|| > tolerance,
      inject randomized orthogonal perturbation angle delta_theta in [+/-30 deg, +/-60 deg]
      persisted for 1.5 seconds (30 cycles at 20 Hz).

    - Speed & Steering Law (Section 7.3):
      Proportional heading tracking converting net force vector to smooth (v, omega).
    """

    def __init__(self):
        super().__init__('local_planner_node')

        self.declare_parameter('k_att', 1.2)
        self.declare_parameter('k_rep', 2.8)
        self.declare_parameter('d_rep_influence', 1.8)     # d0 in meters
        self.declare_parameter('max_v', 0.8)               # m/s (safe speed limit for RPi 5)
        self.declare_parameter('max_w', 1.4)               # rad/s
        self.declare_parameter('goal_tolerance', 0.15)     # meters
        self.declare_parameter('track_width', 0.58)        # W in meters

        self.k_att = self.get_parameter('k_att').value
        self.k_rep = self.get_parameter('k_rep').value
        self.d_0 = self.get_parameter('d_rep_influence').value
        self.max_v = self.get_parameter('max_v').value
        self.max_w = self.get_parameter('max_w').value
        self.goal_tol = self.get_parameter('goal_tolerance').value
        self.W = self.get_parameter('track_width').value

        self.current_pose = None
        self.target_waypoint = None
        self.obstacles = []

        # Vision lane/boundary keeping state (/lane_offset)
        self.lane_lat_err = 0.0
        self.lane_hdg_err = 0.0
        self.lane_conf = 0.0

        # Local minima escape & progress stall state
        self.perturbation_timer = 0
        self.perturb_yaw_bias = 0.0
        self.last_progress_dist = None
        self.stall_counter = 0
        self.escape_sign = 1.0

        self.pose_sub = self.create_subscription(PoseStamped, '/pose', self.pose_cb, 10)
        self.wp_sub = self.create_subscription(PoseStamped, '/target_waypoint', self.wp_cb, 10)
        self.obs_sub = self.create_subscription(ObstacleList, '/obstacle_list', self.obs_cb, 10)
        self.lane_sub = self.create_subscription(Vector3, '/lane_offset', self.lane_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # 20 Hz control loop
        self.timer = self.create_timer(0.05, self.plan_step)

        self.get_logger().info('LocalPlannerAPFNode running at 20 Hz with Section 4.4 local-minima mitigation.')

    def pose_cb(self, msg: PoseStamped):
        self.current_pose = msg

    def wp_cb(self, msg: PoseStamped):
        self.target_waypoint = msg

    def obs_cb(self, msg: ObstacleList):
        self.obstacles = msg.obstacles

    def lane_cb(self, msg: Vector3):
        self.lane_lat_err = float(msg.x)
        self.lane_hdg_err = float(msg.y)
        self.lane_conf = float(msg.z)

    def plan_step(self):
        if self.current_pose is None or self.target_waypoint is None:
            return

        rx = self.current_pose.pose.position.x
        ry = self.current_pose.pose.position.y

        # Extract yaw from quaternion
        q = self.current_pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        rover_yaw = math.atan2(siny_cosp, cosy_cosp)

        gx = self.target_waypoint.pose.position.x
        gy = self.target_waypoint.pose.position.y

        dist_to_goal = math.hypot(gx - rx, gy - ry)
        if dist_to_goal < self.goal_tol:
            # Reached goal tolerance
            self.cmd_pub.publish(Twist())
            return

        # 1. Attractive vector in world & base_link frame
        dx_goal = gx - rx
        dy_goal = gy - ry
        cos_y = math.cos(rover_yaw)
        sin_y = math.sin(rover_yaw)
        goal_world_yaw = math.atan2(dy_goal, dx_goal)
        goal_yaw_err = math.atan2(math.sin(goal_world_yaw - rover_yaw), math.cos(goal_world_yaw - rover_yaw))

        # 2. Check forward corridor clearance along candidate headings relative to goal_yaw_err
        # Rover half-width = 0.36m (ob.radius from LidarObstacleNode already includes +0.05m safety pad)
        corridor_half_w = 0.36
        lookahead = min(2.0, max(0.7, dist_to_goal - 0.15))

        def is_heading_clear(rel_yaw_rad: float) -> bool:
            ca = math.cos(rel_yaw_rad)
            sa = math.sin(rel_yaw_rad)
            for ob in self.obstacles:
                # Rotate obstacle into candidate heading frame
                px = ob.x * ca + ob.y * sa
                py = -ob.x * sa + ob.y * ca
                # LidarObstacleNode adds +0.05m pad to ob.radius; use true surface span
                eff_r = max(0.05, ob.radius - 0.05)
                if 0.0 < px < lookahead + eff_r:
                    if abs(py) < (corridor_half_w + eff_r):
                        return False
            return True

        # Search outward from goal_yaw_err for the nearest clear corridor heading
        chosen_rel_yaw = goal_yaw_err
        found_clear = False
        if abs(goal_yaw_err) <= 1.4:
            if is_heading_clear(goal_yaw_err):
                chosen_rel_yaw = goal_yaw_err
                found_clear = True
            else:
                for deg in range(6, 135, 6):
                    rad = math.radians(deg)
                    # Alternate +rad and -rad, biasing slightly toward goal side
                    cands = [goal_yaw_err + rad, goal_yaw_err - rad] if goal_yaw_err >= 0 else [goal_yaw_err - rad, goal_yaw_err + rad]
                    for cand in cands:
                        cand_wrapped = math.atan2(math.sin(cand), math.cos(cand))
                        if abs(cand_wrapped) <= 2.2 and is_heading_clear(cand_wrapped):
                            chosen_rel_yaw = cand_wrapped
                            found_clear = True
                            break
                    if found_clear:
                        break

        # 3. APF Lateral Centering Repulsion (keeps rover centered in tunnels, bridges, and bays)
        f_rep_local_y = 0.0
        min_fwd_surf_d = 999.0
        rover_radius = 0.32
        for ob in self.obstacles:
            d = math.hypot(ob.x, ob.y)
            d_surf = max(0.04, d - ob.radius - rover_radius)
            if ob.x > 0.0 and abs(ob.y) < 0.65:
                min_fwd_surf_d = min(min_fwd_surf_d, d_surf)
            if d_surf < 0.70 and ob.x > -0.15:
                rep_mag = 0.6 * (1.0 / d_surf - 1.0 / 0.70)
                rep_mag = min(rep_mag, 2.5)
                uy = -ob.y / max(1e-4, d)
                f_rep_local_y += rep_mag * uy

        # 4. Progress stall & Local Minima Mitigation (Section 4.4)
        if self.last_progress_dist is None or dist_to_goal < self.last_progress_dist - 0.08:
            self.last_progress_dist = dist_to_goal
            self.stall_counter = 0
        else:
            self.stall_counter += 1

        if self.stall_counter >= 35 and dist_to_goal > self.goal_tol:
            if self.perturbation_timer <= 0:
                sign = 1.0 if f_rep_local_y >= 0.0 else -1.0
                angle_deg = random.uniform(45.0, 65.0)
                self.perturb_yaw_bias = math.atan2(
                    math.sin(goal_world_yaw + sign * math.radians(angle_deg)),
                    math.cos(goal_world_yaw + sign * math.radians(angle_deg))
                )
                self.perturbation_timer = 25  # 1.25s escape drive in world-frame escape heading
                self.stall_counter = 0
                self.get_logger().info(
                    f'Local minimum trapped! Injecting escape heading {math.degrees(self.perturb_yaw_bias):.1f}°.'
                )

        if self.perturbation_timer > 0:
            self.perturbation_timer -= 1
            yaw_err = math.atan2(math.sin(self.perturb_yaw_bias - rover_yaw), math.cos(self.perturb_yaw_bias - rover_yaw))
        else:
            # Combine clear-corridor steering with APF lateral centering & vision boundary keeping
            lane_steer = 0.0
            if self.lane_conf >= 0.9 and chosen_rel_yaw == goal_yaw_err and min_fwd_surf_d > 0.85:
                # Both left & right boundaries tracked cleanly: keep rover centered inside carpet/two-tape path
                lane_steer = max(-0.40, min(0.40, -0.55 * self.lane_lat_err - 0.35 * self.lane_hdg_err))
            yaw_err = chosen_rel_yaw + max(-0.35, min(0.35, 0.25 * f_rep_local_y)) + lane_steer
            yaw_err = math.atan2(math.sin(yaw_err), math.cos(yaw_err))

        # 5. Heading Error & Proportional Velocity Command (Section 7.3)
        cmd = Twist()
        if abs(yaw_err) > 0.85:
            # Large heading error: turn in place first
            cmd.linear.x = 0.0
            cmd.angular.z = max(-self.max_w, min(self.max_w, 2.5 * yaw_err))
        else:
            prox_scale = min(1.0, max(0.55, min_fwd_surf_d / 0.65)) if min_fwd_surf_d < 0.65 else 1.0
            dist_scale = min(1.0, max(0.55, dist_to_goal / 0.6))
            forward_speed = self.max_v * prox_scale * dist_scale * max(0.20, math.cos(yaw_err))
            cmd.linear.x = float(forward_speed)
            cmd.angular.z = max(-self.max_w, min(self.max_w, 2.2 * yaw_err))

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = LocalPlannerAPFNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
