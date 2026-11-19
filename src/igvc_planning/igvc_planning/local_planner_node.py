import math
import random
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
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
        self.declare_parameter('goal_tolerance', 0.20)     # meters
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

        # Local minima escape state
        self.perturbation_timer = 0
        self.perturb_yaw_bias = 0.0

        self.pose_sub = self.create_subscription(PoseStamped, '/pose', self.pose_cb, 10)
        self.wp_sub = self.create_subscription(PoseStamped, '/target_waypoint', self.wp_cb, 10)
        self.obs_sub = self.create_subscription(ObstacleList, '/obstacle_list', self.obs_cb, 10)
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

        # 1. Attractive force: F_att = k_att * (p_goal - p_rover)
        f_att_x = self.k_att * (gx - rx)
        f_att_y = self.k_att * (gy - ry)

        # 2. Repulsive force (sum over obstacles within d0)
        f_rep_x = 0.0
        f_rep_y = 0.0

        for ob in self.obstacles:
            # Transform obstacle from base_link to world frame
            ox = rx + ob.x * math.cos(rover_yaw) - ob.y * math.sin(rover_yaw)
            oy = ry + ob.x * math.sin(rover_yaw) + ob.y * math.cos(rover_yaw)
            d = math.hypot(rx - ox, ry - oy)

            # Subtract bounding radius of cluster
            effective_d = max(0.05, d - ob.radius)
            if effective_d < self.d_0:
                # F_rep = k_rep * (1/d - 1/d0) * (1/d^2) * u_hat
                rep_mag = self.k_rep * (1.0 / effective_d - 1.0 / self.d_0) / (effective_d * effective_d)
                # Direction pointing AWAY from obstacle towards rover
                dx = (rx - ox) / effective_d
                dy = (ry - oy) / effective_d
                f_rep_x += rep_mag * dx
                f_rep_y += rep_mag * dy

        # 3. Total Force
        f_net_x = f_att_x + f_rep_x
        f_net_y = f_att_y + f_rep_y
        f_net_mag = math.hypot(f_net_x, f_net_y)

        # 4. Local Minima Mitigation (Section 4.4)
        # If ||F_total|| < epsilon while ||p_goal - p_rover|| > tol,
        # inject randomized orthogonal perturbation angle in [+/-30 deg, +/-60 deg] for 1.5s (30 cycles)
        if f_net_mag < 0.12 and dist_to_goal > self.goal_tol:
            if self.perturbation_timer <= 0:
                sign = random.choice([-1.0, 1.0])
                angle_deg = random.uniform(30.0, 60.0)
                self.perturb_yaw_bias = sign * math.radians(angle_deg)
                self.perturbation_timer = 30  # 1.5 seconds at 20 Hz
                self.get_logger().info(
                    f'Local minimum trapped! Injecting {math.degrees(self.perturb_yaw_bias):.1f}° escape bias for 1.5s.'
                )

        if self.perturbation_timer > 0:
            self.perturbation_timer -= 1
            desired_yaw = rover_yaw + self.perturb_yaw_bias
        else:
            desired_yaw = math.atan2(f_net_y, f_net_x)

        # 5. Heading Error & Proportional Velocity Command (Section 7.3)
        yaw_err = math.atan2(math.sin(desired_yaw - rover_yaw), math.cos(desired_yaw - rover_yaw))

        cmd = Twist()
        if abs(yaw_err) > 0.8:
            # Heading error too large: turn in place to align first
            cmd.linear.x = 0.0
            cmd.angular.z = max(-self.max_w, min(self.max_w, 2.2 * yaw_err))
        else:
            # Smooth proportional forward velocity modulated by alignment
            forward_speed = min(self.max_v, 0.5 * f_net_mag) * max(0.0, math.cos(yaw_err))
            cmd.linear.x = float(forward_speed)
            cmd.angular.z = max(-self.max_w, min(self.max_w, 1.8 * yaw_err))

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
