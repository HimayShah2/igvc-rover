import math
import random
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from igvc_msgs.msg import ObstacleList


class LocalPlannerAPFNode(Node):
    """
    Artificial Potential Field (APF) Motion Planner:
    - Attractive force pulls toward active /target_waypoint
    - Repulsive force pushes away from /obstacle_list clusters
    - Local minima escape: heading perturbation if net force drops to zero before target reached
    - Publishes smooth /cmd_vel (v, omega) to low-level motor controller
    """

    def __init__(self):
        super().__init__('local_planner_node')

        self.declare_parameter('k_att', 1.0)
        self.declare_parameter('k_rep', 2.5)
        self.declare_parameter('d_rep_influence', 1.5)  # meters
        self.declare_parameter('max_v', 1.0)            # m/s
        self.declare_parameter('max_w', 1.2)            # rad/s
        self.declare_parameter('goal_tolerance', 0.25)  # meters

        self.k_att = self.get_parameter('k_att').value
        self.k_rep = self.get_parameter('k_rep').value
        self.d_0 = self.get_parameter('d_rep_influence').value
        self.max_v = self.get_parameter('max_v').value
        self.max_w = self.get_parameter('max_w').value
        self.goal_tol = self.get_parameter('goal_tolerance').value

        self.current_pose = None
        self.target_waypoint = None
        self.obstacles = []

        self.perturbation_timer = 0
        self.perturb_yaw_bias = 0.0

        self.pose_sub = self.create_subscription(PoseStamped, '/pose', self.pose_cb, 10)
        self.wp_sub = self.create_subscription(PoseStamped, '/target_waypoint', self.wp_cb, 10)
        self.obs_sub = self.create_subscription(ObstacleList, '/obstacle_list', self.obs_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.timer = self.create_timer(0.05, self.plan_step)  # 20 Hz

        self.get_logger().info('LocalPlannerAPFNode running at 20 Hz.')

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

        # Extract rover yaw
        q = self.current_pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        rover_yaw = math.atan2(siny_cosp, cosy_cosp)

        gx = self.target_waypoint.pose.position.x
        gy = self.target_waypoint.pose.position.y

        dist_to_goal = math.hypot(gx - rx, gy - ry)
        if dist_to_goal < self.goal_tol:
            # Reached goal
            stop = Twist()
            self.cmd_pub.publish(stop)
            return

        # 1. Attractive force
        f_att_x = self.k_att * (gx - rx)
        f_att_y = self.k_att * (gy - ry)

        # 2. Repulsive force (obstacles in base_link, rotate to odom frame)
        f_rep_x = 0.0
        f_rep_y = 0.0

        for ob in self.obstacles:
            # Transform obstacle from base_link to world frame
            ox = rx + ob.x * math.cos(rover_yaw) - ob.y * math.sin(rover_yaw)
            oy = ry + ob.x * math.sin(rover_yaw) + ob.y * math.cos(rover_yaw)
            d = math.hypot(rx - ox, ry - oy)

            effective_d = max(0.05, d - ob.radius)
            if effective_d < self.d_0:
                rep_mag = self.k_rep * (1.0 / effective_d - 1.0 / self.d_0) / (effective_d * effective_d)
                dx = (rx - ox) / effective_d
                dy = (ry - oy) / effective_d
                f_rep_x += rep_mag * dx
                f_rep_y += rep_mag * dy

        # 3. Net force
        f_net_x = f_att_x + f_rep_x
        f_net_y = f_att_y + f_rep_y
        f_net_mag = math.hypot(f_net_x, f_net_y)

        # Local minima mitigation
        if f_net_mag < 0.1 and dist_to_goal > self.goal_tol:
            if self.perturbation_timer <= 0:
                self.perturb_yaw_bias = random.choice([-0.8, 0.8])
                self.perturbation_timer = 20  # ~1 second at 20 Hz
        if self.perturbation_timer > 0:
            self.perturbation_timer -= 1
            desired_yaw = rover_yaw + self.perturb_yaw_bias
        else:
            desired_yaw = math.atan2(f_net_y, f_net_x)

        # Yaw error
        yaw_err = math.atan2(math.sin(desired_yaw - rover_yaw), math.cos(desired_yaw - rover_yaw))

        # Command calculation
        cmd = Twist()
        if abs(yaw_err) > 0.8:
            # Turn in place if heading error is large
            cmd.linear.x = 0.0
            cmd.angular.z = max(-self.max_w, min(self.max_w, 2.0 * yaw_err))
        else:
            cmd.linear.x = max(0.0, min(self.max_v, 0.6 * f_net_mag * math.cos(yaw_err)))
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
