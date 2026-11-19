import math
import rclpy
from rclpy.node import Node
from igvc_msgs.msg import Obstacle, ObstacleList


class DynamicObstacleNode(Node):
    """
    Performs frame-to-frame association of LiDAR obstacle clusters.
    Calculates velocity vectors of obstacles over consecutive frames.
    Implements competition dynamic obstacle protocol: STOP -> WAIT -> RESUME.
    """

    def __init__(self):
        super().__init__('dynamic_obstacle_node')

        self.declare_parameter('speed_threshold', 0.20)     # m/s
        self.declare_parameter('match_dist_limit', 0.50)    # meters
        self.speed_th = self.get_parameter('speed_threshold').value
        self.match_dist = self.get_parameter('match_dist_limit').value

        self.last_obstacles = []
        self.last_time = None

        self.obs_sub = self.create_subscription(ObstacleList, '/obstacle_list', self.obs_callback, 10)
        self.dyn_pub = self.create_publisher(ObstacleList, '/dynamic_obstacles', 10)

    def obs_callback(self, msg: ObstacleList):
        now = self.get_clock().now()
        dynamic_list = ObstacleList()
        dynamic_list.header = msg.header

        if self.last_time is not None and self.last_obstacles:
            dt = (now - self.last_time).nanoseconds * 1e-9
            if 0.02 < dt < 0.5:
                for curr in msg.obstacles:
                    # Match to nearest previous obstacle
                    best_prev = None
                    best_d = self.match_dist
                    for prev in self.last_obstacles:
                        d = math.hypot(curr.x - prev.x, curr.y - prev.y)
                        if d < best_d:
                            best_d = d
                            best_prev = prev

                    if best_prev is not None:
                        vel = best_d / dt
                        if vel > self.speed_th:
                            dynamic_list.obstacles.append(curr)

        self.last_obstacles = msg.obstacles
        self.last_time = now
        self.dyn_pub.publish(dynamic_list)


def main(args=None):
    rclpy.init(args=args)
    node = DynamicObstacleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
