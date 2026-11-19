import math
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from igvc_msgs.msg import Obstacle, ObstacleList


class LidarObstacleNode(Node):
    """
    Converts 2D LiDAR ranges into discrete clustered obstacles.
    1. Filter out invalid/inf/nan and out-of-range readings.
    2. Convert polar (r, theta) -> Cartesian (x, y) in base_link / lidar_link.
    3. Cluster adjacent points with Euclidean distance < cluster_gap_threshold.
    4. Compute centroid and bounding radius for each cluster.
    5. Publish igvc_msgs/ObstacleList at 10 Hz.
    """

    def __init__(self):
        super().__init__('lidar_obstacle_node')

        self.declare_parameter('gap_threshold', 0.25)   # meters
        self.declare_parameter('min_cluster_points', 3)
        self.declare_parameter('max_range', 8.0)        # meters
        self.declare_parameter('min_range', 0.15)       # meters

        self.gap_th = self.get_parameter('gap_threshold').value
        self.min_pts = self.get_parameter('min_cluster_points').value
        self.max_r = self.get_parameter('max_range').value
        self.min_r = self.get_parameter('min_range').value

        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.obs_pub = self.create_publisher(ObstacleList, '/obstacle_list', 10)

        self.get_logger().info('LidarObstacleNode initialized.')

    def scan_callback(self, msg: LaserScan):
        pts = []
        angle = msg.angle_min

        for r in msg.ranges:
            if self.min_r < r < min(self.max_r, msg.range_max) and not math.isnan(r) and not math.isinf(r):
                x = r * math.cos(angle)
                y = r * math.sin(angle)
                pts.append((x, y))
            angle += msg.angle_increment

        if not pts:
            empty_list = ObstacleList()
            empty_list.header = msg.header
            self.obs_pub.publish(empty_list)
            return

        # Simple contiguous angle clustering
        clusters = []
        curr = [pts[0]]

        for i in range(1, len(pts)):
            prev_x, prev_y = pts[i - 1]
            x, y = pts[i]
            dist = math.hypot(x - prev_x, y - prev_y)
            if dist < self.gap_th:
                curr.append((x, y))
            else:
                if len(curr) >= self.min_pts:
                    clusters.append(curr)
                curr = [(x, y)]

        if len(curr) >= self.min_pts:
            clusters.append(curr)

        obs_list = ObstacleList()
        obs_list.header = msg.header

        for c in clusters:
            xs = [p[0] for p in c]
            ys = [p[1] for p in c]
            cx = sum(xs) / len(c)
            cy = sum(ys) / len(c)
            radius = max(math.hypot(p[0] - cx, p[1] - cy) for p in c) + 0.05

            ob = Obstacle()
            ob.x = float(cx)
            ob.y = float(cy)
            ob.radius = float(radius)
            obs_list.obstacles.append(ob)

        self.obs_pub.publish(obs_list)


def main(args=None):
    rclpy.init(args=args)
    node = LidarObstacleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
