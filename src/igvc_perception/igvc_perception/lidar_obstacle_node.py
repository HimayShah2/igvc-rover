import math
import numpy as np
import rclpy
from igvc_description.geometry import geo, lidar_self_mask
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import SetParametersResult
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Bool
from sensor_msgs.msg import LaserScan
from igvc_msgs.msg import Obstacle, ObstacleList, ArmFeedback


class LidarObstacleNode(Node):
    """
    Converts 2D LiDAR ranges into discrete clustered obstacles.
    1. Filter out invalid/inf/nan, out-of-range readings, and readings outside configurable scan angle sector.
    2. Convert polar (r, theta) -> Cartesian (x, y) in base_link / lidar_link.
    3. Cluster adjacent points with Euclidean distance < gap_threshold (parameter, default 0.25 m).
    4. Compute centroid and bounding radius for each cluster.
    5. Publish igvc_msgs/ObstacleList at 10 Hz.
    """

    def __init__(self):
        super().__init__('lidar_obstacle_node')

        self.declare_parameter('gap_threshold', 0.25)   # meters
        self.declare_parameter('min_cluster_points', 2)
        self.declare_parameter('max_range', 8.0)        # meters
        self.declare_parameter('min_range', 0.12)       # meters (tighter: catch close obstacles)
        self.declare_parameter('scan_fov_deg', 200.0)   # Field of view (30° - 360°); = rover_params.yaml (owner 2026-12-24)
        self.declare_parameter('min_angle_deg', -180.0) # Lower angle limit (degrees)
        self.declare_parameter('max_angle_deg', 180.0)  # Upper angle limit (degrees)
        # Rover geometry for the self-hit mask. Default = robot_geometry.yaml (same numbers as before); read once at start.
        self.declare_parameter('footprint_length', geo('footprint_length', 0.98))
        self.declare_parameter('footprint_width', geo('footprint_width', 0.71))
        self.declare_parameter('lidar_x', geo('lidar_x', 0.28))
        self.declare_parameter('lidar_self_margin', geo('lidar_self_margin', 0.03))
        self.fp_len = float(self.get_parameter('footprint_length').value)
        self.fp_wid = float(self.get_parameter('footprint_width').value)
        self.lidar_x = float(self.get_parameter('lidar_x').value)
        self.self_margin = float(self.get_parameter('lidar_self_margin').value)

        self.gap_th = float(self.get_parameter('gap_threshold').value)
        # Payload station (2026-12-23): pedestals 0.30 m apart merge at gap 0.25 m. While /planner_pause is True (the grasp drives the rover)
        # the smaller station_gap_threshold splits them. <= 0 = off (the normal gap_threshold everywhere).
        self.station_gap_th = float(self.declare_parameter('station_gap_threshold', 0.12).value)
        self.paused = False
        self.min_pts = int(self.get_parameter('min_cluster_points').value)
        self.max_r = float(self.get_parameter('max_range').value)
        self.min_r = float(self.get_parameter('min_range').value)
        self.scan_fov_deg = float(self.get_parameter('scan_fov_deg').value)

        # Convert angles to radians
        self._update_angle_bounds(
            self.scan_fov_deg,
            float(self.get_parameter('min_angle_deg').value),
            float(self.get_parameter('max_angle_deg').value)
        )

        self.add_on_set_parameters_callback(self.parameters_callback)

        self.arm_joints = [0.0, 1.48, -0.20, 0.0]

        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.arm_sub = self.create_subscription(
            ArmFeedback, '/arm_feedback', self.arm_callback, 10)
        self.obs_pub = self.create_publisher(ObstacleList, '/obstacle_list', 10)
        self.pause_sub = self.create_subscription(Bool, '/planner_pause', self._pause_cb, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        self.get_logger().info(
            f'LidarObstacleNode initialized (FoV: {self.scan_fov_deg}°, '
            f'range: [{self.min_r:.2f}, {self.max_r:.2f}]m, gap: {self.gap_th:.2f}m).'
        )

    def _update_angle_bounds(self, fov_deg: float, min_deg: float, max_deg: float):
        if fov_deg < 359.0:
            half = fov_deg / 2.0
            self.min_angle = math.radians(-half)
            self.max_angle = math.radians(half)
        else:
            self.min_angle = math.radians(min_deg)
            self.max_angle = math.radians(max_deg)

    def _pause_cb(self, msg: Bool):
        self.paused = bool(msg.data)

    def cluster_gap(self):
        """Cluster gap in use: station_gap_threshold while the grasp holds /planner_pause, else gap_threshold."""
        return station_gap(self.gap_th, self.station_gap_th, self.paused)

    def parameters_callback(self, params):
        fov = self.scan_fov_deg
        min_d = math.degrees(self.min_angle)
        max_d = math.degrees(self.max_angle)

        for param in params:
            if param.name == 'gap_threshold':
                self.gap_th = float(param.value)
            elif param.name == 'station_gap_threshold':
                self.station_gap_th = float(param.value)
            elif param.name == 'min_cluster_points':
                self.min_pts = int(param.value)
            elif param.name == 'max_range':
                self.max_r = float(param.value)
            elif param.name == 'min_range':
                self.min_r = float(param.value)
            elif param.name == 'scan_fov_deg':
                fov = float(param.value)
                self.scan_fov_deg = fov
            elif param.name == 'min_angle_deg':
                min_d = float(param.value)
            elif param.name == 'max_angle_deg':
                max_d = float(param.value)

        self._update_angle_bounds(fov, min_d, max_d)
        self.get_logger().info(
            f'Updated LiDAR parameters: FoV={fov}°, angles=[{self.min_angle:.2f}, {self.max_angle:.2f}] rad'
        )
        return SetParametersResult(successful=True)

    def arm_callback(self, msg: ArmFeedback):
        if len(msg.joint_positions) >= 4:
            self.arm_joints = list(msg.joint_positions)

    def _is_self_or_arm_occlusion(self, r: float, norm_angle: float, x: float, y: float) -> bool:
        """
        Compensate for front-mounted LiDAR self-occlusion:
        1. Filter points inside the rover's own chassis footprint.
        2. When the arm/gripper is lowered or extended (shoulder pitch < 1.15 rad) and
           cannot move up out of the scan plane, filter out returns from the arm/gripper
           inside its azimuth shadow so it does not create phantom obstacles.
        """
        # The rover itself (wheels, rocker/bogie rods, chassis): any return inside the footprint (robot_geometry.yaml)
        if lidar_self_mask(x, y, self.self_margin, self.fp_len, self.fp_wid, self.lidar_x):
            return True

        # Arm / gripper occlusion sector ONLY when arm is tilted forward into scan plane
        # When shoulder_pitch ~ 0.0 (vertical stowed), arm rises behind/above lidar at r < 0.05m
        shoulder_pitch = self.arm_joints[1]
        if 0.15 < shoulder_pitch < 1.15 and r < 0.48:
            waist_yaw = self.arm_joints[0]
            ang_diff = abs(math.atan2(math.sin(norm_angle - waist_yaw), math.cos(norm_angle - waist_yaw)))
            if ang_diff < 0.45:
                return True

        return False

    def scan_callback(self, msg: LaserScan):
        pts = []
        angle = msg.angle_min
        ranges = list(msg.ranges)
        if not hasattr(self, '_min_int'):
            self._min_int = float(self.declare_parameter('scan_min_intensity', 0.0).value)   # 0 = off (field 2026-12-19: ground graze)
        if self._min_int > 0.0 and len(msg.intensities) == len(ranges):
            ranges = [r if i >= self._min_int else float('inf') for r, i in zip(ranges, msg.intensities)]

        for r in ranges:
            # Normalize angle to [-pi, pi]
            norm_angle = math.atan2(math.sin(angle), math.cos(angle))

            # Sector filter
            if self.min_angle <= self.max_angle:
                in_sector = (self.min_angle <= norm_angle <= self.max_angle)
            else:
                in_sector = (norm_angle >= self.min_angle or norm_angle <= self.max_angle)

            if in_sector and self.min_r < r < min(self.max_r, msg.range_max) and not math.isnan(r) and not math.isinf(r):
                x = r * math.cos(angle)
                y = r * math.sin(angle)
                if not self._is_self_or_arm_occlusion(r, norm_angle, x, y):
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
            span = math.hypot(x - curr[0][0], y - curr[0][1])
            if dist < self.cluster_gap() and span < 0.45:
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


def station_gap(gap_th, station_gap_th, paused):
    return station_gap_th if (paused and station_gap_th > 0.0) else gap_th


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
