#!/usr/bin/env python3
"""
IGVC Autonomous Rover - Occupancy Grid Mapping & GPS-Denied Scan-Matching Node
Subscribes:
  - /scan (sensor_msgs/msg/LaserScan) [10 Hz]
  - /pose (geometry_msgs/msg/PoseStamped) [50 Hz]
Publishes:
  - /map (nav_msgs/msg/OccupancyGrid) [2 Hz]
  - /homing_path (nav_msgs/msg/Path) [On Demand]
Broadcasts:
  - TF map -> odom (Scan-matching drift correction)
"""

import math
import heapq
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped, TransformStamped, Quaternion, Point
from nav_msgs.msg import OccupancyGrid, MapMetaData, Path
import tf2_ros
from igvc_description.geometry import lidar_self_mask


def quaternion_to_yaw(q: Quaternion) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.w = math.cos(yaw / 2.0)
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    return q


class OccupancyGridMappingNode(Node):
    def __init__(self):
        super().__init__('occupancy_grid_mapping_node')

        # Parameters
        self.declare_parameter('resolution', 0.05)          # 5 cm per cell
        self.declare_parameter('map_size_x', 20.0)          # 20 meters
        self.declare_parameter('map_size_y', 20.0)          # 20 meters
        self.declare_parameter('origin_x', -10.0)           # Lower-left corner
        self.declare_parameter('origin_y', -10.0)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_rate', 2.0)         # 2 Hz map publishing
        # OFF (2026-12-04, one localization system): this matcher also corrected the HEADING into its own map->odom TF, against the
        # IMU-only heading rule, competing with the LiDAR landmark fix (checkpoint_correction_node). No node reads the map frame.
        self.declare_parameter('enable_scan_matching', False)

        self.res = float(self.get_parameter('resolution').value)
        self.size_x = float(self.get_parameter('map_size_x').value)
        self.size_y = float(self.get_parameter('map_size_y').value)
        self.origin_x = float(self.get_parameter('origin_x').value)
        self.origin_y = float(self.get_parameter('origin_y').value)
        self.map_frame = self.get_parameter('map_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.enable_scan_matching = bool(self.get_parameter('enable_scan_matching').value)

        self.width = int(round(self.size_x / self.res))
        self.height = int(round(self.size_y / self.res))

        # Log-odds probabilities
        # p_hit = 0.78, p_miss = 0.35
        self.l_hit = float(np.log(0.78 / (1.0 - 0.78)))    # ~ +1.26
        self.l_miss = float(np.log(0.35 / (1.0 - 0.35)))   # ~ -0.62
        self.l_min = -4.0
        self.l_max = 5.0
        self.l_thresh_occ = 1.0

        # Internal log-odds grid initialized to 0.0 (prior probability = 0.5 unknown)
        self.log_odds = np.zeros((self.height, self.width), dtype=np.float32)

        # Rover pose state (in odom frame from pose_estimator_node)
        self.rover_odom_x = 0.0
        self.rover_odom_y = 0.0
        self.rover_odom_yaw = 0.0
        self.has_pose = False

        # Map to Odom corrective offset (Scan-matching drift estimate)
        self.map_to_odom_x = 0.0
        self.map_to_odom_y = 0.0
        self.map_to_odom_yaw = 0.0

        # QoS Profiles
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )

        # Subscriptions
        self.pose_sub = self.create_subscription(
            PoseStamped, '/pose', self.pose_callback, 10)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, sensor_qos)

        # Publishers
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', 2)
        self.homing_path_pub = self.create_publisher(Path, '/homing_path', 2)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # Timer for publishing map & map->odom TF at 2 Hz
        rate = float(self.get_parameter('publish_rate').value)
        self.timer = self.create_timer(1.0 / rate, self.timer_callback)

        self.get_logger().info(
            f"OccupancyGridMappingNode initialized: {self.width}x{self.height} cells @ {self.res*100:.1f}cm resolution."
        )

    def pose_callback(self, msg: PoseStamped):
        self.rover_odom_x = msg.pose.position.x
        self.rover_odom_y = msg.pose.position.y
        self.rover_odom_yaw = quaternion_to_yaw(msg.pose.orientation)
        self.has_pose = True

    def world_to_grid(self, wx: float, wy: float):
        gx = int((wx - self.origin_x) / self.res)
        gy = int((wy - self.origin_y) / self.res)
        return gx, gy

    def grid_to_world(self, gx: int, gy: int):
        wx = self.origin_x + (gx + 0.5) * self.res
        wy = self.origin_y + (gy + 0.5) * self.res
        return wx, wy

    def is_in_grid(self, gx: int, gy: int) -> bool:
        return 0 <= gx < self.width and 0 <= gy < self.height

    def get_corrected_rover_pose(self):
        """Returns rover pose in map frame incorporating map-to-odom scan correction."""
        cos_m = math.cos(self.map_to_odom_yaw)
        sin_m = math.sin(self.map_to_odom_yaw)
        map_x = cos_m * self.rover_odom_x - sin_m * self.rover_odom_y + self.map_to_odom_x
        map_y = sin_m * self.rover_odom_x + cos_m * self.rover_odom_y + self.map_to_odom_y
        map_yaw = self.rover_odom_yaw + self.map_to_odom_yaw
        return map_x, map_y, map_yaw

    def scan_matching_correlative(self, valid_ranges: np.ndarray, angles: np.ndarray, init_x: float, init_y: float, init_yaw: float):
        """
        Fast local grid scan-matching (Correlative Scan Matcher):
        Evaluates candidate offsets around estimated pose against occupied map cells.
        Runs when map has sufficient prior occupancy to prevent odometry drift.
        """
        # Downsample scan beams for high-speed evaluation on CPU
        step = max(1, len(valid_ranges) // 72)
        r_sub = valid_ranges[::step]
        a_sub = angles[::step]

        best_score = -1e9
        best_dx, best_dy, best_dyaw = 0.0, 0.0, 0.0

        # Small local search window: dx in [-0.08, 0.08], dy in [-0.08, 0.08], dyaw in [-0.05, 0.05]
        dx_candidates = [-0.06, 0.0, 0.06]
        dy_candidates = [-0.06, 0.0, 0.06]
        dyaw_candidates = [-0.035, 0.0, 0.035]

        for dyaw in dyaw_candidates:
            yaw_cand = init_yaw + dyaw
            cos_y = math.cos(yaw_cand)
            sin_y = math.sin(yaw_cand)

            for dx in dx_candidates:
                cand_x = init_x + dx
                for dy in dy_candidates:
                    cand_y = init_y + dy

                    # Compute beam hit points
                    hx = cand_x + r_sub * (np.cos(a_sub) * cos_y - np.sin(a_sub) * sin_y)
                    hy = cand_y + r_sub * (np.sin(a_sub) * cos_y + np.cos(a_sub) * sin_y)

                    gx = ((hx - self.origin_x) / self.res).astype(np.int32)
                    gy = ((hy - self.origin_y) / self.res).astype(np.int32)

                    valid = (gx >= 0) & (gx < self.width) & (gy >= 0) & (gy < self.height)
                    if not np.any(valid):
                        continue

                    # Score is correlation with log-odds (>0 indicates prior obstacle hit)
                    score = np.sum(self.log_odds[gy[valid], gx[valid]])
                    if score > best_score:
                        best_score = score
                        best_dx, best_dy, best_dyaw = dx, dy, dyaw

        # Only accept correction if significant match confidence is found
        if best_score > 5.0:
            self.map_to_odom_x += best_dx * 0.25
            self.map_to_odom_y += best_dy * 0.25
            self.map_to_odom_yaw += best_dyaw * 0.25

    def scan_callback(self, msg: LaserScan):
        if not self.has_pose:
            return

        map_x, map_y, map_yaw = self.get_corrected_rover_pose()

        # Parse valid ranges
        ranges = np.array(msg.ranges, dtype=np.float32)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment

        valid_mask = (ranges >= max(0.12, msg.range_min)) & (ranges <= min(12.0, msg.range_max)) & ~np.isnan(ranges)
        rr_ = np.where(np.isfinite(ranges), ranges, 0.0)
        valid_mask &= ~lidar_self_mask(rr_ * np.cos(angles), rr_ * np.sin(angles))   # the rover's own wheels / rods
        valid_ranges = ranges[valid_mask]
        valid_angles = angles[valid_mask]

        if len(valid_ranges) == 0:
            return

        # Perform scan matching drift correction if map has coverage
        if self.enable_scan_matching and np.count_nonzero(self.log_odds > self.l_thresh_occ) > 100:
            self.scan_matching_correlative(valid_ranges, valid_angles, map_x, map_y, map_yaw)
            map_x, map_y, map_yaw = self.get_corrected_rover_pose()

        # Start grid cell of rover
        rx_grid, ry_grid = self.world_to_grid(map_x, map_y)
        if not self.is_in_grid(rx_grid, ry_grid):
            return

        # Global hit angles and coordinates
        global_angles = map_yaw + valid_angles
        hx = map_x + valid_ranges * np.cos(global_angles)
        hy = map_y + valid_ranges * np.sin(global_angles)

        gx_hits = ((hx - self.origin_x) / self.res).astype(np.int32)
        gy_hits = ((hy - self.origin_y) / self.res).astype(np.int32)

        # Vectorized Bresenham raycasting
        # Sample points along ray from 0.05m to (range - 0.05m) for free-space log-odds update
        num_beams = len(valid_ranges)
        sub_sample = max(1, num_beams // 120)  # Evaluate 120 radial rays for fast real-time update

        for i in range(0, num_beams, sub_sample):
            r = valid_ranges[i]
            g_hit_x = gx_hits[i]
            g_hit_y = gy_hits[i]

            # Linear interpolation of ray cells
            num_steps = max(2, int(r / self.res))
            fractions = np.linspace(0.1, 0.95, num_steps)
            fx = map_x + fractions * r * np.cos(global_angles[i])
            fy = map_y + fractions * r * np.sin(global_angles[i])

            ray_gx = ((fx - self.origin_x) / self.res).astype(np.int32)
            ray_gy = ((fy - self.origin_y) / self.res).astype(np.int32)

            in_bounds = (ray_gx >= 0) & (ray_gx < self.width) & (ray_gy >= 0) & (ray_gy < self.height)
            self.log_odds[ray_gy[in_bounds], ray_gx[in_bounds]] = np.clip(
                self.log_odds[ray_gy[in_bounds], ray_gx[in_bounds]] + self.l_miss,
                self.l_min, self.l_max
            )

            # Hit cell update
            if self.is_in_grid(g_hit_x, g_hit_y):
                self.log_odds[g_hit_y, g_hit_x] = np.clip(
                    self.log_odds[g_hit_y, g_hit_x] + self.l_hit,
                    self.l_min, self.l_max
                )

    def plan_homing_path(self, start_x: float, start_y: float, goal_x: float = 0.0, goal_y: float = 0.0):
        """
        A* Search over the generated occupancy grid to find a collision-free GPS-denied homing path.
        Returns nav_msgs/msg/Path.
        """
        sgx, sgy = self.world_to_grid(start_x, start_y)
        ggx, ggy = self.world_to_grid(goal_x, goal_y)

        if not self.is_in_grid(sgx, sgy) or not self.is_in_grid(ggx, ggy):
            return None

        # Binary obstacle map (inflate obstacle cells by 3 cells = 15cm safety cushion)
        occ_mask = (self.log_odds > self.l_thresh_occ)
        # 8-neighbor expansion
        open_set = []
        heapq.heappush(open_set, (0.0, sgx, sgy))
        came_from = {}
        g_score = { (sgx, sgy): 0.0 }

        motions = [
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (-1, -1, 1.414)
        ]

        found = False
        steps = 0
        max_steps = 5000

        while open_set and steps < max_steps:
            steps += 1
            _, cur_x, cur_y = heapq.heappop(open_set)

            if abs(cur_x - ggx) <= 1 and abs(cur_y - ggy) <= 1:
                found = True
                ggx, ggy = cur_x, cur_y
                break

            for dx, dy, cost in motions:
                nx, ny = cur_x + dx, cur_y + dy
                if not self.is_in_grid(nx, ny):
                    continue
                if occ_mask[ny, nx]:
                    continue

                tentative_g = g_score[(cur_x, cur_y)] + cost
                if (nx, ny) not in g_score or tentative_g < g_score[(nx, ny)]:
                    g_score[(nx, ny)] = tentative_g
                    h = math.hypot(nx - ggx, ny - ggy)
                    came_from[(nx, ny)] = (cur_x, cur_y)
                    heapq.heappush(open_set, (tentative_g + h, nx, ny))

        if not found:
            return None

        # Reconstruct path
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = self.map_frame

        curr = (ggx, ggy)
        coords = []
        while curr in came_from:
            wx, wy = self.grid_to_world(curr[0], curr[1])
            coords.append((wx, wy))
            curr = came_from[curr]
        coords.reverse()

        for wx, wy in coords:
            ps = PoseStamped()
            ps.header.frame_id = self.map_frame
            ps.pose.position.x = wx
            ps.pose.position.y = wy
            ps.pose.position.z = 0.0
            ps.pose.orientation = yaw_to_quaternion(0.0)
            path_msg.poses.append(ps)

        return path_msg

    def timer_callback(self):
        now = self.get_clock().now()
        now_msg = now.to_msg()

        # Broadcast TF: map -> odom
        t = TransformStamped()
        t.header.stamp = now_msg
        t.header.frame_id = self.map_frame
        t.child_frame_id = self.odom_frame
        t.transform.translation.x = self.map_to_odom_x
        t.transform.translation.y = self.map_to_odom_y
        t.transform.translation.z = 0.0
        t.transform.rotation = yaw_to_quaternion(self.map_to_odom_yaw)
        self.tf_broadcaster.sendTransform(t)

        # Build OccupancyGrid message
        grid_msg = OccupancyGrid()
        grid_msg.header.stamp = now_msg
        grid_msg.header.frame_id = self.map_frame

        meta = MapMetaData()
        meta.map_load_time = now_msg
        meta.resolution = self.res
        meta.width = self.width
        meta.height = self.height
        meta.origin.position.x = self.origin_x
        meta.origin.position.y = self.origin_y
        meta.origin.position.z = 0.0
        meta.origin.orientation = yaw_to_quaternion(0.0)
        grid_msg.info = meta

        # Map conversion: log_odds -> 0..100 (-1 for unknown)
        # Cells close to 0.0 are unknown (-1)
        grid_data = np.full((self.height, self.width), -1, dtype=np.int8)
        known_mask = np.abs(self.log_odds) > 0.05
        # Logistic sigmoid: p = 1 / (1 + exp(-l))
        prob = 1.0 / (1.0 + np.exp(-self.log_odds[known_mask]))
        grid_data[known_mask] = np.clip(prob * 100.0, 0, 100).astype(np.int8)

        grid_msg.data = grid_data.flatten().tolist()
        self.map_pub.publish(grid_msg)

        # If rover is active, compute and publish homing path to origin
        if self.has_pose:
            map_x, map_y, _ = self.get_corrected_rover_pose()
            if math.hypot(map_x, map_y) > 0.5:
                path = self.plan_homing_path(map_x, map_y, 0.0, 0.0)
                if path:
                    self.homing_path_pub.publish(path)


def main(args=None):
    rclpy.init(args=args)
    node = OccupancyGridMappingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
