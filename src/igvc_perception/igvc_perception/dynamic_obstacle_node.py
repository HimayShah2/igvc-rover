import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from igvc_msgs.msg import Obstacle, ObstacleList
try:
    from igvc_description.geometry import geo
except ImportError:  # geometry yaml package not installed: keep the built-in default
    def geo(name, default, logger=None):
        return default


class DynamicObstacleNode(Node):
    """
    Dynamic Obstacle Detection & Association (Report Section 4.7):
    - Frame-to-frame nearest-neighbor clustering association.
    - Requires consecutive above-threshold speed readings (SPEED_CONSECUTIVE_FRAMES = 3)
      to avoid triggering on sensor noise/centroid jitter.
    - Tracks confirmation clear frames (CONFIRM_CLEAR_FRAMES = 15) so moving obstacles
      (e.g., pendulums swinging periodically) don't cause premature resume.
    """

    NET_WIN_S = 1.0          # s: window of the net-displacement check of a confirmed mover

    def __init__(self):
        super().__init__('dynamic_obstacle_node')

        self.declare_parameter('speed_threshold', 0.18)       # m/s
        self.declare_parameter('match_dist_limit', 0.60)      # meters
        self.declare_parameter('consecutive_frames_req', 4)   # Frames required to confirm motion
        self.declare_parameter('confirm_clear_frames', 15)    # ~1.5s clear before releasing lock
        self.declare_parameter('movers_enabled', False)       # False (PoC): nothing is published as a mover; every obstacle stays an ordinary one
        self.declare_parameter('mover_min_diameter_m', 0.1)   # m: compact cluster size limits of the mover definition (planner re-checks all of it)
        self.declare_parameter('mover_max_diameter_m', 0.8)   # m
        self.declare_parameter('mover_max_speed', 0.6)        # m/s: a track faster than this is not a mover (cluster jumps, not an obstacle)
        self.declare_parameter('lidar_x', geo('lidar_x', 0.425))   # m, lidar_link ahead of base_link (robot_geometry.yaml); read once
        self.lidar_x = float(self.get_parameter('lidar_x').value)

        self.speed_th = self.get_parameter('speed_threshold').value
        self.match_dist = self.get_parameter('match_dist_limit').value
        self.consecutive_req = self.get_parameter('consecutive_frames_req').value
        self.clear_frames_req = self.get_parameter('confirm_clear_frames').value

        # Tracked obstacles: list of dicts:
        # {'x': float, 'y': float, 'vx': float, 'vy': float, 'speed': float, 'motion_count': int}
        self.tracked_tracks = []
        self.last_time_sec = None
        self.clear_counter = 0
        self.last_moving_obstacles = []
        self.rover_pose = None  # (x, y, yaw) when /pose is available

        self.pose_sub = self.create_subscription(PoseStamped, '/pose', self.pose_callback, 10)
        self.obs_sub = self.create_subscription(ObstacleList, '/obstacle_list', self.obs_callback, 10)
        self.dyn_pub = self.create_publisher(ObstacleList, '/dynamic_obstacles', 10)

        self.get_logger().info('DynamicObstacleNode initialized with ego-motion compensation & multi-frame confirmation.')

    def pose_callback(self, msg: PoseStamped):
        q = msg.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.rover_pose = (msg.pose.position.x, msg.pose.position.y, math.atan2(siny, cosy))

    def _to_track_frame(self, ob: Obstacle):
        if self.rover_pose is None:
            return ob.x, ob.y
        rx, ry, ryaw = self.rover_pose
        # Convert lidar_link (lidar_x forward of base_link) to base_link before rotating into world frame
        lx = ob.x + self.lidar_x
        ly = ob.y
        wx = rx + lx * math.cos(ryaw) - ly * math.sin(ryaw)
        wy = ry + lx * math.sin(ryaw) + ly * math.cos(ryaw)
        return wx, wy

    def obs_callback(self, msg: ObstacleList):
        if not self.get_parameter('movers_enabled').value:
            if self.last_moving_obstacles:
                self.last_moving_obstacles = []
                self.dyn_pub.publish(ObstacleList(header=msg.header))
            return
        stamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now_sec = stamp_sec if stamp_sec > 0.0 else self.get_clock().now().nanoseconds * 1e-9

        dynamic_list = ObstacleList()
        dynamic_list.header = msg.header

        if self.last_time_sec is None:
            self.last_time_sec = now_sec
            for ob in msg.obstacles:
                tx, ty = self._to_track_frame(ob)
                self.tracked_tracks.append({
                    'x': tx, 'y': ty, 'orig_x': tx, 'orig_y': ty, 'orig_t': now_sec,
                    'speed': 0.0, 'motion_count': 0
                })
            return

        dt = now_sec - self.last_time_sec
        self.last_time_sec = now_sec

        if dt < 0.02 or dt > 0.5:
            # Drop invalid intervals (too fast or lag)
            return

        new_tracks = []
        moving_obstacles = []

        for curr in msg.obstacles:
            tx, ty = self._to_track_frame(curr)
            # Find nearest track from previous frame
            best_idx = None
            best_dist = self.match_dist

            for idx, track in enumerate(self.tracked_tracks):
                d = math.hypot(tx - track['x'], ty - track['y'])
                if d < best_dist:
                    best_dist = d
                    best_idx = idx

            if best_idx is not None:
                prev_track = self.tracked_tracks[best_idx]
                speed = best_dist / dt

                motion_count = prev_track['motion_count']
                orig_x = prev_track['orig_x']
                orig_y = prev_track['orig_y']
                orig_t = prev_track['orig_t']

                if speed > self.speed_th:
                    motion_count = min(self.consecutive_req + 1, motion_count + 1)
                else:
                    motion_count = max(0, motion_count - 2)
                    if motion_count == 0:
                        orig_x, orig_y, orig_t = tx, ty, now_sec

                # The net displacement is measured over a SLIDING window (NET_WIN_S): a patrol that turns round has a net displacement from its
                # first sighting that shrinks to zero, so the track dropped out as 'not moving' exactly while it swept the lane (S9 Gazebo
                # 2026-12-04: the rover stood beside a crossing patrol that no node reported for 35 s).
                whist = [h for h in prev_track.get('whist', []) if now_sec - h[0] <= self.NET_WIN_S] + [(now_sec, tx, ty)]
                if motion_count >= self.consecutive_req and now_sec - whist[0][0] >= 0.25:
                    orig_x, orig_y, orig_t = whist[0][1], whist[0][2], whist[0][0]
                span_dt = now_sec - orig_t
                net_speed = math.hypot(tx - orig_x, ty - orig_y) / span_dt if span_dt >= 0.25 else speed
                diameter_ok = float(self.get_parameter('mover_min_diameter_m').value) <= 2.0 * curr.radius <= float(self.get_parameter('mover_max_diameter_m').value)
                is_moving = (
                    motion_count >= self.consecutive_req
                    and speed > self.speed_th * 0.5
                    and net_speed > self.speed_th * 0.8
                    and net_speed <= float(self.get_parameter('mover_max_speed').value)
                    and diameter_ok
                )

                new_tracks.append({
                    'x': tx, 'y': ty, 'orig_x': orig_x, 'orig_y': orig_y, 'orig_t': orig_t,
                    'speed': speed, 'motion_count': motion_count, 'whist': whist
                })

                if is_moving:
                    moving_obstacles.append(curr)
            else:
                # New obstacle cluster
                new_tracks.append({
                    'x': tx, 'y': ty, 'orig_x': tx, 'orig_y': ty, 'orig_t': now_sec,
                    'speed': 0.0, 'motion_count': 0
                })

        self.tracked_tracks = new_tracks

        # Update clear counter with true debounce latch
        if moving_obstacles:
            self.clear_counter = 0
            self.last_moving_obstacles = moving_obstacles
            dynamic_list.obstacles = moving_obstacles
        else:
            self.clear_counter += 1
            if self.clear_counter < self.clear_frames_req and self.last_moving_obstacles:
                dynamic_list.obstacles = self.last_moving_obstacles
            else:
                self.last_moving_obstacles = []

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
