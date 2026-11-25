import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from igvc_msgs.msg import Obstacle, ObstacleList


class DynamicObstacleNode(Node):
    """
    Dynamic Obstacle Detection & Association (Report Section 4.7):
    - Frame-to-frame nearest-neighbor clustering association.
    - Requires consecutive above-threshold speed readings (SPEED_CONSECUTIVE_FRAMES = 3)
      to avoid triggering on sensor noise/centroid jitter.
    - Tracks confirmation clear frames (CONFIRM_CLEAR_FRAMES = 15) so moving obstacles
      (e.g., pendulums swinging periodically) don't cause premature resume.
    """

    def __init__(self):
        super().__init__('dynamic_obstacle_node')

        self.declare_parameter('speed_threshold', 0.18)       # m/s
        self.declare_parameter('match_dist_limit', 0.60)      # meters
        self.declare_parameter('consecutive_frames_req', 3)   # Frames required to confirm motion
        self.declare_parameter('confirm_clear_frames', 15)    # ~1.5s clear before releasing lock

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
        wx = rx + ob.x * math.cos(ryaw) - ob.y * math.sin(ryaw)
        wy = ry + ob.x * math.sin(ryaw) + ob.y * math.cos(ryaw)
        return wx, wy

    def obs_callback(self, msg: ObstacleList):
        stamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now_sec = stamp_sec if stamp_sec > 0.0 else self.get_clock().now().nanoseconds * 1e-9

        dynamic_list = ObstacleList()
        dynamic_list.header = msg.header

        if self.last_time_sec is None:
            self.last_time_sec = now_sec
            for ob in msg.obstacles:
                tx, ty = self._to_track_frame(ob)
                self.tracked_tracks.append({
                    'x': tx, 'y': ty, 'speed': 0.0, 'motion_count': 0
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
                if speed > self.speed_th:
                    motion_count += 1
                else:
                    motion_count = max(0, motion_count - 1)

                is_moving = (motion_count >= self.consecutive_req)

                new_tracks.append({
                    'x': tx, 'y': ty, 'speed': speed, 'motion_count': motion_count
                })

                if is_moving:
                    moving_obstacles.append(curr)
            else:
                # New obstacle cluster
                new_tracks.append({
                    'x': tx, 'y': ty, 'speed': 0.0, 'motion_count': 0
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
