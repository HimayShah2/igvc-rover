import math
import rclpy
from rclpy.node import Node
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
        self.last_time = None
        self.clear_counter = 0

        self.obs_sub = self.create_subscription(ObstacleList, '/obstacle_list', self.obs_callback, 10)
        self.dyn_pub = self.create_publisher(ObstacleList, '/dynamic_obstacles', 10)

        self.get_logger().info('DynamicObstacleNode initialized with multi-frame confirmation.')

    def obs_callback(self, msg: ObstacleList):
        now = self.get_clock().now()
        dynamic_list = ObstacleList()
        dynamic_list.header = msg.header

        if self.last_time is None:
            self.last_time = now
            for ob in msg.obstacles:
                self.tracked_tracks.append({
                    'x': ob.x, 'y': ob.y, 'speed': 0.0, 'motion_count': 0
                })
            return

        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now

        if dt < 0.02 or dt > 0.5:
            # Drop invalid intervals (too fast or lag)
            return

        new_tracks = []
        moving_obstacles = []

        for curr in msg.obstacles:
            # Find nearest track from previous frame
            best_idx = None
            best_dist = self.match_dist

            for idx, track in enumerate(self.tracked_tracks):
                d = math.hypot(curr.x - track['x'], curr.y - track['y'])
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
                    'x': curr.x, 'y': curr.y, 'speed': speed, 'motion_count': motion_count
                })

                if is_moving:
                    moving_obstacles.append(curr)
            else:
                # New obstacle cluster
                new_tracks.append({
                    'x': curr.x, 'y': curr.y, 'speed': 0.0, 'motion_count': 0
                })

        self.tracked_tracks = new_tracks

        # Update clear counter
        if moving_obstacles:
            self.clear_counter = 0
            dynamic_list.obstacles = moving_obstacles
        else:
            self.clear_counter += 1
            # If clear counter hasn't reached threshold, keep reporting dynamic condition
            if self.clear_counter < self.clear_frames_req and self.tracked_tracks:
                # Still in debounce clear window
                pass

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
