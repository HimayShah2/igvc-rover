import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from igvc_msgs.msg import ObstacleList
from igvc_perception.mover_tracker import MoverTracker, TrackerParams, pose_at
try:
    from igvc_description.geometry import geo
except ImportError:  # geometry yaml package not installed: keep the built-in default
    def geo(name, default, logger=None):
        return default


class DynamicObstacleNode(Node):
    """
    Mover candidates from /obstacle_list (Block 2, 2026-12-23). The tracking logic is the pure MoverTracker (mover_tracker.py, unit-tested):
    world-frame tracks with the rover pose interpolated to the scan stamp, one-to-one association, and N consecutive frames of consistent
    velocity with the view, size, rover-turn and ego-lock checks. A confirmed list is re-sent for confirm_clear_frames frames after the
    last confirmation (debounce); local_planner_node drops such repeats and applies the full mover definition and the zone switch.
    """

    def __init__(self):
        super().__init__('dynamic_obstacle_node')

        self.declare_parameter('speed_threshold', 0.10)       # m/s: slowest mover speed (owner 2026-12-23: about 0.1)
        self.declare_parameter('match_dist_limit', 0.60)      # m: association gate (predicted position)
        self.declare_parameter('consecutive_frames_req', 4)   # frames of consistent motion to confirm a candidate
        self.declare_parameter('confirm_clear_frames', 15)    # ~1.5 s: last confirmed list is re-sent this many frames
        self.declare_parameter('movers_enabled', False)       # False (PoC): nothing is published as a mover; every obstacle stays an ordinary one
        self.declare_parameter('mover_min_diameter_m', 0.1)   # m: compact cluster size limits (planner re-checks all of it)
        self.declare_parameter('mover_max_diameter_m', 0.8)   # m
        self.declare_parameter('mover_max_speed', 0.6)        # m/s: a track faster than this is not a mover (cluster jumps, not an obstacle)
        self.declare_parameter('mover_view_half_angle_rad', math.radians(geo('lidar_fov_deg', 230.0) / 2.0) - 0.2)   # rad: outside this bearing a cluster is at the view edge (half the LiDAR view minus 0.2 rad; robot_geometry lidar_fov_deg)
        self.declare_parameter('mover_view_max_range_m', 5.8)      # m
        self.declare_parameter('mover_max_rover_turn_rad_s', 0.35) # rad/s: faster rover turn = no motion counted (resets every track); slower turns are compensated (Block 2b: was 0.15)
        self.declare_parameter('mover_ego_sigma_s', 0.03)          # s: pose / scan timing error left after the stamp interpolation (ego margin of the speed gate in turns)
        self.declare_parameter('mover_coast_s', 1.5)               # s: a confirmed track is held this long through an occlusion / dropout (prediction)
        self.declare_parameter('mover_dir_tol_deg', 35.0)          # deg: frame-to-frame change of the velocity direction allowed
        self.declare_parameter('mover_ego_min_rel_speed', 0.12)    # m/s: a cluster moving with the rover (less than this relative) is a view artefact
        self.declare_parameter('mover_chain_gap_m', 0.20)          # m: a cluster this close to another one is a piece of a longer structure (wall)
        self.declare_parameter('mover_min_net_m', 0.20)            # m: net world displacement over the 2.5 s track history needed
        self.declare_parameter('lidar_x', geo('lidar_x', 0.28))   # m, lidar_link ahead of base_link (robot_geometry.yaml); read once
        g = lambda n: self.get_parameter(n).value
        self.tracker = MoverTracker(TrackerParams(
            speed_threshold=float(g('speed_threshold')), max_speed=float(g('mover_max_speed')),
            match_dist_limit=float(g('match_dist_limit')), consecutive_frames_req=int(g('consecutive_frames_req')),
            min_diameter_m=float(g('mover_min_diameter_m')), max_diameter_m=float(g('mover_max_diameter_m')),
            view_half_angle_rad=float(g('mover_view_half_angle_rad')), view_max_range_m=float(g('mover_view_max_range_m')),
            max_rover_turn_rad_s=float(g('mover_max_rover_turn_rad_s')), dir_tol_deg=float(g('mover_dir_tol_deg')),
            ego_min_rel_speed=float(g('mover_ego_min_rel_speed')), lidar_x=float(g('lidar_x')),
            chain_gap_m=float(g('mover_chain_gap_m')), min_net_m=float(g('mover_min_net_m')),
            ego_sigma_s=float(g('mover_ego_sigma_s')), coast_s=float(g('mover_coast_s'))))
        self.clear_frames_req = int(g('confirm_clear_frames'))
        self.declare_parameter('debug_dump_file', '')         # debug: jsonl of (stamp, clusters, pose at stamp) per frame; '' = off
        self.dump = open(str(g('debug_dump_file')), 'w') if str(g('debug_dump_file')) else None
        self.clear_counter = 0
        self.last_moving_obstacles = []
        self.pose_hist = []        # [(t, x, y, yaw)] of /pose, last 2 s

        self.pose_sub = self.create_subscription(PoseStamped, '/pose', self.pose_callback, 10)
        self.obs_sub = self.create_subscription(ObstacleList, '/obstacle_list', self.obs_callback, 10)
        self.dyn_pub = self.create_publisher(ObstacleList, '/dynamic_obstacles', 10)

        self.get_logger().info('DynamicObstacleNode initialized (mover_tracker: pose at scan stamp, N-frame consistent velocity, ego-lock check, '
                               f'view +-{math.degrees(self.tracker.p.view_half_angle_rad):.0f} deg gate).')

    @staticmethod
    def _stamp(h):
        return h.stamp.sec + h.stamp.nanosec * 1e-9

    def pose_callback(self, msg: PoseStamped):
        q = msg.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        t = self._stamp(msg.header)
        if t <= 0.0:
            t = self.get_clock().now().nanoseconds * 1e-9
        self.pose_hist.append((t, msg.pose.position.x, msg.pose.position.y, math.atan2(siny, cosy)))
        self.pose_hist = [h for h in self.pose_hist if t - h[0] <= 2.0]

    def obs_callback(self, msg: ObstacleList):
        if not self.get_parameter('movers_enabled').value:
            if self.last_moving_obstacles:
                self.last_moving_obstacles = []
                self.dyn_pub.publish(ObstacleList(header=msg.header))
            return
        t = self._stamp(msg.header)
        if t <= 0.0:
            t = self.get_clock().now().nanoseconds * 1e-9
        pose = pose_at(self.pose_hist, t)
        if self.dump is not None:          # debug: replay the tracker offline on real input (tools / tests)
            import json
            self.dump.write(json.dumps([t, [(float(o.x), float(o.y), float(o.radius)) for o in msg.obstacles], pose]) + '\n')
            self.dump.flush()
        idx = self.tracker.update(t, [(float(o.x), float(o.y), float(o.radius)) for o in msg.obstacles], pose)
        moving_obstacles = [msg.obstacles[i] for i in idx]
        if msg.obstacles:
            from collections import Counter
            why = Counter(r.split(' ')[0] + (' ' + r.split(' ')[1] if len(r.split(' ')) > 1 else '') for r in self.tracker.last_reasons)
            self.get_logger().info(f'tracker: {len(msg.obstacles)} clusters, pose {"ok" if pose else "MISSING"}, '
                                   f'reasons {dict(why)}, movers {len(idx)}', throttle_duration_sec=2.0)

        dynamic_list = ObstacleList()
        dynamic_list.header = msg.header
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
