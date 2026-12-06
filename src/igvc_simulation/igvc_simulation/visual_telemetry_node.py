#!/usr/bin/env python3
"""
Visual Telemetry & 3D HUD Node for Next-Level Simulation Visualization.
Publishes:
- /rover_path (nav_msgs/msg/Path): Continuous historical driving trajectory.
- /visual_markers (visualization_msgs/msg/MarkerArray):
  * 3D Obstacle safety envelopes & inflation radii.
  * Illustrative force arrows (Attractive = Green, Repulsive = Red) computed here from /obstacle_list and /target_waypoint. They are NOT planner
    output: the active planner is the rollout planner, APF is retired.
  * 3D Floating Status Text HUD above the rover (speed, heading, slip ratio, target waypoint).
  * Fixed 3D Checkpoint Pillars with Target Banners.
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist, Point
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
from igvc_msgs.msg import ObstacleList, SlipRatio

CHECKPOINTS = [
    (1, "Start Gate", 0.0, 0.0),
    (2, "Obstacle Slalom", 8.0, 0.0),
    (3, "Incline Ramp Base", 18.0, -2.5),
    (4, "Tunnel Entry", 23.0, -2.6),
    (5, "Decision Zone", 28.0, 4.1),
    (6, "Payload Pedestal", 35.0, 0.0),
    (7, "Parking Bay", 42.0, -5.0)
]

class VisualTelemetryNode(Node):
    def __init__(self):
        super().__init__('visual_telemetry_node')

        # Parameters
        self.declare_parameter('max_path_length', 1000)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')

        self.max_path_len = self.get_parameter('max_path_length').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value

        # State storage
        self.latest_pose = None
        self.latest_cmd_vel = None
        self.latest_obstacles = None
        self.latest_target = None
        self.latest_slip = 0.0
        self.path_msg = Path()
        self.path_msg.header.frame_id = self.odom_frame

        # Subscriptions
        self.pose_sub = self.create_subscription(PoseStamped, '/pose', self.pose_cb, 10)
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)
        self.obs_sub = self.create_subscription(ObstacleList, '/obstacle_list', self.obs_cb, 10)
        self.target_sub = self.create_subscription(PoseStamped, '/target_waypoint', self.target_cb, 10)
        self.slip_sub = self.create_subscription(SlipRatio, '/slip_ratio', self.slip_cb, 10)

        # Publishers
        self.path_pub = self.create_publisher(Path, '/rover_path', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/visual_markers', 10)

        # Periodic publish timer (10 Hz)
        self.timer = self.create_timer(0.1, self.publish_telemetry)
        self.get_logger().info('Visual Telemetry 3D HUD Node Initialized.')

    def pose_cb(self, msg: PoseStamped):
        self.latest_pose = msg
        # Append to historical path
        self.path_msg.header.stamp = msg.header.stamp
        self.path_msg.poses.append(msg)
        if len(self.path_msg.poses) > self.max_path_len:
            self.path_msg.poses.pop(0)

    def cmd_cb(self, msg: Twist):
        self.latest_cmd_vel = msg

    def obs_cb(self, msg: ObstacleList):
        self.latest_obstacles = msg

    def target_cb(self, msg: PoseStamped):
        self.latest_target = msg

    def slip_cb(self, msg: SlipRatio):
        self.latest_slip = msg.slip_ratio

    def publish_telemetry(self):
        # 1. Publish Path Trail
        if self.path_msg.poses:
            self.path_pub.publish(self.path_msg)

        # 2. Build 3D Marker Array
        markers = MarkerArray()
        now = self.get_clock().now().to_msg()
        marker_id = 0

        # --- A. Checkpoint Pillars & Floating Banners ---
        for cp_id, name, cx, cy in CHECKPOINTS:
            # Checkpoint Pole
            pole = Marker()
            pole.header.frame_id = self.odom_frame
            pole.header.stamp = now
            pole.ns = "checkpoints"
            pole.id = marker_id
            marker_id += 1
            pole.type = Marker.CYLINDER
            pole.action = Marker.ADD
            pole.pose.position.x = float(cx)
            pole.pose.position.y = float(cy)
            pole.pose.position.z = 0.75
            pole.scale.x = 0.12
            pole.scale.y = 0.12
            pole.scale.z = 1.5
            pole.color = ColorRGBA(r=0.2, g=0.9, b=0.3, a=0.8)
            markers.markers.append(pole)

            # Checkpoint Floating Text Label
            txt = Marker()
            txt.header.frame_id = self.odom_frame
            txt.header.stamp = now
            txt.ns = "checkpoint_labels"
            txt.id = marker_id
            marker_id += 1
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = float(cx)
            txt.pose.position.y = float(cy)
            txt.pose.position.z = 1.8
            txt.scale.z = 0.35
            txt.text = f"CP #{cp_id}: {name}\n({cx:.1f}, {cy:.1f})"
            txt.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.95)
            markers.markers.append(txt)

        if not self.latest_pose:
            self.marker_pub.publish(markers)
            return

        rx = self.latest_pose.pose.position.x
        ry = self.latest_pose.pose.position.y
        rz = self.latest_pose.pose.position.z

        # Extract yaw from quaternion
        qw = self.latest_pose.pose.orientation.w
        qx = self.latest_pose.pose.orientation.x
        qy = self.latest_pose.pose.orientation.y
        qz = self.latest_pose.pose.orientation.z
        yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))

        # --- B. 3D Floating HUD above the Rover ---
        hud = Marker()
        hud.header.frame_id = self.odom_frame
        hud.header.stamp = now
        hud.ns = "rover_hud"
        hud.id = marker_id
        marker_id += 1
        hud.type = Marker.TEXT_VIEW_FACING
        hud.action = Marker.ADD
        hud.pose.position.x = rx
        hud.pose.position.y = ry
        hud.pose.position.z = rz + 1.1  # 1.1m above ground
        hud.scale.z = 0.22

        spd = self.latest_cmd_vel.linear.x if self.latest_cmd_vel else 0.0
        ang_w = self.latest_cmd_vel.angular.z if self.latest_cmd_vel else 0.0
        hud.text = (
            f"IGVC ROVER TELEMETRY\n"
            f"Pos: ({rx:+.2f}, {ry:+.2f}) m | Yaw: {math.degrees(yaw):+.1f}°\n"
            f"Cmd: v={spd:+.2f} m/s, w={ang_w:+.2f} rad/s\n"
            f"Slip Ratio: {self.latest_slip*100:.1f}%\n"
            f"Status: AUTONOMOUS ACTIVE"
        )
        hud.color = ColorRGBA(r=0.2, g=0.9, b=1.0, a=0.95)
        markers.markers.append(hud)

        # --- C. 3D Obstacle Envelopes & Repulsive Force Arrows ---
        if self.latest_obstacles:
            for obs in self.latest_obstacles.obstacles:
                # Transform relative obstacle to odom frame
                ox = rx + (obs.x * math.cos(yaw) - obs.y * math.sin(yaw))
                oy = ry + (obs.x * math.sin(yaw) + obs.y * math.cos(yaw))
                dist = math.hypot(obs.x, obs.y)

                # Obstacle Safety Bubble (Cylinder)
                bubble = Marker()
                bubble.header.frame_id = self.odom_frame
                bubble.header.stamp = now
                bubble.ns = "obstacle_bubbles"
                bubble.id = marker_id
                marker_id += 1
                bubble.type = Marker.CYLINDER
                bubble.action = Marker.ADD
                bubble.pose.position.x = ox
                bubble.pose.position.y = oy
                bubble.pose.position.z = 0.4
                bubble.scale.x = (obs.radius + 0.35) * 2.0
                bubble.scale.y = (obs.radius + 0.35) * 2.0
                bubble.scale.z = 0.8
                # Color code: Red if very close (<1.0m), Yellow if intermediate
                if dist < 1.0:
                    bubble.color = ColorRGBA(r=1.0, g=0.1, b=0.1, a=0.45)
                else:
                    bubble.color = ColorRGBA(r=1.0, g=0.8, b=0.0, a=0.35)
                markers.markers.append(bubble)

                # Repulsive Force Vector Arrow (from obstacle pointing away toward rover)
                if dist < 1.8:
                    rep_arrow = Marker()
                    rep_arrow.header.frame_id = self.odom_frame
                    rep_arrow.header.stamp = now
                    rep_arrow.ns = "apf_repulsive"
                    rep_arrow.id = marker_id
                    marker_id += 1
                    rep_arrow.type = Marker.ARROW
                    rep_arrow.action = Marker.ADD

                    # Start point at obstacle, end point directed toward rover
                    p_start = Point(x=ox, y=oy, z=0.4)
                    rep_len = min(1.2, 2.5 * (1.8 - dist))
                    ux = (rx - ox) / max(0.01, dist)
                    uy = (ry - oy) / max(0.01, dist)
                    p_end = Point(x=ox + ux * rep_len, y=oy + uy * rep_len, z=0.4)

                    rep_arrow.points = [p_start, p_end]
                    rep_arrow.scale.x = 0.06  # shaft diameter
                    rep_arrow.scale.y = 0.12  # head diameter
                    rep_arrow.scale.z = 0.15  # head length
                    rep_arrow.color = ColorRGBA(r=1.0, g=0.2, b=0.2, a=0.9)
                    markers.markers.append(rep_arrow)

        # --- D. Illustrative attractive arrow (not planner output) (Pointing from Rover to Waypoint) ---
        if self.latest_target:
            tx = self.latest_target.pose.position.x
            ty = self.latest_target.pose.position.y
            dist_to_goal = math.hypot(tx - rx, ty - ry)

            att_arrow = Marker()
            att_arrow.header.frame_id = self.odom_frame
            att_arrow.header.stamp = now
            att_arrow.ns = "apf_attractive"
            att_arrow.id = marker_id
            marker_id += 1
            att_arrow.type = Marker.ARROW
            att_arrow.action = Marker.ADD

            p_start = Point(x=rx, y=ry, z=0.3)
            att_len = min(1.5, max(0.4, dist_to_goal * 0.4))
            ux = (tx - rx) / max(0.01, dist_to_goal)
            uy = (ty - ry) / max(0.01, dist_to_goal)
            p_end = Point(x=rx + ux * att_len, y=ry + uy * att_len, z=0.3)

            att_arrow.points = [p_start, p_end]
            att_arrow.scale.x = 0.08
            att_arrow.scale.y = 0.16
            att_arrow.scale.z = 0.20
            att_arrow.color = ColorRGBA(r=0.2, g=1.0, b=0.3, a=0.95)
            markers.markers.append(att_arrow)

        # --- E. Active Steering Resultant Vector (Cyan Arrow) ---
        if self.latest_cmd_vel:
            res_arrow = Marker()
            res_arrow.header.frame_id = self.odom_frame
            res_arrow.header.stamp = now
            res_arrow.ns = "steering_resultant"
            res_arrow.id = marker_id
            marker_id += 1
            res_arrow.type = Marker.ARROW
            res_arrow.action = Marker.ADD

            vx = self.latest_cmd_vel.linear.x
            wz = self.latest_cmd_vel.angular.z
            eff_heading = yaw + (wz * 0.4)
            res_len = max(0.3, abs(vx) * 1.5)

            p_start = Point(x=rx, y=ry, z=0.45)
            p_end = Point(x=rx + res_len * math.cos(eff_heading), y=ry + res_len * math.sin(eff_heading), z=0.45)

            res_arrow.points = [p_start, p_end]
            res_arrow.scale.x = 0.09
            res_arrow.scale.y = 0.18
            res_arrow.scale.z = 0.22
            res_arrow.color = ColorRGBA(r=0.1, g=0.9, b=1.0, a=0.95)
            markers.markers.append(res_arrow)

        self.marker_pub.publish(markers)

def main(args=None):
    rclpy.init(args=args)
    node = VisualTelemetryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
