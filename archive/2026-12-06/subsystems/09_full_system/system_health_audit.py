#!/usr/bin/env python3
"""
Subsystem 09: System Health Audit.
Validates all 14 ROS 2 Jazzy topics against the frozen data contract in Section 3 of AGENTS.md.
"""

import sys
import subprocess
import rclpy
from rclpy.node import Node

CONTRACTED_TOPICS = [
    ("/encoder_state", "igvc_msgs/msg/EncoderState", 50.0),
    ("/imu/data", "sensor_msgs/msg/Imu", 100.0),
    ("/scan", "sensor_msgs/msg/LaserScan", 10.0),
    ("/camera/image_raw", "sensor_msgs/msg/Image", 20.0),
    ("/pose", "geometry_msgs/msg/PoseStamped", 50.0),
    ("/cmd_vel", "geometry_msgs/msg/Twist", 20.0),
    ("/obstacle_list", "igvc_msgs/msg/ObstacleList", 10.0),
    ("/dynamic_obstacles", "igvc_msgs/msg/ObstacleList", 10.0),
    ("/target_waypoint", "geometry_msgs/msg/PoseStamped", 0.0),  # Event
    ("/arm_cmd", "igvc_msgs/msg/ArmCommand", 0.0),              # Event
    ("/arm_feedback", "igvc_msgs/msg/ArmFeedback", 10.0),
    ("/qr_detection", "igvc_msgs/msg/QRDetection", 0.0),        # Event
    ("/checkpoint_correction", "igvc_msgs/msg/CheckpointCorrection", 0.0),  # Event
    ("/slip_ratio", "igvc_msgs/msg/SlipRatio", 10.0)
]

def run_health_audit():
    print("=" * 65)
    print(" 🏥 SUBSYSTEM 09: FULL SYSTEM TOPIC & CONTRACT AUDIT")
    print("=" * 65)

    rclpy.init()
    node = Node('health_audit_node')
    try:
        active_topics_and_types = dict(node.get_topic_names_and_types())
        print(f"Total active topics discovered in ROS 2 graph: {len(active_topics_and_types)}\n")

        print(f"{'Topic Name':<26} {'Expected Type':<32} {'Status':<12}")
        print("-" * 72)

        matched_count = 0
        for topic, exp_type, expected_hz in CONTRACTED_TOPICS:
            if topic in active_topics_and_types:
                actual_types = active_topics_and_types[topic]
                # Match type
                short_exp = exp_type.split('/')[-1]
                if any(short_exp in t for t in actual_types):
                    status = "✅ ACTIVE"
                    matched_count += 1
                else:
                    status = f"⚠️ TYPE MISMATCH ({actual_types[0]})"
            else:
                status = "⚪ IDLE / OFFLINE"

            print(f"{topic:<26} {exp_type:<32} {status:<12}")

        print("-" * 72)
        print(f"Contract Compliance: {matched_count}/{len(CONTRACTED_TOPICS)} topics active in live graph.")
        if matched_count == 0:
            print("ℹ️  Note: Graph is currently idle. Launch subsystems or full bringup to activate topics:")
            print("   ros2 launch igvc_bringup rover_bringup.launch.py")
        print("=" * 65)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    run_health_audit()
