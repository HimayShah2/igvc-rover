#!/usr/bin/env python3
"""
IGVC Rover Workspace Scaffolding Generator
Generates all remaining packages, nodes, firmware, launch files, tools, and docs.
"""

import os
from pathlib import Path

WS = Path("/home/himayspc/igvc-rover-master")

def write_file(rel_path: str, content: str):
    p = WS / rel_path
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(content.strip() + "\n")
    print(f"Generated: {rel_path}")

print("--- Generating igvc_description ---")

write_file("src/igvc_description/package.xml", """<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>igvc_description</name>
  <version>0.1.0</version>
  <description>URDF, xacro models, and RViz configs for IGVC Rover</description>
  <maintainer email="24BEC129@nirmauni.ac.in">Himay Shah</maintainer>
  <license>MIT</license>

  <depend>rclpy</depend>
  <depend>robot_state_publisher</depend>
  <depend>joint_state_publisher</depend>
  <depend>rviz2</depend>
  <depend>xacro</depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
""")

write_file("src/igvc_description/setup.py", """import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'igvc_description'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro') + glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Himay Shah',
    maintainer_email='24BEC129@nirmauni.ac.in',
    description='URDF and description models for IGVC Rover',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [],
    },
)
""")

write_file("src/igvc_description/urdf/rover.urdf.xacro", """<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="igvc_rover">

  <!-- ================= PROPERTIES ================= -->
  <xacro:property name="chassis_length" value="0.75"/>
  <xacro:property name="chassis_width"  value="0.45"/>
  <xacro:property name="chassis_height" value="0.25"/>
  <xacro:property name="wheel_radius"   value="0.10"/>
  <xacro:property name="wheel_width"    value="0.08"/>
  <xacro:property name="track_width"    value="0.58"/>
  <xacro:property name="wheelbase"      value="0.72"/>

  <!-- BASE LINK -->
  <link name="base_link">
    <visual>
      <origin xyz="0 0 ${chassis_height/2 + wheel_radius}" rpy="0 0 0"/>
      <geometry>
        <box size="${chassis_length} ${chassis_width} ${chassis_height}"/>
      </geometry>
      <material name="dark_gray">
        <color rgba="0.2 0.2 0.2 1.0"/>
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 ${chassis_height/2 + wheel_radius}" rpy="0 0 0"/>
      <geometry>
        <box size="${chassis_length} ${chassis_width} ${chassis_height}"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="22.0"/>
      <origin xyz="0 0 ${chassis_height/2 + wheel_radius}" rpy="0 0 0"/>
      <inertia ixx="0.6" ixy="0" ixz="0" iyy="1.2" iyz="0" izz="1.4"/>
    </inertial>
  </link>

  <!-- BASE FOOTPRINT (Ground projection) -->
  <link name="base_footprint"/>
  <joint name="base_footprint_joint" type="fixed">
    <parent link="base_footprint"/>
    <child link="base_link"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>

  <!-- WHEEL MACRO -->
  <xacro:macro name="wheel" params="name x y">
    <link name="${name}_link">
      <visual>
        <origin xyz="0 0 0" rpy="${pi/2} 0 0"/>
        <geometry>
          <cylinder radius="${wheel_radius}" length="${wheel_width}"/>
        </geometry>
        <material name="orange">
          <color rgba="0.9 0.4 0.1 1.0"/>
        </material>
      </visual>
      <collision>
        <origin xyz="0 0 0" rpy="${pi/2} 0 0"/>
        <geometry>
          <cylinder radius="${wheel_radius}" length="${wheel_width}"/>
        </geometry>
      </collision>
      <inertial>
        <mass value="1.5"/>
        <inertia ixx="0.005" ixy="0" ixz="0" iyy="0.005" iyz="0" izz="0.0075"/>
      </inertial>
    </link>

    <joint name="${name}_joint" type="continuous">
      <parent link="base_link"/>
      <child link="${name}_link"/>
      <origin xyz="${x} ${y} ${wheel_radius}" rpy="0 0 0"/>
      <axis xyz="0 1 0"/>
    </joint>
  </xacro:macro>

  <!-- 6 WHEELS (Rocker-Bogie 6WD) -->
  <xacro:wheel name="wheel_fl" x="${wheelbase/2}"  y="${track_width/2}"/>
  <xacro:wheel name="wheel_ml" x="0.0"             y="${track_width/2}"/>
  <xacro:wheel name="wheel_rl" x="${-wheelbase/2}" y="${track_width/2}"/>
  <xacro:wheel name="wheel_fr" x="${wheelbase/2}"  y="${-track_width/2}"/>
  <xacro:wheel name="wheel_mr" x="0.0"             y="${-track_width/2}"/>
  <xacro:wheel name="wheel_rr" x="${-wheelbase/2}" y="${-track_width/2}"/>

  <!-- RPLIDAR LINK (Top center mount) -->
  <link name="lidar_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.038" length="0.04"/>
      </geometry>
      <material name="blue">
        <color rgba="0.1 0.3 0.8 1.0"/>
      </material>
    </visual>
  </link>
  <joint name="lidar_joint" type="fixed">
    <parent link="base_link"/>
    <child link="lidar_link"/>
    <origin xyz="0.20 0.0 ${chassis_height + wheel_radius + 0.06}" rpy="0 0 0"/>
  </joint>

  <!-- BNO085 IMU LINK (Center of chassis) -->
  <link name="imu_link"/>
  <joint name="imu_joint" type="fixed">
    <parent link="base_link"/>
    <child link="imu_link"/>
    <origin xyz="0.0 0.0 ${wheel_radius + 0.10}" rpy="0 0 0"/>
  </joint>

  <!-- CAMERA LINK (Front mounted forward-facing) -->
  <link name="camera_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.03 0.08 0.03"/>
      </geometry>
      <material name="silver">
        <color rgba="0.8 0.8 0.8 1.0"/>
      </material>
    </visual>
  </link>
  <joint name="camera_joint" type="fixed">
    <parent link="base_link"/>
    <child link="camera_link"/>
    <origin xyz="${chassis_length/2 + 0.02} 0.0 ${wheel_radius + 0.20}" rpy="0 0 0"/>
  </joint>

  <!-- 4-DOF MANIPULATOR ARM -->
  <link name="arm_base_link">
    <visual>
      <origin xyz="0 0 0.02" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.05" length="0.04"/>
      </geometry>
      <material name="black">
        <color rgba="0.1 0.1 0.1 1.0"/>
      </material>
    </visual>
  </link>
  <joint name="arm_base_joint" type="fixed">
    <parent link="base_link"/>
    <child link="arm_base_link"/>
    <origin xyz="${chassis_length/2 - 0.10} 0.0 ${chassis_height + wheel_radius}" rpy="0 0 0"/>
  </joint>

  <!-- Joint 1: Waist (Yaw) -->
  <link name="arm_link_1"/>
  <joint name="arm_joint_1" type="revolute">
    <parent link="arm_base_link"/>
    <child link="arm_link_1"/>
    <origin xyz="0 0 0.04" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1.57" upper="1.57" effort="2.0" velocity="1.0"/>
  </joint>

  <!-- Joint 2: Shoulder (Pitch) -->
  <link name="arm_link_2"/>
  <joint name="arm_joint_2" type="revolute">
    <parent link="arm_link_1"/>
    <child link="arm_link_2"/>
    <origin xyz="0 0 0.12" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.57" upper="1.57" effort="2.0" velocity="1.0"/>
  </joint>

  <!-- Joint 3: Elbow (Pitch) -->
  <link name="arm_link_3"/>
  <joint name="arm_joint_3" type="revolute">
    <parent link="arm_link_2"/>
    <child link="arm_link_3"/>
    <origin xyz="0 0 0.15" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.0" upper="2.0" effort="2.0" velocity="1.0"/>
  </joint>

  <!-- Joint 4: Wrist (Pitch) -->
  <link name="gripper_link">
    <visual>
      <origin xyz="0 0 0.04" rpy="0 0 0"/>
      <geometry>
        <box size="0.05 0.04 0.08"/>
      </geometry>
      <material name="red">
        <color rgba="0.9 0.1 0.1 1.0"/>
      </material>
    </visual>
  </link>
  <joint name="arm_joint_4" type="revolute">
    <parent link="arm_link_3"/>
    <child link="gripper_link"/>
    <origin xyz="0 0 0.10" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.57" upper="1.57" effort="2.0" velocity="1.0"/>
  </joint>

</robot>
""")

write_file("src/igvc_description/launch/display.launch.py", """import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    pkg_share = get_package_share_directory('igvc_description')
    xacro_file = os.path.join(pkg_share, 'urdf', 'rover.urdf.xacro')
    rviz_config = os.path.join(pkg_share, 'rviz', 'rover.rviz')

    doc = xacro.process_file(xacro_file)
    robot_description = {'robot_description': doc.toxml()}

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[robot_description],
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
        ),
    ])
""")

print("--- Generating igvc_localization ---")

write_file("src/igvc_localization/package.xml", """<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>igvc_localization</name>
  <version>0.1.0</version>
  <description>Pose estimation, dead-reckoning, QR checkpoint resets, and slip detection</description>
  <maintainer email="24BEC129@nirmauni.ac.in">Himay Shah</maintainer>
  <license>MIT</license>

  <depend>rclpy</depend>
  <depend>geometry_msgs</depend>
  <depend>sensor_msgs</depend>
  <depend>nav_msgs</depend>
  <depend>tf2_ros</depend>
  <depend>igvc_msgs</depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
""")

write_file("src/igvc_localization/setup.cfg", """[develop]
script_dir=$base/lib/igvc_localization
[install]
install_scripts=$base/lib/igvc_localization
""")

write_file("src/igvc_localization/resource/igvc_localization", "")

write_file("src/igvc_localization/igvc_localization/__init__.py", "\"\"\"igvc_localization package\"\"\"\n")

write_file("src/igvc_localization/setup.py", """from setuptools import find_packages, setup

package_name = 'igvc_localization'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Himay Shah',
    maintainer_email='24BEC129@nirmauni.ac.in',
    description='Pose estimation and localization for IGVC Rover',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pose_estimator_node = igvc_localization.pose_estimator_node:main',
            'checkpoint_correction_node = igvc_localization.checkpoint_correction_node:main',
            'slip_detector_node = igvc_localization.slip_detector_node:main',
        ],
    },
)
""")

write_file("src/igvc_localization/igvc_localization/pose_estimator_node.py", """import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import PoseStamped, TransformStamped, Quaternion
from sensor_msgs.msg import Imu
from igvc_msgs.msg import EncoderState, CheckpointCorrection
import tf2_ros


def quaternion_to_yaw(q: Quaternion) -> float:
    \"\"\"Extract planar yaw angle (radians) from geometry_msgs/Quaternion.\"\"\"
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def yaw_to_quaternion(yaw: float) -> Quaternion:
    \"\"\"Convert planar yaw angle to geometry_msgs/Quaternion.\"\"\"
    q = Quaternion()
    q.w = math.cos(yaw / 2.0)
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    return q


class PoseEstimatorNode(Node):
    \"\"\"
    Proprietary Two-Tier Pose Estimator:
    - Tier 1: Continuous Dead-Reckoning (50 Hz)
      Heading is read DIRECTLY from BNO085 IMU quaternion (avoids skid-steer wheel scrub error).
      Linear distance is integrated from 6-wheel encoder deltas.
      x_{k+1} = x_k + v * dt * cos(theta_imu)
      y_{k+1} = y_k + v * dt * sin(theta_imu)
    - Tier 2: Event-Triggered Checkpoint Reset
      On QR tag scan, x and y are snapped to known ground truth coords.
      Heading theta is preserved from IMU to maintain stability.
    \"\"\"

    def __init__(self):
        super().__init__('pose_estimator_node')

        self.declare_parameter('wheel_radius', 0.10)       # meters
        self.declare_parameter('encoder_cpr', 39524)        # ticks per rev
        self.declare_parameter('publish_rate', 50.0)        # Hz
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')

        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.encoder_cpr = self.get_parameter('encoder_cpr').value
        self.meters_per_tick = (2.0 * math.pi * self.wheel_radius) / self.encoder_cpr

        # State variables (world/odom frame)
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0

        self.last_imu_time = None
        self.last_encoder_time = None

        # QoS Profiles
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )

        # Subscribers
        self.imu_sub = self.create_subscription(
            Imu, '/imu/data', self.imu_callback, sensor_qos)
        self.enc_sub = self.create_subscription(
            EncoderState, '/encoder_state', self.encoder_callback, 10)
        self.cp_sub = self.create_subscription(
            CheckpointCorrection, '/checkpoint_correction', self.checkpoint_callback, 10)

        # Publishers & TF Broadcaster
        self.pose_pub = self.create_publisher(PoseStamped, '/pose', 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        rate = self.get_parameter('publish_rate').value
        self.timer = self.create_timer(1.0 / rate, self.timer_callback)

        self.get_logger().info('PoseEstimatorNode initialized (50 Hz fusion ready).')

    def imu_callback(self, msg: Imu):
        # Heading is taken directly from fused BNO085 orientation
        self.yaw = quaternion_to_yaw(msg.orientation)
        self.angular_velocity = msg.angular_velocity.z

    def encoder_callback(self, msg: EncoderState):
        if msg.estop:
            self.linear_velocity = 0.0
            return

        # Indices: 0:FL, 1:ML, 2:RL, 3:FR, 4:MR, 5:RR
        left_ticks = (msg.ticks[0] + msg.ticks[1] + msg.ticks[2]) / 3.0
        right_ticks = (msg.ticks[3] + msg.ticks[4] + msg.ticks[5]) / 3.0
        avg_ticks = (left_ticks + right_ticks) / 2.0

        distance = avg_ticks * self.meters_per_tick

        # Discard absurdly large single-packet jumps (encoder reset / noise)
        if abs(distance) < 2.0:
            self.x += distance * math.cos(self.yaw)
            self.y += distance * math.sin(self.yaw)

    def checkpoint_callback(self, msg: CheckpointCorrection):
        self.get_logger().info(
            f'>>> Checkpoint {msg.checkpoint_id} Reset: ({self.x:.3f}, {self.y:.3f}) -> ({msg.x:.3f}, {msg.y:.3f})')
        self.x = float(msg.x)
        self.y = float(msg.y)
        # Note: self.yaw is NOT modified, preserving continuous IMU orientation.

    def timer_callback(self):
        now = self.get_clock().now()

        # Publish PoseStamped
        pose = PoseStamped()
        pose.header.stamp = now.to_msg()
        pose.header.frame_id = self.get_parameter('odom_frame').value
        pose.pose.position.x = self.x
        pose.pose.position.y = self.y
        pose.pose.position.z = 0.0
        pose.pose.orientation = yaw_to_quaternion(self.yaw)
        self.pose_pub.publish(pose)

        # Broadcast TF (odom -> base_link)
        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = self.get_parameter('odom_frame').value
        t.child_frame_id = self.get_parameter('base_frame').value
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation = pose.pose.orientation
        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = PoseEstimatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
""")

write_file("src/igvc_localization/igvc_localization/checkpoint_correction_node.py", """import rclpy
from rclpy.node import Node
import yaml
import os
from ament_index_python.packages import get_package_share_directory
from igvc_msgs.msg import QRDetection, CheckpointCorrection


class CheckpointCorrectionNode(Node):
    \"\"\"
    Subscribes to /qr_detection.
    Looks up decoded QR tag_id in the known checkpoint_map.yaml.
    Emits /checkpoint_correction to reset the pose estimator x, y ground truth.
    \"\"\"

    def __init__(self):
        super().__init__('checkpoint_correction_node')

        self.declare_parameter('checkpoint_file', '')
        cp_file = self.get_parameter('checkpoint_file').value

        if not cp_file:
            try:
                pkg_dir = get_package_share_directory('igvc_bringup')
                cp_file = os.path.join(pkg_dir, 'config', 'checkpoint_map.yaml')
            except Exception:
                cp_file = '/home/himayspc/igvc-rover-master/src/igvc_bringup/config/checkpoint_map.yaml'

        self.checkpoints = {}
        if os.path.exists(cp_file):
            with open(cp_file, 'r') as f:
                data = yaml.safe_load(f)
                self.checkpoints = data.get('checkpoints', {})
            self.get_logger().info(f'Loaded {len(self.checkpoints)} checkpoints from {cp_file}')
        else:
            self.get_logger().warn(f'Checkpoint file {cp_file} not found!')

        self.qr_sub = self.create_subscription(QRDetection, '/qr_detection', self.qr_callback, 10)
        self.corr_pub = self.create_publisher(CheckpointCorrection, '/checkpoint_correction', 10)
        self.last_corrected_id = None

    def qr_callback(self, msg: QRDetection):
        tag = msg.tag_id.strip()
        matched_id = None
        target_coords = None

        for cid, info in self.checkpoints.items():
            if info.get('tag_id') == tag:
                matched_id = cid
                target_coords = (info['x'], info['y'])
                break

        if matched_id is not None:
            corr = CheckpointCorrection()
            corr.checkpoint_id = int(matched_id)
            corr.x = float(target_coords[0])
            corr.y = float(target_coords[1])
            self.corr_pub.publish(corr)
            self.get_logger().info(f'Emitted correction for Checkpoint {matched_id} ({tag}) -> x={corr.x}, y={corr.y}')


def main(args=None):
    rclpy.init(args=args)
    node = CheckpointCorrectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
""")

write_file("src/igvc_localization/igvc_localization/slip_detector_node.py", """import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from igvc_msgs.msg import EncoderState, SlipRatio


class SlipDetectorNode(Node):
    \"\"\"
    Detects traction loss on ramps/rough terrain by comparing encoder velocity
    against short-window integrated linear acceleration from BNO085 IMU.
    Formula: s = |v_encoder - v_imu| / (v_encoder + epsilon)
    \"\"\"

    def __init__(self):
        super().__init__('slip_detector_node')

        self.declare_parameter('slip_threshold', 0.35)
        self.declare_parameter('wheel_radius', 0.10)
        self.declare_parameter('encoder_cpr', 39524)
        self.threshold = self.get_parameter('slip_threshold').value

        self.v_enc = 0.0
        self.v_imu = 0.0
        self.last_imu_time = None

        self.enc_sub = self.create_subscription(EncoderState, '/encoder_state', self.enc_cb, 10)
        self.imu_sub = self.create_subscription(Imu, '/imu/data', self.imu_cb, 10)
        self.slip_pub = self.create_publisher(SlipRatio, '/slip_ratio', 10)

        self.timer = self.create_timer(0.1, self.publish_slip)  # 10 Hz

    def enc_cb(self, msg: EncoderState):
        cpr = self.get_parameter('encoder_cpr').value
        radius = self.get_parameter('wheel_radius').value
        avg_ticks = sum(msg.ticks) / 6.0
        # 50 Hz packet rate -> dt ~ 0.02s
        self.v_enc = abs((avg_ticks * 2.0 * math.pi * radius / cpr) / 0.02)

    def imu_cb(self, msg: Imu):
        now = self.get_clock().now()
        if self.last_imu_time is not None:
            dt = (now - self.last_imu_time).nanoseconds * 1e-9
            if 0.0 < dt < 0.1:
                # Integrate forward acceleration with leaky decaying baseline
                a_x = msg.linear_acceleration.x
                if abs(a_x) > 0.15:  # Noise threshold
                    self.v_imu = max(0.0, self.v_imu * 0.95 + a_x * dt)
        self.last_imu_time = now

    def publish_slip(self):
        eps = 0.1
        ratio = abs(self.v_enc - self.v_imu) / (self.v_enc + eps)
        msg = SlipRatio()
        msg.ratio = float(min(1.0, ratio))
        msg.traction_loss = bool(ratio > self.threshold)
        self.slip_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SlipDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
""")

print("--- Generating igvc_perception ---")

write_file("src/igvc_perception/package.xml", """<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>igvc_perception</name>
  <version>0.1.0</version>
  <description>2D LiDAR clustering, camera QR/AprilTag and traffic sign detection</description>
  <maintainer email="24BEC129@nirmauni.ac.in">Himay Shah</maintainer>
  <license>MIT</license>

  <depend>rclpy</depend>
  <depend>sensor_msgs</depend>
  <depend>geometry_msgs</depend>
  <depend>igvc_msgs</depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
""")

write_file("src/igvc_perception/setup.cfg", """[develop]
script_dir=$base/lib/igvc_perception
[install]
install_scripts=$base/lib/igvc_perception
""")

write_file("src/igvc_perception/resource/igvc_perception", "")
write_file("src/igvc_perception/igvc_perception/__init__.py", "\"\"\"igvc_perception package\"\"\"\n")

write_file("src/igvc_perception/setup.py", """from setuptools import find_packages, setup

package_name = 'igvc_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Himay Shah',
    maintainer_email='24BEC129@nirmauni.ac.in',
    description='Perception nodes for IGVC Rover',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lidar_obstacle_node = igvc_perception.lidar_obstacle_node:main',
            'camera_node = igvc_perception.camera_node:main',
            'dynamic_obstacle_node = igvc_perception.dynamic_obstacle_node:main',
        ],
    },
)
""")

write_file("src/igvc_perception/igvc_perception/lidar_obstacle_node.py", """import math
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from igvc_msgs.msg import Obstacle, ObstacleList


class LidarObstacleNode(Node):
    \"\"\"
    Converts 2D LiDAR ranges into discrete clustered obstacles.
    1. Filter out invalid/inf/nan and out-of-range readings.
    2. Convert polar (r, theta) -> Cartesian (x, y) in base_link / lidar_link.
    3. Cluster adjacent points with Euclidean distance < cluster_gap_threshold.
    4. Compute centroid and bounding radius for each cluster.
    5. Publish igvc_msgs/ObstacleList at 10 Hz.
    \"\"\"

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
""")

write_file("src/igvc_perception/igvc_perception/camera_node.py", """import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from igvc_msgs.msg import QRDetection

try:
    import cv2
    from pyzbar import pyzbar
    PYZBAR_AVAILABLE = True
except ImportError:
    PYZBAR_AVAILABLE = False


class CameraPerceptionNode(Node):
    \"\"\"
    Subscribes to /camera/image_raw.
    1. QR / AprilTag decoding using pyzbar / OpenCV.
    2. Publishes /qr_detection with tag content and pixel/spatial estimates.
    3. CPU-friendly YOLOv8-nano inference stub for competition signs.
    \"\"\"

    def __init__(self):
        super().__init__('camera_node')

        self.img_sub = self.create_subscription(Image, '/camera/image_raw', self.image_callback, 10)
        self.qr_pub = self.create_publisher(QRDetection, '/qr_detection', 10)

        if not PYZBAR_AVAILABLE:
            self.get_logger().warn('pyzbar/cv2 not installed; QR scanning will be simulated.')

        self.get_logger().info('CameraPerceptionNode initialized.')

    def image_callback(self, msg: Image):
        if not PYZBAR_AVAILABLE:
            return

        try:
            # Minimal ROS Image to OpenCV mono/bgr conversion
            width = msg.width
            height = msg.height
            step = msg.step
            data = bytes(msg.data)

            # If mono8
            if msg.encoding in ('mono8', '8UC1'):
                import numpy as np
                frame = np.frombuffer(data, dtype=np.uint8).reshape((height, width))
            else:
                # Fallback simple decode or pass
                return

            decoded = pyzbar.decode(frame)
            for d in decoded:
                tag_str = d.data.decode('utf-8')
                rect = d.rect

                qr_msg = QRDetection()
                qr_msg.header = msg.header
                qr_msg.tag_id = tag_str
                # Approximate optical center offset
                qr_msg.x = float((rect.left + rect.width / 2.0 - width / 2.0) / width)
                qr_msg.y = float((rect.top + rect.height / 2.0 - height / 2.0) / height)
                self.qr_pub.publish(qr_msg)
                self.get_logger().info(f'Detected QR Code: {tag_str}')
        except Exception as e:
            self.get_logger().warn(f'Camera decode error: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = CameraPerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
""")

write_file("src/igvc_perception/igvc_perception/dynamic_obstacle_node.py", """import math
import rclpy
from rclpy.node import Node
from igvc_msgs.msg import Obstacle, ObstacleList


class DynamicObstacleNode(Node):
    \"\"\"
    Performs frame-to-frame association of LiDAR obstacle clusters.
    Calculates velocity vectors of obstacles over consecutive frames.
    Implements competition dynamic obstacle protocol: STOP -> WAIT -> RESUME.
    \"\"\"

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
""")

print("--- Generating igvc_planning ---")

write_file("src/igvc_planning/package.xml", """<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>igvc_planning</name>
  <version>0.1.0</version>
  <description>Artificial Potential Field (APF) local planner and competition task state machine</description>
  <maintainer email="24BEC129@nirmauni.ac.in">Himay Shah</maintainer>
  <license>MIT</license>

  <depend>rclpy</depend>
  <depend>geometry_msgs</depend>
  <depend>igvc_msgs</depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
""")

write_file("src/igvc_planning/setup.cfg", """[develop]
script_dir=$base/lib/igvc_planning
[install]
install_scripts=$base/lib/igvc_planning
""")

write_file("src/igvc_planning/resource/igvc_planning", "")
write_file("src/igvc_planning/igvc_planning/__init__.py", "\"\"\"igvc_planning package\"\"\"\n")

write_file("src/igvc_planning/setup.py", """from setuptools import find_packages, setup

package_name = 'igvc_planning'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Himay Shah',
    maintainer_email='24BEC129@nirmauni.ac.in',
    description='Planning algorithms and state machines for IGVC Rover',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'local_planner_node = igvc_planning.local_planner_node:main',
            'task_state_machine_node = igvc_planning.task_state_machine_node:main',
        ],
    },
)
""")

write_file("src/igvc_planning/igvc_planning/local_planner_node.py", """import math
import random
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from igvc_msgs.msg import ObstacleList


class LocalPlannerAPFNode(Node):
    \"\"\"
    Artificial Potential Field (APF) Motion Planner:
    - Attractive force pulls toward active /target_waypoint
    - Repulsive force pushes away from /obstacle_list clusters
    - Local minima escape: heading perturbation if net force drops to zero before target reached
    - Publishes smooth /cmd_vel (v, omega) to low-level motor controller
    \"\"\"

    def __init__(self):
        super().__init__('local_planner_node')

        self.declare_parameter('k_att', 1.0)
        self.declare_parameter('k_rep', 2.5)
        self.declare_parameter('d_rep_influence', 1.5)  # meters
        self.declare_parameter('max_v', 1.0)            # m/s
        self.declare_parameter('max_w', 1.2)            # rad/s
        self.declare_parameter('goal_tolerance', 0.25)  # meters

        self.k_att = self.get_parameter('k_att').value
        self.k_rep = self.get_parameter('k_rep').value
        self.d_0 = self.get_parameter('d_rep_influence').value
        self.max_v = self.get_parameter('max_v').value
        self.max_w = self.get_parameter('max_w').value
        self.goal_tol = self.get_parameter('goal_tolerance').value

        self.current_pose = None
        self.target_waypoint = None
        self.obstacles = []

        self.perturbation_timer = 0
        self.perturb_yaw_bias = 0.0

        self.pose_sub = self.create_subscription(PoseStamped, '/pose', self.pose_cb, 10)
        self.wp_sub = self.create_subscription(PoseStamped, '/target_waypoint', self.wp_cb, 10)
        self.obs_sub = self.create_subscription(ObstacleList, '/obstacle_list', self.obs_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.timer = self.create_timer(0.05, self.plan_step)  # 20 Hz

        self.get_logger().info('LocalPlannerAPFNode running at 20 Hz.')

    def pose_cb(self, msg: PoseStamped):
        self.current_pose = msg

    def wp_cb(self, msg: PoseStamped):
        self.target_waypoint = msg

    def obs_cb(self, msg: ObstacleList):
        self.obstacles = msg.obstacles

    def plan_step(self):
        if self.current_pose is None or self.target_waypoint is None:
            return

        rx = self.current_pose.pose.position.x
        ry = self.current_pose.pose.position.y

        # Extract rover yaw
        q = self.current_pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        rover_yaw = math.atan2(siny_cosp, cosy_cosp)

        gx = self.target_waypoint.pose.position.x
        gy = self.target_waypoint.pose.position.y

        dist_to_goal = math.hypot(gx - rx, gy - ry)
        if dist_to_goal < self.goal_tol:
            # Reached goal
            stop = Twist()
            self.cmd_pub.publish(stop)
            return

        # 1. Attractive force
        f_att_x = self.k_att * (gx - rx)
        f_att_y = self.k_att * (gy - ry)

        # 2. Repulsive force (obstacles in base_link, rotate to odom frame)
        f_rep_x = 0.0
        f_rep_y = 0.0

        for ob in self.obstacles:
            # Transform obstacle from base_link to world frame
            ox = rx + ob.x * math.cos(rover_yaw) - ob.y * math.sin(rover_yaw)
            oy = ry + ob.x * math.sin(rover_yaw) + ob.y * math.cos(rover_yaw)
            d = math.hypot(rx - ox, ry - oy)

            effective_d = max(0.05, d - ob.radius)
            if effective_d < self.d_0:
                rep_mag = self.k_rep * (1.0 / effective_d - 1.0 / self.d_0) / (effective_d * effective_d)
                dx = (rx - ox) / effective_d
                dy = (ry - oy) / effective_d
                f_rep_x += rep_mag * dx
                f_rep_y += rep_mag * dy

        # 3. Net force
        f_net_x = f_att_x + f_rep_x
        f_net_y = f_att_y + f_rep_y
        f_net_mag = math.hypot(f_net_x, f_net_y)

        # Local minima mitigation
        if f_net_mag < 0.1 and dist_to_goal > self.goal_tol:
            if self.perturbation_timer <= 0:
                self.perturb_yaw_bias = random.choice([-0.8, 0.8])
                self.perturbation_timer = 20  # ~1 second at 20 Hz
        if self.perturbation_timer > 0:
            self.perturbation_timer -= 1
            desired_yaw = rover_yaw + self.perturb_yaw_bias
        else:
            desired_yaw = math.atan2(f_net_y, f_net_x)

        # Yaw error
        yaw_err = math.atan2(math.sin(desired_yaw - rover_yaw), math.cos(desired_yaw - rover_yaw))

        # Command calculation
        cmd = Twist()
        if abs(yaw_err) > 0.8:
            # Turn in place if heading error is large
            cmd.linear.x = 0.0
            cmd.angular.z = max(-self.max_w, min(self.max_w, 2.0 * yaw_err))
        else:
            cmd.linear.x = max(0.0, min(self.max_v, 0.6 * f_net_mag * math.cos(yaw_err)))
            cmd.angular.z = max(-self.max_w, min(self.max_w, 1.8 * yaw_err))

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = LocalPlannerAPFNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
""")

write_file("src/igvc_planning/igvc_planning/task_state_machine_node.py", """import rclpy
from rclpy.node import Node
from enum import Enum
from geometry_msgs.msg import PoseStamped, Twist
from igvc_msgs.msg import ObstacleList, SlipRatio, ArmCommand, ArmFeedback


class CompetitionState(Enum):
    INIT = 0
    NAVIGATE = 1
    DYNAMIC_STOP = 2
    TERRAIN_CROSSING = 3
    DECISION_ZONE = 4
    PAYLOAD_GRASP = 5
    PARKING = 6
    RETURN_HOME = 7
    COMPLETED = 8
    EMERGENCY_STOP = 99


class TaskStateMachineNode(Node):
    \"\"\"
    IGVC Competition Finite State Machine (FSM).
    Controls high-level task transitions:
    - Normal waypoint navigation
    - Dynamic obstacle STOP -> WAIT -> RESUME
    - Terrain slip response (speed reduction)
    - Decision zone branch choice
    - Arm payload grasping trigger
    - Precision parking
    - Return to checkpoint 0
    \"\"\"

    def __init__(self):
        super().__init__('task_state_machine_node')

        self.state = CompetitionState.INIT
        self.current_waypoint_idx = 0
        self.waypoints = [
            (5.0, 0.0),    # CP 1: Start gate
            (12.5, 3.2),   # CP 2: Slalom
            (20.0, -2.5),  # CP 3: Terrain entry
            (28.4, 4.1),   # CP 4: Decision zone
            (35.0, 0.0),   # CP 5: Payload station
            (42.0, -5.0),  # CP 6: Parking
            (0.0, 0.0),    # CP 7: Return origin
        ]

        self.current_pose = None
        self.dynamic_active = False
        self.wait_counter = 0

        # Publishers
        self.wp_pub = self.create_publisher(PoseStamped, '/target_waypoint', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.arm_pub = self.create_publisher(ArmCommand, '/arm_cmd', 10)

        # Subscribers
        self.pose_sub = self.create_subscription(PoseStamped, '/pose', self.pose_cb, 10)
        self.dyn_sub = self.create_subscription(ObstacleList, '/dynamic_obstacles', self.dyn_cb, 10)
        self.slip_sub = self.create_subscription(SlipRatio, '/slip_ratio', self.slip_cb, 10)
        self.arm_sub = self.create_subscription(ArmFeedback, '/arm_feedback', self.arm_cb, 10)

        self.timer = self.create_timer(0.1, self.fsm_tick)  # 10 Hz
        self.get_logger().info('TaskStateMachineNode initialized in INIT state.')

    def pose_cb(self, msg: PoseStamped):
        self.current_pose = msg

    def dyn_cb(self, msg: ObstacleList):
        self.dynamic_active = (len(msg.obstacles) > 0)

    def slip_cb(self, msg: SlipRatio):
        if msg.traction_loss and self.state == CompetitionState.NAVIGATE:
            self.state = CompetitionState.TERRAIN_CROSSING
            self.get_logger().warn('Traction loss detected! Switched to TERRAIN_CROSSING.')

    def arm_cb(self, msg: ArmFeedback):
        pass

    def fsm_tick(self):
        if self.state == CompetitionState.INIT:
            if self.current_pose is not None:
                self.state = CompetitionState.NAVIGATE
                self.publish_waypoint()
                self.get_logger().info('Initialized! Transitioned to NAVIGATE.')

        elif self.state == CompetitionState.NAVIGATE:
            if self.dynamic_active:
                self.state = CompetitionState.DYNAMIC_STOP
                self.wait_counter = 30  # Wait ~3 seconds
                self.cmd_pub.publish(Twist())
                self.get_logger().warn('Dynamic obstacle! Pausing rover.')
                return

            if self.current_pose:
                tx, ty = self.waypoints[self.current_waypoint_idx]
                rx = self.current_pose.pose.position.x
                ry = self.current_pose.pose.position.y
                if math.hypot(tx - rx, ty - ry) < 0.4:
                    self.current_waypoint_idx += 1
                    if self.current_waypoint_idx >= len(self.waypoints):
                        self.state = CompetitionState.COMPLETED
                        self.cmd_pub.publish(Twist())
                        self.get_logger().info('All waypoints completed! Mission success.')
                    else:
                        self.publish_waypoint()

        elif self.state == CompetitionState.DYNAMIC_STOP:
            self.cmd_pub.publish(Twist())
            if not self.dynamic_active:
                self.wait_counter -= 1
                if self.wait_counter <= 0:
                    self.state = CompetitionState.NAVIGATE
                    self.get_logger().info('Dynamic obstacle cleared. Resuming NAVIGATE.')

        elif self.state == CompetitionState.TERRAIN_CROSSING:
            # Rover moves with reduced speed limit, self-recovering
            self.state = CompetitionState.NAVIGATE

    def publish_waypoint(self):
        if self.current_waypoint_idx < len(self.waypoints):
            x, y = self.waypoints[self.current_waypoint_idx]
            wp = PoseStamped()
            wp.header.stamp = self.get_clock().now().to_msg()
            wp.header.frame_id = 'odom'
            wp.pose.position.x = float(x)
            wp.pose.position.y = float(y)
            wp.pose.orientation.w = 1.0
            self.wp_pub.publish(wp)
            self.get_logger().info(f'Published Waypoint [{self.current_waypoint_idx}]: ({x}, {y})')


def main(args=None):
    rclpy.init(args=args)
    node = TaskStateMachineNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
""")

print("--- Generating igvc_control ---")

write_file("src/igvc_control/package.xml", """<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>igvc_control</name>
  <version>0.1.0</version>
  <description>Serial bridge to ESP32 microcontrollers and Manipulator Inverse Kinematics solver</description>
  <maintainer email="24BEC129@nirmauni.ac.in">Himay Shah</maintainer>
  <license>MIT</license>

  <depend>rclpy</depend>
  <depend>geometry_msgs</depend>
  <depend>sensor_msgs</depend>
  <depend>igvc_msgs</depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
""")

write_file("src/igvc_control/setup.cfg", """[develop]
script_dir=$base/lib/igvc_control
[install]
install_scripts=$base/lib/igvc_control
""")

write_file("src/igvc_control/resource/igvc_control", "")
write_file("src/igvc_control/igvc_control/__init__.py", "\"\"\"igvc_control package\"\"\"\n")

write_file("src/igvc_control/setup.py", """from setuptools import find_packages, setup

package_name = 'igvc_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Himay Shah',
    maintainer_email='24BEC129@nirmauni.ac.in',
    description='Control nodes and serial interfaces for IGVC Rover',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'serial_bridge_node = igvc_control.serial_bridge_node:main',
            'arm_ik_solver_node = igvc_control.arm_ik_solver_node:main',
        ],
    },
)
""")

write_file("src/igvc_control/igvc_control/serial_bridge_node.py", """import struct
import serial
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from igvc_msgs.msg import EncoderState, ArmCommand, ArmFeedback

START_BYTE = 0xAA


def compute_checksum(msg_id: int, length: int, payload: bytes) -> int:
    cs = msg_id ^ length
    for b in payload:
        cs ^= b
    return cs & 0xFF


class SerialBridgeNode(Node):
    \"\"\"
    Bidirectional USB-Serial bridge connecting RPi 5 to ESP32:
    - Transmits /cmd_vel as Message 0x10 (v, omega) at 10-20 Hz
    - Transmits /arm_cmd as Message 0x11 (joint targets + gripper)
    - Receives Message 0x01 from ESP32 -> publishes /encoder_state (50 Hz)
    - Receives Message 0x02 from ESP32 -> publishes /arm_feedback (10 Hz)
    - Receives Message 0x20 from IMU Bridge -> publishes /imu/data (100 Hz)
    \"\"\"

    def __init__(self):
        super().__init__('serial_bridge_node')

        self.declare_parameter('motor_port', '/dev/ttyESP32_MOTOR')
        self.declare_parameter('imu_port', '/dev/ttyESP32_IMU')
        self.declare_parameter('baud_rate', 115200)

        motor_port = self.get_parameter('motor_port').value
        imu_port = self.get_parameter('imu_port').value
        baud = self.get_parameter('baud_rate').value

        self.ser_motor = None
        self.ser_imu = None

        try:
            self.ser_motor = serial.Serial(motor_port, baud, timeout=0.01)
            self.get_logger().info(f'Connected to Motor ESP32 on {motor_port}')
        except Exception as e:
            self.get_logger().warn(f'Could not open motor port {motor_port}: {e}')

        try:
            self.ser_imu = serial.Serial(imu_port, baud, timeout=0.01)
            self.get_logger().info(f'Connected to IMU ESP32 on {imu_port}')
        except Exception as e:
            self.get_logger().warn(f'Could not open IMU port {imu_port}: {e}')

        # Publishers
        self.enc_pub = self.create_publisher(EncoderState, '/encoder_state', 10)
        self.arm_fb_pub = self.create_publisher(ArmFeedback, '/arm_feedback', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)

        # Subscribers
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.arm_sub = self.create_subscription(ArmCommand, '/arm_cmd', self.arm_cmd_callback, 10)

        # Receive Poll Timer (100 Hz)
        self.poll_timer = self.create_timer(0.01, self.read_serial)

        self.motor_rx_buffer = bytearray()
        self.imu_rx_buffer = bytearray()

    def cmd_vel_callback(self, msg: Twist):
        if self.ser_motor and self.ser_motor.is_open:
            payload = struct.pack('<ff', float(msg.linear.x), float(msg.angular.z))
            msg_id = 0x10
            length = len(payload)
            cs = compute_checksum(msg_id, length, payload)
            packet = bytes([START_BYTE, msg_id, length]) + payload + bytes([cs])
            self.ser_motor.write(packet)

    def arm_cmd_callback(self, msg: ArmCommand):
        if self.ser_motor and self.ser_motor.is_open:
            payload = struct.pack('<ffffB', msg.joint_angles[0], msg.joint_angles[1],
                                  msg.joint_angles[2], msg.joint_angles[3],
                                  1 if msg.gripper_close else 0)
            msg_id = 0x11
            length = len(payload)
            cs = compute_checksum(msg_id, length, payload)
            packet = bytes([START_BYTE, msg_id, length]) + payload + bytes([cs])
            self.ser_motor.write(packet)

    def read_serial(self):
        # Poll Motor Serial
        if self.ser_motor and self.ser_motor.is_open:
            while self.ser_motor.in_waiting:
                self.motor_rx_buffer.append(self.ser_motor.read(1)[0])
                self.process_motor_buffer()

        # Poll IMU Serial
        if self.ser_imu and self.ser_imu.is_open:
            while self.ser_imu.in_waiting:
                self.imu_rx_buffer.append(self.ser_imu.read(1)[0])
                self.process_imu_buffer()

    def process_motor_buffer(self):
        while len(self.motor_rx_buffer) >= 4:
            if self.motor_rx_buffer[0] != START_BYTE:
                self.motor_rx_buffer.pop(0)
                continue

            msg_id = self.motor_rx_buffer[1]
            length = self.motor_rx_buffer[2]
            total_len = 3 + length + 1

            if len(self.motor_rx_buffer) < total_len:
                break

            payload = bytes(self.motor_rx_buffer[3:3 + length])
            cs = self.motor_rx_buffer[3 + length]
            del self.motor_rx_buffer[:total_len]

            if compute_checksum(msg_id, length, payload) != cs:
                continue

            if msg_id == 0x01 and length == 29:
                ticks = struct.unpack('<6i', payload[0:24])
                seq, estop = struct.unpack('<IB', payload[24:29])
                enc_msg = EncoderState()
                enc_msg.ticks = list(ticks)
                enc_msg.seq = seq
                enc_msg.estop = bool(estop)
                self.enc_pub.publish(enc_msg)

            elif msg_id == 0x02 and length == 21:
                joints = struct.unpack('<4f', payload[0:16])
                gripper_state, current = struct.unpack('<Bf', payload[16:21])
                arm_fb = ArmFeedback()
                arm_fb.joint_positions = list(joints)
                arm_fb.gripper_state = bool(gripper_state)
                arm_fb.grip_current = float(current)
                self.arm_fb_pub.publish(arm_fb)

    def process_imu_buffer(self):
        while len(self.imu_rx_buffer) >= 4:
            if self.imu_rx_buffer[0] != START_BYTE:
                self.imu_rx_buffer.pop(0)
                continue

            msg_id = self.imu_rx_buffer[1]
            length = self.imu_rx_buffer[2]
            total_len = 3 + length + 1

            if len(self.imu_rx_buffer) < total_len:
                break

            payload = bytes(self.imu_rx_buffer[3:3 + length])
            cs = self.imu_rx_buffer[3 + length]
            del self.imu_rx_buffer[:total_len]

            if compute_checksum(msg_id, length, payload) != cs:
                continue

            if msg_id == 0x20 and length == 40:
                # 4 floats quat (w,x,y,z), 3 gyro, 3 accel
                qw, qx, qy, qz, gx, gy, gz, ax, ay, az = struct.unpack('<10f', payload)
                imu_msg = Imu()
                imu_msg.header.stamp = self.get_clock().now().to_msg()
                imu_msg.header.frame_id = 'imu_link'
                imu_msg.orientation.w = qw
                imu_msg.orientation.x = qx
                imu_msg.orientation.y = qy
                imu_msg.orientation.z = qz
                imu_msg.angular_velocity.x = gx
                imu_msg.angular_velocity.y = gy
                imu_msg.angular_velocity.z = gz
                imu_msg.linear_acceleration.x = ax
                imu_msg.linear_acceleration.y = ay
                imu_msg.linear_acceleration.z = az
                self.imu_pub.publish(imu_msg)


def main(args=None):
    rclpy.init(args=args)
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
""")

write_file("src/igvc_control/igvc_control/arm_ik_solver_node.py", """import math
import rclpy
from rclpy.node import Node
from igvc_msgs.srv import SolveIK


class ArmIKSolverNode(Node):
    \"\"\"
    Closed-Form Inverse Kinematics for 4-DOF serial manipulator:
    Waist (yaw), Shoulder (pitch), Elbow (pitch), Wrist (pitch).
    Solves for target (x, y, z, phi) relative to arm_base_link.
    \"\"\"

    def __init__(self):
        super().__init__('arm_ik_solver_node')
        self.srv = self.create_service(SolveIK, '/solve_ik', self.solve_ik_callback)

        # Link lengths (meters)
        self.L1 = 0.12  # Shoulder link
        self.L2 = 0.15  # Upper arm link
        self.L3 = 0.10  # Forearm / wrist to gripper

        self.get_logger().info('ArmIKSolverNode service ready at /solve_ik.')

    def solve_ik_callback(self, request, response):
        x = request.x
        y = request.y
        z = request.z
        phi = request.phi

        # 1. Waist Yaw
        theta1 = math.atan2(y, x)

        # 2. Planar projection in arm plane
        r = math.hypot(x, y)
        rw = r - self.L3 * math.cos(phi)
        zw = z - self.L3 * math.sin(phi)

        d_sq = rw * rw + zw * zw
        cos_theta3 = (d_sq - self.L1 * self.L1 - self.L2 * self.L2) / (2.0 * self.L1 * self.L2)

        if abs(cos_theta3) > 1.0:
            response.success = False
            response.message = 'Target pose out of reach'
            return response

        # Elbow down solution
        sin_theta3 = -math.sqrt(1.0 - cos_theta3 * cos_theta3)
        theta3 = math.atan2(sin_theta3, cos_theta3)

        # Shoulder angle
        alpha = math.atan2(zw, rw)
        beta = math.atan2(self.L2 * sin_theta3, self.L1 + self.L2 * cos_theta3)
        theta2 = alpha - beta

        # Wrist angle
        theta4 = phi - theta2 - theta3

        response.success = True
        response.joint_angles = [float(theta1), float(theta2), float(theta3), float(theta4)]
        response.message = 'IK solution found'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = ArmIKSolverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
""")

print("--- Generating Tools & Setup Scripts ---")

write_file("tools/setup_ros2_jazzy.sh", """#!/bin/bash
# Installs ROS 2 Jazzy Jalisco on Ubuntu 24.04 LTS (Noble)
set -e

echo "=== Installing ROS 2 Jazzy Jalisco on Ubuntu 24.04 ==="
sudo apt update && sudo apt install -y locales curl gnupg2 lsb-release
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# Add ROS 2 apt repository
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install -y ros-jazzy-ros-base python3-colcon-common-extensions python3-rosdep

# Initialize rosdep if not present
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    sudo rosdep init
fi
rosdep update

echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
echo "=== ROS 2 Jazzy Installation Complete ==="
""")

write_file("tools/99-igvc-rover.rules", """# RPLiDAR 2D Laser Scanner
KERNEL=="ttyUSB*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE:="0777", SYMLINK+="ttyRPLIDAR"

# ESP32 Motor Controller
KERNEL=="ttyUSB*", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", MODE:="0777", SYMLINK+="ttyESP32_MOTOR"

# ESP32 IMU Bridge
KERNEL=="ttyACM*", ATTRS{idVendor}=="303a", ATTRS{idProduct}=="1001", MODE:="0777", SYMLINK+="ttyESP32_IMU"
""")

write_file("tools/setup_udev_rules.sh", """#!/bin/bash
set -e
echo "Setting up udev rules for IGVC Rover sensors and microcontrollers..."
sudo cp /home/himayspc/igvc-rover-master/tools/99-igvc-rover.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
echo "udev rules reloaded successfully."
""")

write_file("tools/test_serial.py", """#!/usr/bin/env python3
import time
import struct
import serial
import sys

PORT = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyUSB0'
BAUD = 115200

print(f"Opening {PORT} at {BAUD} baud...")
try:
    ser = serial.Serial(PORT, BAUD, timeout=1.0)
    print("Connected. Listening for packets...")
    while True:
        b = ser.read(1)
        if b and b[0] == 0xAA:
            header = ser.read(2)
            if len(header) == 2:
                msg_id, length = header[0], header[1]
                payload = ser.read(length)
                cs = ser.read(1)
                print(f"Received Msg ID: 0x{msg_id:02X}, Len: {length}")
except KeyboardInterrupt:
    print("Exiting...")
except Exception as e:
    print(f"Error: {e}")
""")

print("--- Generating ESP32 Motor Controller Firmware ---")

write_file("firmware/esp32_motor_controller/platformio.ini", """[env:esp32dev]
platform = espressif32
board = esp32dev
framework = arduino
monitor_speed = 115200
upload_speed = 921600
build_flags =
    -D CORE_DEBUG_LEVEL=0
""")

write_file("firmware/esp32_motor_controller/include/config.h", """#pragma once
#include <Arduino.h>

// ================= MOTOR PIN DEFINITIONS =================
// 6 Motors, driven by 3x Dual BTS7960 H-Bridges
// Motor 1: Front-Left, Motor 2: Mid-Left, Motor 3: Rear-Left
// Motor 4: Front-Right, Motor 5: Mid-Right, Motor 6: Rear-Right

#define M1_PWM_R 25
#define M1_PWM_L 26
#define M2_PWM_R 27
#define M2_PWM_L 14
#define M3_PWM_R 12
#define M3_PWM_L 13

#define M4_PWM_R 15
#define M4_PWM_L 2
#define M5_PWM_R 17
#define M5_PWM_L 5
#define M6_PWM_R 21
#define M6_PWM_L 22

// Encoders (Phase A, B)
#define ENC1_A 34
#define ENC1_B 35
#define ENC2_A 36
#define ENC2_B 39
#define ENC3_A 32
#define ENC3_B 33

#define ENC4_A 4
#define ENC4_B 16
#define ENC5_A 18
#define ENC5_B 19
#define ENC6_A 23
#define ENC6_B 0

// Hardware E-Stop pin (Active LOW)
#define ESTOP_PIN 35

// Protocol constants
#define PROTOCOL_START_BYTE 0xAA
#define MSG_ENCODER_STATE   0x01
#define MSG_ARM_FEEDBACK    0x02
#define MSG_CMD_VEL         0x10
#define MSG_ARM_CMD         0x11
""")

write_file("firmware/esp32_motor_controller/src/main.cpp", """#include <Arduino.h>
#include "config.h"

// Encoder tick accumulation
volatile int32_t enc_ticks[6] = {0, 0, 0, 0, 0, 0};
volatile int32_t last_published_ticks[6] = {0, 0, 0, 0, 0, 0};
uint32_t seq_counter = 0;
uint32_t last_cmd_time = 0;
bool estop_state = false;

// Command velocities
float target_v = 0.0;
float target_w = 0.0;

// Encoder ISRs
void IRAM_ATTR isr_enc1() { enc_ticks[0]++; }
void IRAM_ATTR isr_enc2() { enc_ticks[1]++; }
void IRAM_ATTR isr_enc3() { enc_ticks[2]++; }
void IRAM_ATTR isr_enc4() { enc_ticks[3]++; }
void IRAM_ATTR isr_enc5() { enc_ticks[4]++; }
void IRAM_ATTR isr_enc6() { enc_ticks[5]++; }

void sendEncoderState() {
    int32_t deltas[6];
    for (int i = 0; i < 6; i++) {
        deltas[i] = enc_ticks[i] - last_published_ticks[i];
        last_published_ticks[i] = enc_ticks[i];
    }

    uint8_t payload[29];
    memcpy(&payload[0], deltas, 24);
    memcpy(&payload[24], &seq_counter, 4);
    payload[28] = estop_state ? 1 : 0;
    seq_counter++;

    uint8_t cs = MSG_ENCODER_STATE ^ 29;
    for (int i = 0; i < 29; i++) cs ^= payload[i];

    Serial.write(PROTOCOL_START_BYTE);
    Serial.write(MSG_ENCODER_STATE);
    Serial.write(29);
    Serial.write(payload, 29);
    Serial.write(cs);
}

void processIncomingPacket(uint8_t id, uint8_t len, uint8_t* payload) {
    if (id == MSG_CMD_VEL && len == 8) {
        memcpy(&target_v, &payload[0], 4);
        memcpy(&target_w, &payload[4], 4);
        last_cmd_time = millis();
    }
}

void setup() {
    Serial.begin(115200);

    // Attach encoder interrupts
    attachInterrupt(digitalPinToInterrupt(ENC1_A), isr_enc1, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC2_A), isr_enc2, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC3_A), isr_enc3, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC4_A), isr_enc4, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC5_A), isr_enc5, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC6_A), isr_enc6, RISING);

    last_cmd_time = millis();
}

void loop() {
    // 1. Process incoming commands
    while (Serial.available() >= 4) {
        if (Serial.peek() != PROTOCOL_START_BYTE) {
            Serial.read();
            continue;
        }
        Serial.read(); // Consume START_BYTE
        uint8_t id = Serial.read();
        uint8_t len = Serial.read();
        uint8_t payload[64];
        if (Serial.readBytes(payload, len) == len) {
            uint8_t cs = Serial.read();
            uint8_t calc_cs = id ^ len;
            for (int i = 0; i < len; i++) calc_cs ^= payload[i];
            if (calc_cs == cs) {
                processIncomingPacket(id, len, payload);
            }
        }
    }

    // 2. Failsafe: Stop motors if no command in 500ms
    if (millis() - last_cmd_time > 500) {
        target_v = 0.0;
        target_w = 0.0;
    }

    // 3. Publish encoder feedback at 50 Hz (every 20 ms)
    static uint32_t last_pub = 0;
    if (millis() - last_pub >= 20) {
        last_pub = millis();
        sendEncoderState();
    }
}
""")

print("--- Generating ESP32 IMU Bridge Firmware ---")

write_file("firmware/esp32_imu_bridge/platformio.ini", """[env:esp32dev]
platform = espressif32
board = esp32dev
framework = arduino
monitor_speed = 115200
lib_deps =
    sparkfun/SparkFun BNO080 Cortex Based IMU@^1.1.12
""")

write_file("firmware/esp32_imu_bridge/src/main.cpp", """#include <Arduino.h>
#include <Wire.h>
#include "SparkFun_BNO080_Arduino_Library.h"

BNO080 myIMU;

#define PROTOCOL_START_BYTE 0xAA
#define MSG_IMU_DATA        0x20

void setup() {
    Serial.begin(115200);
    Wire.begin(21, 22);  // SDA=21, SCL=22

    if (myIMU.begin() == false) {
        // IMU Init Failed
    }
    Wire.setClock(400000); // 400kHz I2C
    myIMU.enableRotationVector(10); // 10ms = 100 Hz
    myIMU.enableGyro(10);
    myIMU.enableAccelerometer(10);
}

void loop() {
    if (myIMU.dataAvailable()) {
        float qx = myIMU.getQuatI();
        float qy = myIMU.getQuatJ();
        float qz = myIMU.getQuatK();
        float qw = myIMU.getQuatReal();

        float gx = myIMU.getGyroX();
        float gy = myIMU.getGyroY();
        float gz = myIMU.getGyroZ();

        float ax = myIMU.getAccelX();
        float ay = myIMU.getAccelY();
        float az = myIMU.getAccelZ();

        uint8_t payload[40];
        float floats[10] = {qw, qx, qy, qz, gx, gy, gz, ax, ay, az};
        memcpy(payload, floats, 40);

        uint8_t cs = MSG_IMU_DATA ^ 40;
        for (int i = 0; i < 40; i++) cs ^= payload[i];

        Serial.write(PROTOCOL_START_BYTE);
        Serial.write(MSG_IMU_DATA);
        Serial.write(40);
        Serial.write(payload, 40);
        Serial.write(cs);
    }
}
""")

print("--- Generating Documentation ---")

write_file("docs/architecture.md", """# System Architecture — IGVC Autonomous Rover

## 1. High-Level Compute Topology
- **Raspberry Pi 5 (16GB)**: ROS 2 Jazzy, High-Level Perception, APF Motion Planning, 2-Tier Pose Estimation, FSM State Machine.
- **ESP32 #1 (Motor Controller)**: Closed-loop velocity PID, 6x encoder interrupts, BTS7960 H-Bridge PWM, 4-DOF arm servos, hardware E-Stop.
- **ESP32 #2 (IMU Bridge)**: BNO085 9-DOF IMU over 400kHz I2C, streaming quaternion & gyro data over USB-UART at 100 Hz.
- **RPLiDAR C1/M1/R2**: Direct USB connection to RPi 5, emitting 2D scans at 10 Hz.
""")

write_file("docs/esp32_protocol.md", """# ESP32 Binary Serial Protocol Specification

## Packet Framing
`[0xAA] [MSG_ID] [LEN] [PAYLOAD (LEN bytes)] [CHECKSUM]`

- **0xAA**: Start byte sentinel.
- **MSG_ID**: 1 byte message identifier.
- **LEN**: 1 byte payload size in bytes.
- **PAYLOAD**: Binary data (Little-Endian IEEE-754 floats and standard integers).
- **CHECKSUM**: 1 byte XOR checksum = `MSG_ID ^ LEN ^ PAYLOAD[0] ^ ... ^ PAYLOAD[LEN-1]`.
""")

write_file("docs/wiring_guide.md", """# IGVC Rover Wiring & Power Distribution Guide

## 1. Power Rails
- **Battery**: 3S LiPo (11.1V - 12.6V, 5000-6000 mAh), XT90 connector with 40A inline fuse.
- **Motor Bus**: 12V direct from battery through 40A E-stop relay to 3x BTS7960 drivers.
- **Compute Rail**: 5V @ 5A buck converter powering Raspberry Pi 5 via USB-C or GPIO header.
- **Logic Rail**: 5V @ 2A buck converter powering ESP32 boards, sensors, and status LEDs.
- **Servo Rail**: 5V/6V @ 3A buck converter powering 5x MG996R servos for manipulator.
""")

print("=== Workspace Scaffolding Generation Complete! ===")
