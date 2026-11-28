import math
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
import yaml
import os
from ament_index_python.packages import get_package_share_directory
from igvc_msgs.msg import QRDetection, CheckpointCorrection, SlipRatio


def slip_is_bad(ratio, traction_loss, ratio_limit):
    """One /slip_ratio sample says the wheels are slipping or stalled (encoders count, the IMU does not move)."""
    return bool(traction_loss) or float(ratio) >= float(ratio_limit)


def slip_blocks_correction(last_bad_t, now, hold_s):
    """True while the last bad slip sample is younger than hold_s (None = never seen one). A QR reset taken while the rover
    sits on an edge with spinning wheels would pull the estimate onto a place the rover is not."""
    return last_bad_t is not None and (now - last_bad_t) < hold_s


class CheckpointCorrectionNode(Node):
    """
    Subscribes to /qr_detection.
    Looks up decoded QR tag_id in the known checkpoint_map.yaml.
    Emits /checkpoint_correction to reset the pose estimator x, y ground truth.
    """

    def __init__(self):
        super().__init__('checkpoint_correction_node')

        self.declare_parameter('checkpoint_file', '')
        # The map stores where the ROVER stands when it scans the tag. A QR can decode from several metres away, so a
        # blind reset would teleport the estimate ahead of the true position. Accept only when the current estimate
        # is already within this gate of the checkpoint (it then only removes drift).
        self.declare_parameter('max_gate_m', 0.5)
        self.gate = float(self.get_parameter('max_gate_m').value)
        self.declare_parameter('slip_block_ratio', 0.25)     # /slip_ratio at or above this (or traction_loss) = slipping / stalled
        self.declare_parameter('slip_hold_s', 3.0)           # refuse corrections for this long after the last bad slip sample
        self.slip_limit = float(self.get_parameter('slip_block_ratio').value)
        self.slip_hold = float(self.get_parameter('slip_hold_s').value)
        self.last_slip_bad_t = None
        self.pose = None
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
        self.create_subscription(PoseStamped, '/pose', self.pose_cb, 10)
        self.create_subscription(SlipRatio, '/slip_ratio', self.slip_cb, 10)
        self.corr_pub = self.create_publisher(CheckpointCorrection, '/checkpoint_correction', 10)
        self.last_corrected_id = None

    def pose_cb(self, msg: PoseStamped):
        self.pose = msg.pose.position

    def slip_cb(self, msg: SlipRatio):
        if slip_is_bad(msg.ratio, msg.traction_loss, self.slip_limit):
            self.last_slip_bad_t = self.get_clock().now().nanoseconds * 1e-9

    def qr_callback(self, msg: QRDetection):
        tag = msg.tag_id.strip()
        matched_id = None
        target_coords = None

        for cid, info in self.checkpoints.items():
            if info.get('tag_id') == tag:
                matched_id = cid
                target_coords = (info['x'], info['y'])
                break

        if matched_id is not None and self.pose is not None:
            gap = math.hypot(self.pose.x - target_coords[0], self.pose.y - target_coords[1])
            if gap > self.gate:
                return   # tag seen from too far away: ignore, do not teleport the estimate
            now = self.get_clock().now().nanoseconds * 1e-9
            if slip_blocks_correction(self.last_slip_bad_t, now, self.slip_hold):
                self.get_logger().warn(f'Correction for Checkpoint {matched_id} ({tag}) refused: wheels slipping or stalled '
                                       f'{now - self.last_slip_bad_t:.1f} s ago (/slip_ratio); the estimate is not trusted to be near the tag')
                return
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
