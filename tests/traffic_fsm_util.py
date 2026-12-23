"""Helpers for the traffic sign / signal FSM tests: a module node, a LiDAR pole in /obstacle_list and camera reads (bearing only)."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_msgs.msg import QRDetection  # noqa: E402
from igvc_planning.task_state_machine_node import TaskStateMachineNode, CompetitionState  # noqa: E402,F401


def make_node():
    import rclpy
    if not rclpy.ok():
        rclpy.init(args=[])
    return TaskStateMachineNode()


def close(n):
    import rclpy
    n.destroy_node()
    rclpy.shutdown()


def pole(n, rng=None, lat=0.0, width=0.06):
    """A fresh /obstacle_list with one pole at base_link range `rng` (None = no pole at all)."""
    lx = float(n.get_parameter('lidar_x').value)
    obs = [] if rng is None else [(float(rng) ** 2 - lat ** 2) ** 0.5 - lx, lat, width / 2.0]
    n._pole_obs = (n.get_clock().now().nanoseconds * 1e-9, [tuple(obs)] if obs else [])


def read(n, tag, x=1.0, y=0.0, times=1):
    """Camera read: (x, y) is a ray through the image column; only atan2(y, x) (the bearing) is used."""
    for _ in range(times):
        m = QRDetection(); m.tag_id = tag; m.x = float(x); m.y = float(y)
        n.qr_cb(m)


def reset(n):
    from sensor_msgs.msg import Imu
    n.imu_cb(Imu())                   # fake live IMU: the FSM does not run without one (require_imu)
    n.state = CompetitionState.NAVIGATE
    n.reset_traffic()
    n._set_cap('sign', 0.0)
    pole(n, None)
