#!/usr/bin/env python3
"""Read offset-corrected MANUS wrist poses and emit Cartesian JSON targets only."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation


def forward_axes(xy):
    """Rows are the task frame's forward, left and up in tracking coordinates."""
    v = np.asarray(xy, dtype=float)
    if v.shape != (2,) or not np.isfinite(v).all() or np.linalg.norm(v) < 1e-9:
        raise ValueError("Invalid horizontal forward vector")
    x, y = v / np.linalg.norm(v)
    return np.array([[x, y, 0.], [-y, x, 0.], [0., 0., 1.]])


def map_pose(p, r, p0, r0, goal0_p, goal0_r, axes):
    """Map a displacement from the human reference to a robot/task reference."""
    return goal0_p + axes @ (p - p0), axes @ r @ r0.T @ axes.T @ goal0_r


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--relative", action="store_true", help="First valid pose of each wrist becomes its zero.")
    parser.add_argument("--forward-xy", nargs=2, type=float, default=(1., 0.), metavar=("X", "Y"))
    args = parser.parse_args()
    axes = forward_axes(args.forward_xy)

    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2"))
    from receive_gloves import glove_ids, wrist_node
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from manus_ros2_msgs.msg import ManusGlove

    ids = glove_ids()
    rclpy.init()
    node = rclpy.create_node("manus_wrist_pose_json")
    origins = {}

    def on_frame(msg):
        side = ids.get(msg.glove_id & 0xffffffff)
        if side is None:
            return
        try:
            w = wrist_node(msg).pose
            p = np.array([w.position.x, w.position.y, w.position.z])
            q = np.array([w.orientation.x, w.orientation.y, w.orientation.z, w.orientation.w])
            if not np.isfinite(p).all() or not np.isfinite(q).all() or np.linalg.norm(q) < 1e-9:
                return
            r = Rotation.from_quat(q).as_matrix()
            if args.relative:
                p0, r0 = origins.setdefault(side, (p.copy(), r.copy()))
                p, r = map_pose(p, r, p0, r0, np.zeros(3), np.eye(3), axes)
            else:
                p, r = axes @ p, axes @ r
            print(json.dumps({"side": side, "kind": "wrist",
                              "position_m": p.tolist(),
                              "orientation_xyzw": Rotation.from_matrix(r).as_quat().tolist()}),
                  flush=True)
        except ValueError as err:
            node.get_logger().warning(f"{side}: {err}")

    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    for i in range(2):
        node.create_subscription(ManusGlove, f"/manus_glove_{i}", on_frame, qos)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
