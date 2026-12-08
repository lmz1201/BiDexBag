"""Read-only ROS subscriber. Forward the latest skeletons over local UDP."""
import json
import os
import socket
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from manus_ros2_msgs.msg import ManusGlove

def glove_ids():
    ids = {side: int(os.environ[f"MANUS_{side.upper()}_GLOVE_ID"], 0) for side in ("left", "right")}
    if ids["left"] == ids["right"] or any(not 0 <= v <= 0xffffffff for v in ids.values()):
        raise ValueError("左右手套 ID 必须不同且为 uint32")
    return {number: side for side, number in ids.items()}


def wrist_node(msg):
    nodes = msg.raw_nodes
    wrist = next((n for n in nodes if "wrist" in n.joint_type.lower()), None)
    if wrist is None:
        roots = [n for n in nodes if n.chain_type.lower() == "hand"
                 and n.joint_type.lower() == "invalid"]
        if len(roots) != 1:
            raise ValueError(f"无法确定腕部：Hand/Invalid 候选数 {len(roots)}")
        wrist = roots[0]
    return wrist


def frame(msg):
    wrist = wrist_node(msg)
    nodes = msg.raw_nodes
    parents = {n.node_id: n for n in nodes}

    def xyz(n):
        p = n.pose.position
        return [p.x, p.y, p.z]

    landmarks = []
    for finger in ("thumb", "index", "middle", "ring"):
        tip = next((n for n in nodes if finger in n.chain_type.lower()
                    and "tip" in n.joint_type.lower()), None)
        if tip is None or tip.parent_node_id not in parents:
            raise ValueError("missing tip or parent: " + finger)
        landmarks.extend([xyz(parents[tip.parent_node_id]), xyz(tip)])
    q = wrist.pose.orientation
    return [time.monotonic(), xyz(wrist), [q.x, q.y, q.z, q.w], landmarks]


def main():
    gloves = glove_ids()
    rclpy.init()
    node = Node("manus_dual_sim_input")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    state = {}
    errors = {}

    def update(msg):
        side = gloves.get(msg.glove_id & 0xffffffff)
        if not side:
            return
        try:
            state[side] = frame(msg)
            errors.pop(side, None)
        except ValueError as exc:
            state.pop(side, None)
            if errors.get(side) != str(exc):
                print(f"\n{side}: {exc}", flush=True)
                errors[side] = str(exc)

    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    for i in range(2):
        node.create_subscription(ManusGlove, f"/manus_glove_{i}", update, qos)
    node.create_timer(1.0 / 60.0, lambda: sock.sendto(json.dumps(state).encode(), ("127.0.0.1", 18444)))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        sock.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
