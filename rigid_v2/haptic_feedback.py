import math
import os
import socket
import struct
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from manus_ros2_msgs.msg import ManusGlove, ManusVibrationCommand

FRAME = struct.Struct("!d10f")
IDS = {int(os.environ[f"MANUS_{side}_GLOVE_ID"], 0): i for i, side in enumerate(("RIGHT", "LEFT"))}
if len(IDS) != 2:
    raise ValueError("Distinct glove IDs required")

def main():
    low = float(os.getenv("BAG_TOUCH_N","0.25"))
    high = float(os.getenv("BAG_FULL_N","5"))
    cap = float(os.getenv("BAG_VIB_MAX","0.6"))
    if os.getenv("V2_TOUCH","torque")!="direct": low,high=0.,1.
    if not (0 <= low < high and math.isfinite(high) and 0 < cap <= 1):
        raise ValueError("需要 0 <= BAG_TOUCH_N < BAG_FULL_N，且 0 < BAG_VIB_MAX <= 1")
    parent_pid = os.getppid()
    sock = socket.socket(fileno=int(sys.argv[1]))
    sock.setblocking(False)
    rclpy.init(args=[])
    node = rclpy.create_node("bag_finger_feedback")
    pubs = []
    state = {}
    def update(index,msg):
        state[index] = (IDS.get(msg.glove_id & 0xffffffff),time.monotonic())
    for i in range(2):
        base = f"/manus_glove_{i}"
        node.create_subscription(ManusGlove,base,lambda m,i=i:update(i,m),qos_profile_sensor_data)
        pubs.append(node.create_publisher(ManusVibrationCommand,base+"/vibration_cmd",1))
    def emit(pub,values):
        msg = ManusVibrationCommand()
        msg.intensities = values
        pub.publish(msg)
    stamp = 0.
    forces = (0.,)*10
    last = 0.
    try:
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.005)
            while True:
                try:
                    raw = sock.recv(256)
                except BlockingIOError:
                    break
                if raw == b"end":
                    return
                if len(raw) == FRAME.size:
                    stamp,*forces = FRAME.unpack(raw)
            now = time.monotonic()
            if now-last < .02:
                continue
            last = now
            for i,pub in enumerate(pubs):
                side, seen = state.get(i,(None,0.))
                values = [0.]*5
                if side is not None and now-seen < .2 and 0 <= now-stamp < .15:
                    for f in range(4):
                        v = forces[5*side+f]
                        if math.isfinite(v):
                            values[f] = cap*min(1.,max(0.,(v-low)/(high-low)))
                emit(pub,values)
            if os.getppid() != parent_pid or parent_pid == 1:
                return
    finally:
        if rclpy.ok():
            for pub in pubs:
                emit(pub,[0.]*5)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        sock.close()

if __name__ == "__main__":
    main()
