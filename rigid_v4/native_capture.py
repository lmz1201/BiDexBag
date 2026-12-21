import json
import select
import time
import numpy as np
from scipy.spatial.transform import Rotation


def capture(sock, sides, sample):
    start = time.monotonic()
    frames = []
    frame_times = []
    last = None
    reason = "等待双手数据，请检查 ROS 发布、OSC 和 Tracker 绑定"
    while time.monotonic() - start < 6:
        if not select.select([sock], [], [], 0.15)[0]:
            continue
        packet = json.loads(sock.recv(65535))
        try:
            stamps = tuple(packet[s][0] for s in sides)
            if min(stamps) < start or (last and any(a <= b for a,b in zip(stamps,last))):
                continue
            pair = [sample(packet, s) for s in sides]
        except (KeyError, ValueError) as e:
            reason = str(e)
            continue
        last = stamps
        frames.append(pair)
        frame_times.append(min(stamps))
        # Keep the sample just before the 0.56 s boundary as well.
        while len(frame_times) > 1 and frame_times[-1] - frame_times[1] >= 0.56:
            frame_times.pop(0)
            frames.pop(0)
        if len(frames) < 15 or frame_times[-1] - frame_times[0] < 0.56:
            continue
        result = []
        for hand in zip(*frames):
            p, r, k = map(np.array, zip(*hand))
            center = np.median(p, axis=0)
            rot = Rotation.from_matrix(r)
            mean_rot = rot.mean()
            if (np.max(np.linalg.norm(p - center, axis=1)) > 0.015
                    or np.max((rot * mean_rot.inv()).magnitude()) > np.deg2rad(8)):
                reason = "请保持双手静止"
                break
            result.append((center, mean_rot.as_matrix(), np.median(k, axis=0)))
        if len(result) == 2:
            return result
    raise ValueError(reason)


def direction(reference, end):
    right = end[0][0] - reference[0][0]
    if np.linalg.norm(end[1][0] - reference[1][0]) > 0.06:
        raise ValueError("左腕发生移动，请固定左手并检查左右绑定")
    if not 0.09 <= np.linalg.norm(right) <= 0.40:
        raise ValueError("右腕位移应在 9–40 cm，检查腕节点是否随 Tracker 平移")
    return right / np.linalg.norm(right)


