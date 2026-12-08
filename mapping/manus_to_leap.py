#!/usr/bin/env python3
"""Read-only MANUS mapping probe. Emits JSON; never commands a robot."""
import argparse
import ast
import contextlib
import hashlib
import json
import os
import queue
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

HOME = Path.home()
OLD = Path(os.environ.get("PIVLA_RETARGET_ROOT", HOME / "teleop/PiVLA-feat-object-center-correction/retargeting")).expanduser().resolve()
SRC = OLD / "ws_ros2/src/retargeting_benchmark/src"
RX = Path(__file__).resolve().parents[1] / "ros2/receive_gloves.py"
PAIRS = (("world", "thumb_tip_center"),) + tuple(
    ("wrist", n) for n in ("thumb_tip_center", "finger1_tip_center", "finger2_tip_center", "finger3_tip_center")
) + tuple(("thumb_tip_center", f"finger{i}_tip_center") for i in range(1, 4)) + tuple(
    (n+"_lower", n) for n in ("thumb_tip_center", "finger1_tip_center", "finger2_tip_center", "finger3_tip_center")
)
TIP = np.array([4, 8, 12, 16])
NAMES = [f"joint_{i}" for i in range(16)]
Q0 = np.array([.136437467, -.023117591, -.242686351, -2.123646994,
               -.049686027, 2.112300516, 2.268011716] + [0,.1,.1,.1]*4)
SIDES = ("right", "left")

def load_pi():
    # Execute only the known reference-builder portion, never the old hardware entry.
    entry = SRC / "robot_teleoperation.py"
    text = entry.read_bytes()
    if hashlib.sha256(text).hexdigest() != "3ba1fb48a3efbf78a3f7a36b65c5bab88ac6125e81102804dafd3268220d9a06":
        raise RuntimeError("旧 robot_teleoperation.py 与已核对的源码不同，未加载。")
    op = SRC / "retarget_optimizer.py"
    if hashlib.sha256(op.read_bytes()).hexdigest() != "42c4dad07cf6e2773b5d4b5b7f79e25857df158ee10c03ead7adf52ab68b23cd":
        raise RuntimeError("旧 retarget_optimizer.py 与已核对的源码不同，未加载。")
    sys.path.insert(0, str(SRC))
    from robot_adaptor import RobotAdaptor
    from robot_pinocchio import RobotPinocchio
    from retarget_optimizer import VectorWristJointOptimizer
    from sklearn.preprocessing import normalize
    from utils.utils_calc import transformPositions, quatXYZW2WXYZ, sciR
    tree = ast.parse(text, filename=str(entry))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "RobotTeleoperation")
    fn = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "hand_retarget")
    branch = next(n for n in fn.body if isinstance(n, ast.If) and ast.unparse(n.test) == "self.hand_type == 'leap'")
    branch.orelse = []
    fn.body = [n for n in fn.body[:fn.body.index(branch)] if not
               (isinstance(n, ast.Expr) and isinstance(n.value, ast.Constant))]
    fn.body += [branch, ast.Return(ast.Name("ref_values", ast.Load()))]
    sigmoid = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "sigmoid")
    code = compile(ast.fix_missing_locations(ast.Module(body=[sigmoid, fn], type_ignores=[])), str(entry), "exec")
    ns = dict(np=np, normalize=normalize, transformPositions=transformPositions,
              quatXYZW2WXYZ=quatXYZW2WXYZ, sciR=sciR, MANO_FINGERTIP_INDEX=[4,8,12,16,20])
    exec(code, ns)
    return RobotAdaptor, RobotPinocchio, VectorWristJointOptimizer, ns["hand_retarget"]

def palm(markers, mirrored=False):
    x = markers[5] - markers[4]
    n = np.linalg.norm(x)
    if n < 1e-6:
        raise ValueError("中指末节方向无效")
    x = x/n
    y = markers[3]-markers[7]
    y -= (x@y)*x
    n = np.linalg.norm(y)
    if n < 1e-6:
        raise ValueError("手掌横轴无效；张开手再取参考")
    y /= n
    return np.column_stack((x, y, np.cross(x,y)*(-1 if mirrored else 1)))

class Reference:
    def __init__(self, model_path, api):
        adaptor_cls, model_cls, opt_cls, self.build = api
        self.model = model_cls(str(model_path.resolve(strict=True)), "urdf")
        self.adaptor = adaptor_cls(self.model, [f"panda_joint{i+1}" for i in range(7)] + NAMES, [])
        self.opt = opt_cls(self.adaptor, {
            "origin_links_name": [p[0] for p in PAIRS],
            "task_links_name": [p[1] for p in PAIRS],
            "wrist_link_name": "wrist",
        }, {"huber_delta": .02, "opt_ftol_abs": 1e-5, "opt_maxtime": .05})
        # Fix all seven old Franka variables at their initial values, exactly;
        # the separate live wrist stream does not enter this optimizer.
        self.opt.opt.set_lower_bounds(np.r_[Q0[:7], self.opt.joint_limits[7:,0]-.001])
        self.opt.opt.set_upper_bounds(np.r_[Q0[:7], self.opt.joint_limits[7:,1]+.001])
        self.model.compute_forward_kinematics(self.adaptor.forward_qpos(Q0))
        self.wrist = self.model.get_frame_pose("wrist").copy()
        tips = [PAIRS[i][1] for i in range(1,5)]
        get = lambda name: ((self.model.get_frame_pose(name)[:3,3] - self.wrist[:3,3])
                            @ self.wrist[:3,:3])
        self.template = np.stack([get(name) for tip in tips for name in (tip+"_lower",tip)])
        # Build the anatomical frame with wrist-to-middle as forward.
        neutral = self.template.copy()
        neutral[4] = 0.
        self.basis = palm(neutral)
        self.state = SimpleNamespace(hand_type="leap", ablation_option=0,
                                     qpos_init=Q0.copy(), qpos_last=Q0.copy())

    def solve(self, points):
        kps = np.zeros((21,3))
        kps[TIP-1], kps[TIP] = points[::2], points[1::2]
        refs = self.build(self.state, kps, self.wrist)
        q = np.asarray(self.opt.retarget(refs, arm_qpos=Q0[:7].copy()), dtype=np.float64)
        if q.shape != (23,) or not np.isfinite(q).all() or not np.allclose(q[:7], Q0[:7], atol=2e-6):
            raise RuntimeError("原求解器输出无效，或固定臂关节被改动。")
        self.state.qpos_last = np.clip(q, self.opt.opt.get_lower_bounds(), self.opt.opt.get_upper_bounds())
        self.state.qpos_last[:7] = Q0[:7]
        return q[7:].copy()

def read_frame(row, now):
    t, p, quat, markers = row
    p, quat, markers = (np.asarray(v, dtype=float) for v in (p, quat, markers))
    if (p.shape != (3,) or quat.shape != (4,) or markers.shape != (8,3)
        or not all(np.isfinite(v).all() for v in (p, quat, markers))
        or not 0 <= now-float(t) <= .35 or np.linalg.norm(quat) < .5):
        raise ValueError("无效或过期 MANUS 数据")
    r = Rotation.from_quat(quat).as_matrix()
    return float(t), p, r, (markers-p) @ r

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--urdf", type=Path, default=OLD/"ws_ros2/src/my_robot_description/urdf/panda_leap_paxini.urdf")
    args = parser.parse_args()
    with contextlib.redirect_stdout(sys.stderr):
        api = load_pi()
        refs = {s: Reference(args.urdf, api) for s in SIDES}
        for ref in refs.values():
            q = ref.solve(ref.template)
            if q.size != 16:
                raise RuntimeError("不是 16 个 LEAP 关节")
            ref.state.qpos_last = Q0.copy()
    if args.check:
        print("离线检查通过：两侧各 16 个关节，旧目标构造和旧 SLSQP 可运行；未打开硬件或仿真。")
        return

    output_lock = threading.Lock()
    def emit(obj):
        with output_lock:
            print(json.dumps(obj, ensure_ascii=False), flush=True)
    pending = queue.Queue(maxsize=1)
    stop = threading.Event()
    def worker():
        while not stop.is_set():
            try:
                batch = pending.get(timeout=.1)
            except queue.Empty:
                continue
            for side, (stamp, markers) in batch.items():
                try:
                    start = time.monotonic()
                    desired = markers @ align[side] @ refs[side].basis.T * 1.5
                    q = refs[side].solve(desired)
                    emit({"side":side, "kind":"fingers", "t_input":stamp, "solver_ms":1000*(time.monotonic()-start),
                          "joint_names":NAMES, "q_rad":q.tolist(), "convention":"PiVLA_canonical_LEAP"})
                except Exception as e:
                    print(f"{side} 手指求解失败：{type(e).__name__}: {e!r}", file=sys.stderr, flush=True)

    align, last = {}, {}
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        try:
            sock.bind(("127.0.0.1",18444))
        except OSError as exc:
            raise SystemExit(f"无法监听 18444：{exc}。请先退出正在用这个端口的仿真或预览。")
        sock.settimeout(.2)
        child = subprocess.Popen(["/usr/bin/python3","-B",str(RX)], stdout=sys.stderr)
        thread = None
        try:
            with open("/dev/tty") as tty:
                print("双手自然张开；按回车取手掌朝向参考。Ctrl+C 退出。", file=sys.stderr, flush=True)
                if not tty.readline():
                    return
            armed = time.monotonic()
            deadline = armed + 8
            while True:
                try:
                    data = json.loads(sock.recv(65535))
                except (socket.timeout, ValueError):
                    data = {}
                now = time.monotonic()
                if child.poll() is not None:
                    raise RuntimeError("MANUS 接收器退出，请看前面的 ROS 报错。")
                batch = {}
                for side in SIDES:
                    try:
                        t,p,r,m = read_frame(data[side],now)
                        if t <= max(armed,last.get(side,armed)):
                            continue
                        if side not in align:
                            neutral = m.copy()
                            neutral[4] = 0.
                            align[side] = palm(neutral, mirrored=(side=="left"))
                        last[side] = t
                    except (ValueError, TypeError, KeyError):
                        continue
                    batch[side] = t,m
                if thread is None and align:
                    thread = threading.Thread(target=worker, daemon=True)
                    thread.start()
                if batch:
                    try:
                        prior = pending.get_nowait()
                    except queue.Empty:
                        prior = {}
                    prior.update(batch)
                    pending.put_nowait(prior)
                if now > deadline and len(align) < 2:
                    raise RuntimeError("未收到两只手套的有效骨架；请确认 MANUS 发布器和左右手。")
        finally:
            stop.set()
            if child.poll() is None:
                child.terminate()
            try:
                child.wait(timeout=2)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
            if thread is not None:
                thread.join(timeout=.3)

if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (ModuleNotFoundError, RuntimeError, FileNotFoundError) as exc:
        raise SystemExit(f"未启动或未通过检查：{exc}") from None
