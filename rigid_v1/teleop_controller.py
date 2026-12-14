"""PiVLA fingers + MANUS wrist goals for the apple/bag MuJoCo simulation only."""
import argparse
import contextlib
import json
import queue
import sys
import threading
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

import simulation_session as bag
from wrist_kalman import load_filters
from kinematics import mj, SIDES, JOINTS, ARM_IDX, FINGER_IDX, unit

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "mapping"))
from manus_to_leap import OLD, NAMES, Q0, PAIRS, Reference, load_pi, palm

SCENE = Path(__file__).resolve().parent / "model/teleop_scene.xml"
URDF = OLD / "ws_ros2/src/my_robot_description/urdf/panda_leap_paxini.urdf"


def hand_frame(chains, pos, mirrored=False):
    # chains are thumb, index, middle, ring; use joint centres in the neutral pose.
    x = unit(pos[chains[2][-1]] - pos[chains[2][0]])
    a = pos[chains[1][0]] - pos[chains[3][0]]
    y = unit(a - x * (a @ x))
    return np.column_stack((x, y, np.cross(x, y) * (-1 if mirrored else 1)))


def old_layout(ref, urdf):
    root = ET.parse(urdf).getroot()
    joints = {j.find("child").attrib["link"]: j for j in root.findall("joint")}
    names = set(NAMES)
    chains = []
    for _, tip in PAIRS[1:5]:
        chain = []
        while tip in joints:
            j = joints[tip]
            n = j.attrib["name"]
            if n in names:
                if j.attrib["type"] != "revolute":
                    raise ValueError(f"{n} 不是单自由度转动关节")
                chain.append(n)
            tip = j.find("parent").attrib["link"]
        chains.append(chain[::-1])
    validate_chains(chains, names)
    q = Q0.copy()
    q[7:] = 0.0
    ref.model.compute_forward_kinematics(ref.adaptor.forward_qpos(q))
    pos, axes = {}, {}
    for j in joints.values():
        n = j.attrib["name"]
        if n not in names:
            continue
        a = j.find("axis")
        if a is None or "xyz" not in a.attrib:
            raise ValueError(f"{n} 没有明确的 URDF 关节轴")
        pose = ref.model.get_frame_pose(n)
        pos[n] = pose[:3, 3].copy()
        axes[n] = pose[:3, :3] @ unit(np.array(a.attrib["xyz"].split(), dtype=float))
    return chains, angles_in_frame(axes, hand_frame(chains, pos))


def angles_in_frame(axes, frame):
    # Rotation axes are pseudovectors: the extra sign is required for reflection.
    return {n: np.linalg.det(frame) * (axis @ frame) for n, axis in axes.items()}


def validate_chains(chains, names):
    if [len(c) for c in chains] != [4] * 4 or {n for c in chains for n in c} != set(names):
        raise ValueError(f"无法确认四根手指各四个独立关节：{chains}")


def mapping(full, side, old):
    m = full.m
    prefix = side[0]
    names = [f"{prefix}_j{i}" for i in range(16)]
    qidx = {n: JOINTS.index(n) for n in names}
    jid = {n: m.joint(n).id for n in names}
    if any(m.jnt_type[j] != mj.mjtJoint.mjJNT_HINGE or not m.jnt_limited[j]
           or abs(m.qpos0[m.jnt_qposadr[j]]) > 1e-9 for j in jid.values()):
        raise ValueError(f"{side} 不是已知的零位铰链模型")
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, full.ready)
    d.qpos[[m.jnt_qposadr[j] for j in jid.values()]] = 0.
    mj.mj_kinematics(m, d)
    pos = {n: d.xanchor[j].copy() for n, j in jid.items()}
    axes = {n: d.xaxis[j].copy() for n, j in jid.items()}
    byid = {j: n for n, j in jid.items()}
    chains = []
    for suffix in ("thumb_fingertip", "fingertip", "fingertip_2", "fingertip_3"):
        b = m.body(f"{prefix}_{suffix}").id
        chain = []
        while b:
            addr, count = int(m.body_jntadr[b]), int(m.body_jntnum[b])
            chain.extend(byid[j] for j in range(addr, addr+count) if j in byid)
            b = int(m.body_parentid[b])
        chains.append(chain[::-1])
    validate_chains(chains, names)
    dst_axes = angles_in_frame(axes, hand_frame(chains, pos, mirrored=(side == "left")))
    src_chains, src_axes = old
    order, signs, lows, highs, scores = [], [], [], [], []
    for fits, dsts in zip(src_chains, chains):
        for src, dst in zip(fits, dsts):
            score = float(src_axes[src] @ dst_axes[dst])
            if not np.isfinite(score) or abs(score) < .90:
                raise ValueError(f"{side} 关节轴对不上：{src} → {dst}，点积 {score:.3f}，未启动")
            j = jid[dst]
            a = full.ctrl[qidx[dst]]
            kp = m.actuator_gainprm[a, 0]
            if (m.actuator_gaintype[a] != mj.mjtGain.mjGAIN_FIXED
                or m.actuator_biastype[a] != mj.mjtBias.mjBIAS_AFFINE
                or not np.isclose(m.actuator_gear[a, 0], 1.)
                or kp <= 0 or not np.isclose(m.actuator_biasprm[a, 1], -kp)):
                raise ValueError(f"{dst} 执行器非预期的位置伺服")
            jlo, jhi = m.jnt_range[j]
            clo, chi = m.actuator_ctrlrange[a]
            lo, hi = max(jlo, clo), min(jhi, chi)
            if not lo < hi:
                raise ValueError(f"{dst} 的关节与执行器范围不相交")
            order.append((int(dst.split("_j")[-1]), NAMES.index(src)))
            signs.append(1. if score > 0 else -1.)
            lows.append(lo)
            highs.append(hi)
            scores.append(abs(score))
    tables = np.argsort([d for d, _ in order])
    columns = np.array([src for _, src in order])[tables]
    signs, lo, hi = [np.array(v)[tables] for v in (signs, lows, highs)]
    print(f"{side}（按 {prefix}_j0…15）："
          f"{' '.join(f'{s:+.0f}×joint_{n}' for n,s in zip(columns,signs))}；"
          f"最小轴方向一致度 {min(scores):.3f}", flush=True)
    return columns, signs, lo, hi


class StableReference(Reference):
    def solve(self, points):
        # NLopt enforces exact bounds on the seven unused Franka joints.
        seed = np.asarray(self.state.qpos_last, dtype=np.float64).copy()
        seed = np.clip(seed, self.opt.opt.get_lower_bounds(), self.opt.opt.get_upper_bounds())
        seed[:7] = Q0[:7]
        self.state.qpos_last = seed
        out = super().solve(points)
        self.state.qpos_last = self.state.qpos_last.astype(np.float64)
        self.state.qpos_last[:7] = Q0[:7]
        return out


def build(full, urdf):
    with contextlib.redirect_stdout(sys.stderr):
        api = load_pi()
        models = {s: StableReference(urdf, api) for s in SIDES}
        old = old_layout(models["right"], urdf)
    remaps = {s: mapping(full, s, old) for s in SIDES}
    for s in SIDES:
        ref = models[s]
        for _ in range(3):
            test = ref.solve(ref.template)
        if test.shape != (16,) or not np.isfinite(test).all():
            raise ValueError(f"{s} PiVLA 离线测试失败")
        ref.state.qpos_last = Q0.copy()
    return models, remaps


def newest(q, msg):
    try:
        q.get_nowait()
    except queue.Empty:
        pass
    q.put_nowait(msg)


def make_tracker(models, remaps):
    def track(f, viewer, sock, axes, reads, q, feedback):
        if q.shape != (44,) or not np.isfinite(q).all():
            raise ValueError("接管初始目标含 NaN/Inf，未写入仿真")
        last_good = q.copy()
        reported_bad = set()
        wrist_mm = [0., 0.]
        dbg_at = time.monotonic()
        dbg_left = 8
        wrist_filters = load_filters()
        import os
        arm_speed_deg = float(os.environ.get("UR5_TARGET_SPEED_DEG_S", "180"))
        if not np.isfinite(arm_speed_deg) or arm_speed_deg <= 0:
            raise ValueError("UR5_TARGET_SPEED_DEG_S 必须是有限正数")
        # 顺序与 ARM_IDX 一致：肩转、肩抬、肘、腕1、腕2、腕3。
        # 未指定六个数时，沿用原先的统一限速。
        raw_speeds = os.environ.get("UR5_JOINT_SPEEDS_DEG_S")
        if raw_speeds is None:
            joint_speeds_deg = np.full(6, arm_speed_deg)
        else:
            try:
                joint_speeds_deg = np.array(
                    [float(x.strip()) for x in raw_speeds.split(",")],
                    dtype=float,
                )
            except ValueError:
                raise ValueError("UR5_JOINT_SPEEDS_DEG_S 应为 6 个逗号分隔的数字") from None
            if (joint_speeds_deg.shape != (6,)
                    or not np.isfinite(joint_speeds_deg).all()
                    or np.any(joint_speeds_deg <= 0)):
                raise ValueError("UR5_JOINT_SPEEDS_DEG_S 必须有 6 个有限正数")
        arm_speed = np.deg2rad(joint_speeds_deg)
        arm_stamp = {}
        arm_hits = {}
        arm_log_time = {}
        print("UR5 目标限速 J1→J6 (°/s)：", joint_speeds_deg.tolist(), flush=True)
        f.kin.fk(q)
        wrists = [(reading[0].copy(), reading[1].copy(), f.kin.pose(i))
                  for i, reading in enumerate(reads)]
        align = {}
        for s, rd in zip(SIDES, reads):
            neutral = rd[2].copy()
            neutral[4] = 0.
            align[s] = palm(neutral, mirrored=(s == "left"))
        accepted = set()
        jobs = {s: queue.Queue(1) for s in SIDES}
        results = {s: queue.Queue(1) for s in SIDES}
        stop = threading.Event()

        def worker(s):
            ref = models[s]
            col, sign, lo, hi = remaps[s]
            while not stop.is_set():
                try:
                    st, markers = jobs[s].get(timeout=.1)
                except queue.Empty:
                    continue
                try:
                    desired = markers @ align[s] @ ref.basis.T * 1.5
                    raw = ref.solve(desired)
                    out = np.clip(sign * raw[col], lo, hi)
                    if out.shape != (16,) or not np.isfinite(out).all():
                        raise ValueError("手指映射输出有 NaN/Inf")
                    newest(results[s], (st, out, None))
                except Exception as ex:
                    newest(results[s], (st, None, f'{type(ex).__name__}: {ex!r}'))

        threads = [threading.Thread(target=worker, args=(s,), daemon=True) for s in SIDES]
        for thread in threads:
            thread.start()
        packet, last, prev = {}, {}, None
        clock = mon_wall = time.monotonic()
        mon_sim = f.d.time
        try:
            while viewer.is_running():
                t = time.monotonic()
                dt = min(.05, max(.002, t-clock))
                clock = t
                for _ in range(32):
                    try:
                        packet = json.loads(sock.recv(65535))
                    except BlockingIOError:
                        break
                    except (ValueError, UnicodeError):
                        continue
                valid, status = [False, False], []
                for i, side in enumerate(SIDES):
                    try:
                        pos, rot, points = bag.sample(packet, side)
                        stamp = float(packet[side][0])
                        if not np.isfinite(stamp) or stamp > time.monotonic():
                            raise ValueError("采样时间戳无效")
                        if stamp > last.get(side, -np.inf):
                            pos, rot = wrist_filters[side].update(stamp, pos, rot)
                            p0, r0, pose = wrists[i]
                            goal = pose.copy()
                            wrist_mm[i] = float(np.linalg.norm(pos-p0))*1000
                            goal[:3, 3] += axes @ (pos-p0)
                            goal[:3, :3] = axes @ rot @ r0.T @ axes.T @ pose[:3, :3]
                            idx = ARM_IDX[i]
                            previous_cmd = q[idx].copy()
                            candidate, ok = bag.arm_track(f.kin, q, i, goal, dt)

                            # 每只手只对新的追踪时间戳更新。断流积累的时间不兑换成大步进。
                            previous_stamp = arm_stamp.get(side)
                            elapsed = .020 if previous_stamp is None else stamp - previous_stamp
                            arm_stamp[side] = stamp
                            allowed = arm_speed * min(.040, max(0., elapsed))

                            if ok and np.isfinite(candidate).all():
                                delta = candidate - previous_cmd
                                applied = np.clip(delta, -allowed, allowed)
                                q[idx] = previous_cmd + applied

                                if np.any(np.abs(delta) > allowed + 1e-9):
                                    j = int(np.argmax(np.abs(delta)))
                                    count, peak, joint, sent = arm_hits.get(side, (0, 0., 0, 0.))
                                    if abs(delta[j]) > abs(peak):
                                        peak, joint, sent = float(delta[j]), j+1, float(applied[j])
                                    arm_hits[side] = (count+1, peak, joint, sent)
                            else:
                                q[idx] = previous_cmd
                                ok = False

                            if t - arm_log_time.get(side, 0.) >= 1.:
                                arm_log_time[side] = t
                                hit = arm_hits.pop(side, None)
                                if hit is not None:
                                    count, peak, joint, sent = hit
                                    print(f"[UR5 限速] {side} 本窗口触发 {count} 帧；"
                                          f"最大一次 J{joint} 请求 {np.degrees(peak):+.1f}°，"
                                          f"实际发送变化 {np.degrees(sent):+.1f}°", flush=True)
                            if not ok:
                                status.append(f"{side} 腕部保持")
                            newest(jobs[side], (stamp, points))
                            last[side] = stamp
                        valid[i] = True
                        try:
                            st, out, err = results[side].get_nowait()
                        except queue.Empty:
                            continue
                        if err is not None:
                            status.append(f"{side} PiVLA：{err}")
                        elif out is not None and time.monotonic()-st <= .35:
                            q[FINGER_IDX[i]] = out
                            if side not in accepted:
                                accepted.add(side)
                                print(f"{side} 已收到 PiVLA 手指目标，有效角度 16 个", flush=True)
                    except (KeyError, TypeError, ValueError) as ex:
                        status.append(f"{side} 保持：{ex}")
                for i, side in enumerate(SIDES):
                    for label, sl in (("手臂", ARM_IDX[i]), ("手指", FINGER_IDX[i])):
                        if not np.isfinite(q[sl]).all():
                            q[sl] = last_good[sl]
                            if (side,label) not in reported_bad:
                                reported_bad.add((side,label))
                                print(f"{side} {label}无效目标已拦截，保持上次有效目标", flush=True)
                        else:
                            last_good[sl] = q[sl]
                steps = 0
                with viewer.lock():
                    physics_start = time.monotonic()
                    for step in range(max(1, round(.02/f.m.opt.timestep))):
                        if step and time.monotonic()-physics_start > .017:
                            break
                        steps += 1
                        bag._apply_direct_tracking_pose(f, q)
                        mj.mj_step(f.m, f.d)
                    feedback.send(f.d, valid)
                    bag._apply_direct_tracking_pose(f, q)
                    mj.mj_kinematics(f.m, f.d)
                viewer.sync()
                msg = "；".join(status) or "PiVLA 手指 + MANUS 腕中心跟踪"
                if msg != prev:
                    print(msg, flush=True)
                    prev = msg
                now = time.monotonic()
                if dbg_left and now >= dbg_at:
                    dbg_left -= 1
                    dbg_at = now + 2.
                    actual = f.d.qpos[f.a]
                    qerr = [round(float(np.degrees(np.max(np.abs(actual[s]-q[s])))), 1)
                            for s in (*ARM_IDX, *FINGER_IDX)]
                    print(f"［复测］腕位置偏离起点 mm 右/左 {np.round(wrist_mm,1)}；"
                          f"本轮物理步数 {steps}；臂右左/指右左目标误差° {qerr}", flush=True)
                if now-mon_wall >= 8:
                    factor = (f.d.time-mon_sim)/(now-mon_wall)
                    if factor < .5:
                        print(f"布袋物理速度为实时的 {factor:.0%}；未跳步。", flush=True)
                    mon_wall, mon_sim = now, f.d.time
                time.sleep(max(0., .02-(now-t)))
        finally:
            stop.set()
            for thread in threads:
                thread.join(timeout=.25)
    return track


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--check-only", action="store_true")
    p.add_argument("--urdf", type=Path, default=URDF)
    args = p.parse_args()
    full = bag.Full(SCENE)
    models, remaps = build(full, args.urdf)
    if args.check_only:
        print("两侧各 16 个关节映射、执行器与 PiVLA 求解检查通过。", flush=True)
    else:
        bag.track_with_feedback = make_tracker(models, remaps)
    sys.argv = [sys.argv[0], "follow"] + (["--check-only"] if args.check_only else [])
    bag.main()


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, ValueError, FileNotFoundError, ModuleNotFoundError, OSError) as exc:
        raise SystemExit(f"未启动或未通过检查：{exc}") from None
