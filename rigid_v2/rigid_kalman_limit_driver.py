import sys
import time
import numpy as np
import bag_pivla_kalman_limit as p

bag, mj = p.bag, p.mj
arm = np.r_[0:6, 22:28]

def motors(f, q):
    if getattr(f, "reset_props", None) and f.reset_props.is_set():
        f.reset_props.clear()
        for a, v, pose in f.props:
            f.d.qpos[a:a+7] = pose
            f.d.qvel[v:v+6] = 0
            f.d.qacc_warmstart[v:v+6] = 0
        mj.mj_forward(f.m, f.d)
    f.d.ctrl[f.ctrl] = q

def physics(f, n):
    m, d = f.m, f.d
    t = d.time
    for _ in range(n):
        mj.mj_step(m, d)
    if (not np.isclose(d.time, t+n*m.opt.timestep, atol=1e-8, rtol=0)
            or not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all()):
        raise RuntimeError("电机版物理状态不稳定，已退出")

def tune(f):
    f.props = []
    for j in range(f.m.njnt):
        if f.m.jnt_type[j] == mj.mjtJoint.mjJNT_FREE:
            a = int(f.m.jnt_qposadr[j])
            v = int(f.m.jnt_dofadr[j])
            f.props.append((a, v, f.master_q[a:a+7].copy()))
    print("原生 44 路位置执行器；R 复位物品数量", len(f.props), flush=True)

def check_arrival(f, goal, phase):
    err = float(np.max(np.abs(f.d.qpos[f.a][arm]-goal[arm])))
    print(f"{phase}：UR5 最大关节误差 {np.degrees(err):.2f}°", flush=True)
    if err > .08:
        raise RuntimeError(f"{phase}未到位，不进入遥操作")

def motor_move(f, view, _start, end):
    start = f.d.qpos[f.a].copy()
    duration = max(.45, .8*np.max(np.abs(end-start))/.65)
    n = max(1, round(.02/f.m.opt.timestep))
    dt = n*f.m.opt.timestep
    count = max(2, int(np.ceil(duration/dt)))
    hold = max(1, int(np.ceil(.5/dt)))
    print("执行器正在驱动双臂进场，请保持双手位置。", flush=True)
    for k in range(1, count+hold+1):
        if not view.is_running():
            raise EOFError
        tick = time.monotonic()
        t = min(1., k/count)
        with view.lock():
            motors(f, start + (t*t*(3-2*t))*(end-start))
            physics(f, n)
        view.sync()
        time.sleep(max(0., dt-(time.monotonic()-tick)))
    check_arrival(f, end, "电机进场")

bag._apply_direct_tracking_pose = motors
bag._tune_finger_response = tune
bag.Full.move = motor_move

try:
    p.main()
except (RuntimeError, ValueError, OSError) as exc:
    raise SystemExit(str(exc)) from None
