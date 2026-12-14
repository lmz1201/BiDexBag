import argparse
import json
from pathlib import Path
import socket
import sys
import time

from kinematics import *

from calibration import capture,direction

def report_direction(reference, end, phase):
    try:
        return direction(reference, end)
    except ValueError as exc:
        if not str(exc).startswith("右腕位移应在"):
            raise
        cm = 100 * float(np.linalg.norm(end[0][0] - reference[0][0]))
        advice = "移动太少，请多移一些" if cm < 9 else "移动太远，请少移一些"
        raise ValueError(
            f"右腕{phase}：程序测得 {cm:.1f} cm（要求 9–40 cm），{advice}。"
        ) from None

def sample(packet, side):
    stamp,pos,quat,p=packet[side]
    pos,quat,p=map(np.asarray,(pos,quat,p))
    if time.monotonic()-stamp>.35:
        raise ValueError(side+" 输入超时")
    if pos.shape!=(3,) or p.shape!=(8,3) or quat.shape!=(4,) or not all(np.isfinite(a).all() for a in (pos,quat,p)) or np.linalg.norm(quat)<.5 or np.linalg.norm(pos)<1e-6:
        raise ValueError(side+" 骨架无效")
    rot=Rotation.from_quat(quat).as_matrix()
    return pos,rot,(p-pos)@rot

def bend_options(q, start, delta, limits, max_delta):
    return np.clip(q+np.clip(delta,-max_delta,max_delta),limits[:,0],limits[:,1])

def dls(J,err,reg):
    return J.T@np.linalg.solve(J@J.T+(reg**2)*np.eye(len(err)),err)

def basis(points,i):
    x=unit(points[5]-points[4])
    side=points[3]-points[7]
    y=unit(side-x*(x@side))
    # For physically opposite hands, swap anatomical index-to-ring so both
    # equivalent right-handed frames have the same tabletop orientation.
    if i==1: y=-y
    return np.column_stack((x,y,np.cross(x,y)))

class Full:
    def __init__(self,path):
        self.m=mj.MjModel.from_xml_path(str(path))
        self.d=mj.MjData(self.m); self.checkdata=mj.MjData(self.m)
        self.ready=self.m.key("ready").id
        self.settled=self.m.key("ready_bag_settled").id
        mj.mj_resetDataKeyframe(self.m,self.d,self.settled)
        j=np.array([self.m.joint(n).id for n in JOINTS])
        self.a=self.m.jnt_qposadr[j]
        self.v=self.m.jnt_dofadr[j]
        acts={int(self.m.actuator_trnid[i,0]):i for i in range(self.m.nu)
              if self.m.actuator_trntype[i]==mj.mjtTrn.mjTRN_JOINT}
        self.ctrl=np.array([acts[int(k)] for k in j])
        if len(set(self.ctrl))!=44 or any(self.m.actuator_ctrllimited[self.ctrl]==0):
            raise ValueError("无法确认 44 个有限位的关节位置执行器")
        ready=mj.MjData(self.m)
        mj.mj_resetDataKeyframe(self.m,ready,self.ready)
        mj.mj_kinematics(self.m,ready)
        self.kin=Kin(self.m,ready.qpos[self.a])
        self.kin.rebase_check(self.m,ready,self.kin.start)
        self.kin.limits[:,0]=np.maximum(self.kin.limits[:,0],self.m.actuator_ctrlrange[self.ctrl,0])
        self.kin.limits[:,1]=np.minimum(self.kin.limits[:,1],self.m.actuator_ctrlrange[self.ctrl,1])
        self.robot_bodies={b for b in range(1,self.m.nbody) if self.m.body(b).name.startswith(("arm_0_","arm_1_","r_","l_"))}
        self.tags=[self.m.body(b).name for b in range(self.m.nbody)]
        self.master_q=self.d.qpos.copy()
        self.gap_pairs=[]
        for side in "rl":
            for a,b in (("fingertip","fingertip_2"),("fingertip_2","fingertip_3")):
                A,B=(np.flatnonzero(self.m.geom_bodyid==self.m.body(f"{side}_{n}").id) for n in (a,b))
                self.gap_pairs.append([(int(i),int(j)) for i in A for j in B])

    def set(self,q,kinematic=False):
        self.d.qpos[self.a]=q
        self.d.qvel[self.v]=0
        self.d.ctrl[self.ctrl]=q
        if kinematic: mj.mj_kinematics(self.m,self.d)
        else: mj.mj_forward(self.m,self.d)

    def command(self,q):
        self.d.ctrl[self.ctrl]=q

    def reject(self,q):
        if not np.isfinite(q).all() or np.any(q < self.kin.limits[:,0]-1e-8) or np.any(q > self.kin.limits[:,1]+1e-8):
            return "关节/执行器超限"
        c=self.checkdata
        c.qpos[:]=self.master_q
        c.qvel[:]=0
        c.qpos[self.a]=q
        c.ctrl[self.ctrl]=q
        mj.mj_forward(self.m,c)
        for hit in c.contact:
            if hit.dist>=-.002:
                continue
            bs=[int(self.m.geom_bodyid[g]) if g>=0 else -1 for g in hit.geom]
            if any(b in self.robot_bodies for b in bs):
                names=[(self.m.geom(g).name or self.tags[b]) if g>=0 else "flex" for g,b in zip(hit.geom,bs)]
                return f"{' / '.join(names)} 穿透 {-1000*hit.dist:.1f} mm"
        return ""

    def finger_gap(self,q):
        d=self.checkdata
        d.qpos[:]=self.master_q
        d.qpos[self.a]=q
        mj.mj_kinematics(self.m,d)
        return [min(mj.mj_geomDistance(self.m,d,i,j,.1,None) for i,j in pair) for pair in self.gap_pairs]

    def path(self,a,b):
        n=max(2,int(np.ceil(np.max(np.abs(b-a))/.02))+1)
        for t in np.linspace(0,1,n):
            error=self.reject(a+t*(b-a))
            if error: return error
        return ""

    def move(self,viewer,a,b):
        duration=max(.9,1.6*np.max(np.abs(b-a))/.65)
        for t in np.linspace(0,1,int(duration*35)+2):
            if not viewer.is_running(): raise EOFError
            with viewer.lock():
                self.set(a+(t*t*(3-2*t))*(b-a),kinematic=t<1)
            viewer.sync()
            time.sleep(1/35)

def stats(k,q):
    k.fk(q)
    p=[k.pose(i) for i in range(2)]
    d=p[1][:3,3]-p[0][:3,3]
    var=np.diag([1.,-1.,1.])
    e={part:float(np.linalg.norm(var@k.body(f"arm_0_{part}_link")[0]-k.body(f"arm_1_{part}_link")[0]))
       for part in ("shoulder","upper_arm","forearm","wrist_1","wrist_2","wrist_3")}
    a=[float(np.degrees(Rotation.from_matrix(t[:3,:3]).magnitude())) for t in p]
    return d,e,a

def follow_goal(f,span,park=None):
    from initial_pose import candidate_poses
    k=f.kin
    last="无符合条件的运动学解"
    source=k.start if park is None else park
    for q in candidate_poses(k,source,span):
        d,e,a=stats(k,q)
        if max(abs(d[0]),abs(d[2]),abs(d[1]-span))>.003 or max(a)>4.0:
            last=f"间距/朝向约束未通过；朝向误差 {np.round(a,1)}°"
            continue
        # User wants shoulder/elbow profile mirrored; report and bound all joint-center errors.
        if max(e.values())>.035 or max(e[n] for n in ("shoulder","upper_arm","forearm"))>.018:
            last=f"空间关节镜像残差过大：{max(e.values())*1000:.1f} mm"
            continue
        gaps=f.finger_gap(q)
        if min(gaps)<-.001 or max(gaps)>.006:
            last=f"三指未自然并拢：指尖间隙 mm {np.round(1000*np.array(gaps),1)}"
            continue
        err=f.reject(q) if park is None else f.path(park,q)
        if err:
            last=err
            continue
        return q
    raise ValueError(f"{span*100:.1f} cm 不通过：{last}")

def report(k,q):
    d,e,a=stats(k,q)
    print(f"掌根距离 {100*np.linalg.norm(d):.2f} cm，前后差 {abs(d[0])*1000:.2f} mm，高度差 {abs(d[2])*1000:.2f} mm，朝向偏差 {np.round(a,1)}°")
    print("各关节中心镜像误差 mm:",{n:round(v*1000,1) for n,v in e.items()},flush=True)

def park_for(f,mode):
    if mode=="fixed":
        q=f.kin.start.copy()
        if err:=f.reject(q): raise ValueError("固定模式原包 ready 不通过："+err)
        return q
    for width in (.68,.74,.82,.90):
        try:
            q=follow_goal(f,width)
            print(f"新模式待机目标 {width*100:.0f} cm",flush=True)
            return q
        except ValueError as e:
            print(e,flush=True)
    raise ValueError("朝前朝下的待机位未找到，未启动跟随模式。")

def check_human(pair,axes):
    d=axes@(pair[1][0]-pair[0][0])
    if d[1] <= .04 or (abs(d[0]) > 0.10 or abs(d[2]) > 0.10):
        raise ValueError(f"请两手同高、前后齐平、左手在左（前后差 {100*abs(d[0]):.1f} cm，高低差 {100*abs(d[2]):.1f} cm）")
    for i,(_,rot,p) in enumerate(pair):
        x,n=(axes@rot@basis(p,i))[:,[0,2]].T
        if x[0]<.90 or n[2]<.82:
            raise ValueError(f"{SIDES[i]} 请中指朝前、掌心向下")
        # Tip separation relative to hand size. Require the thumb away from index
        # and index / middle / ring roughly together, allowing natural curvature.
        g=np.linalg.norm(p[1]-p[3])
        middle=unit(p[5]-p[4])
        if (g < .032 or max(np.linalg.norm(p[3]-p[5]),np.linalg.norm(p[5]-p[7])) > .048
            or any(unit(p[j+1]-p[j])@middle<.91 for j in (2,6))):
            raise ValueError(f"{SIDES[i]} 请拇指张开、其余三指并拢伸直")
    return float(np.linalg.norm(d))


# bag-world-z-forward-only-v1
def capture_right_xyz(sock):
    import select
    start = time.monotonic()
    last = start
    points = []
    reason = "等待右腕的新数据，请检查右手 Tracker 和 MANUS 发布"
    while time.monotonic() - start < 3.0:
        if not select.select([sock], [], [], .15)[0]:
            continue
        try:
            frame = json.loads(sock.recv(65535))["right"]
            stamp = float(frame[0])
            pos = np.asarray(frame[1], dtype=float)
            age = time.monotonic() - stamp
            if not 0 <= age <= .35 or stamp <= last:
                continue
            if pos.shape != (3,) or not np.isfinite(pos).all() or np.linalg.norm(pos) < 1e-6:
                reason = "右腕坐标无效，请检查 Tracker"
                continue
        except (OSError, ValueError, KeyError, TypeError, IndexError):
            continue
        if stamp - last > .2:
            points.clear()
        last = stamp
        points.append(pos)
        # right-short-window-v1
        points = points[-9:]
        if len(points) == 9:
            window = np.asarray(points)
            center = np.median(window, axis=0)
            good = window[np.linalg.norm(window - center, axis=1) <= .025]
            if len(good) >= 7:
                drift = np.linalg.norm(np.median(good[-3:], axis=0)
                                       - np.median(good[:3], axis=0))
                if drift <= .020:
                    print(f"右腕采样完成：{len(good)}/9 帧，耗时 {time.monotonic()-start:.2f} 秒。", flush=True)
                    return np.median(good, axis=0)
                reason = f"右腕还在移动：前后半段腕点差 {100*drift:.1f} cm"
            else:
                reason = f"右腕读数波动：9 帧里只有 {len(good)} 帧在 2.5 cm 内"
    raise ValueError(reason)

def world_forward_axes(home, end):
    delta = np.array(end - home, dtype=float)
    delta[2] = 0.
    length = float(np.linalg.norm(delta))
    if not np.isfinite(length) or length < .09:
        raise ValueError(f"右腕水平移动 {100*length:.1f} cm，至少需要 9 cm；请向正前方多推一点。")
    if length > .40:
        print(f"右腕起点 XYZ={home}，终点 XYZ={end}", flush=True)
        raise ValueError(f"右腕水平位移 {100*length:.1f} cm，超过 40 cm，未用来定前方。请重做。")
    x = delta / length
    z = np.array([0., 0., 1.])
    print(f"右腕水平移动 {100*length:.1f} cm；正前方 {np.round(x, 3)}；竖直用世界 +Z。", flush=True)
    return np.stack((x, np.cross(z, x), z))

def _calibrate_before_z_forward(sock,f,viewer,mode,park):
    def read(prompt):
        input(prompt+"，停稳后按回车：")
        return capture(sock,SIDES,sample)
    while viewer.is_running():
        try:
            if mode == "follow":
                # Manual world-Z calibration
                def read_right(prompt):
                    cmd = input(prompt + "。停稳后按回车采样（redo 重来、q 退出）：").strip().lower()
                    if cmd == "q":
                        raise EOFError
                    if cmd:
                        raise ValueError("从右腕起点重新开始。")
                    print("正在采右腕，请保持不动。", flush=True)
                    return capture_right_xyz(sock)

                home = read_right("第 1 步：右腕放在起点，左手不用固定")
                end = read_right("第 2 步：右腕向你认定的前方平推约 20 cm")
                axes = world_forward_axes(home, end)
                print("方向已定。第 3 步：摆好双手，按提示手动回车接管。", flush=True)
            else:
                home=read("双手自然伸出，右手起点作标记，左手固定")
                z=report_direction(home,read("只把右手竖直抬高约 20 cm"),"上抬")
                x=report_direction(home,read("右手回原标记，再水平向正前方移动约 20 cm"),"前移")
                if abs(x@z)>.4: raise ValueError("两次动作不够垂直，请重新标定方向")
                x=unit(x-z*(x@z))
                axes=np.stack([x,np.cross(z,x),z])
        except ValueError as e:
            print(e);continue
        while viewer.is_running():
            prompt=("双腕同高，双掌朝下、中指朝前、拇指张开，其余指并拢，按回车接管"
                    if mode=="follow" else "双手停稳，输入 start 接管")
            c=input(prompt+"（redo 重标方向、q 退出）：").strip().lower()
            if c=="q":return None
            if c=="redo":break
            if c!=("" if mode=="follow" else "start"):continue
            q=park.copy()
            try:
                # manual-takeover-wait-3s
                if mode == "follow":
                    for seconds in (3, 2, 1):
                        print(f"{seconds} 秒后采双腕，请摆好姿势。", flush=True)
                        time.sleep(1)
                        if not viewer.is_running():
                            return None
                    print("正在采双腕，请保持不动。", flush=True)
                    started = time.monotonic()
                pair=capture(sock,SIDES,sample)
                if mode == "follow":
                    print(f"首次双腕采样耗时 {time.monotonic()-started:.2f} 秒。", flush=True)
                if mode=="follow":
                    span=check_human(pair,axes)
                    q=follow_goal(f,span,park)
                    print(f"准备收拢到 {100*span:.1f} cm，请保持双手不动。",flush=True)
                    f.move(viewer,park,q)
                    try:
                        latest=capture(sock,SIDES,sample)
                        if abs(check_human(latest,axes)-span)>.008 or max(np.linalg.norm(v[0]-p[0]) for v,p in zip(latest,pair))>.025:
                            raise ValueError("过渡时手腕移动过多")
                    except ValueError:
                        f.move(viewer,q,park); raise
                    pair=latest
                for i,p in enumerate(pair): basis(p[2],i)
            except ValueError as e:
                print("未接管：",e,flush=True)
                continue
            report(f.kin,q)
            print("已接管。",flush=True)
            return axes,pair,q


def _short_pose(sock, sides):
    """只采调用方指定的手。所有距离以米计算，打印时才转成厘米。"""
    import select

    started = time.monotonic()
    deadline = started + 1.5
    rows = {side: [] for side in sides}
    last_stamp = {side: started for side in sides}
    reason = "等待新腕部数据"

    while time.monotonic() < deadline:
        if not select.select([sock], [], [], .025)[0]:
            continue
        try:
            packet = json.loads(sock.recv(65535))
        except (BlockingIOError, ValueError, UnicodeError):
            continue

        now = time.monotonic()
        for side in sides:
            try:
                stamp = float(packet[side][0])
                if not np.isfinite(stamp) or not 0 <= now-stamp <= .20:
                    continue
                if stamp <= last_stamp[side]:
                    continue
                pos, rot, points = sample(packet, side)
            except (KeyError, TypeError, IndexError, ValueError):
                continue
            last_stamp[side] = stamp
            row = rows[side]
            row.append((stamp, pos.copy(), rot.copy(), points.copy()))
            while row and row[0][0] < now-.40:
                row.pop(0)

        # 两手接管时要求两个窗口在时间上重叠。
        if any(len(rows[s]) < 5 for s in sides):
            continue
        begin = max(rows[s][0][0] for s in sides)
        end = min(rows[s][-1][0] for s in sides)
        if end-begin < .16 or now-end > .12:
            continue

        result = []
        for side in sides:
            window = [v for v in rows[side] if begin <= v[0] <= end]
            if len(window) < 4:
                break
            positions = np.stack([v[1] for v in window])
            center = np.median(positions, axis=0)
            spread = float(np.max(np.linalg.norm(positions-center, axis=1)))
            if spread > .05:
                reason = f"{side} 腕部相对窗口中心最大偏移 {spread*100:.1f} cm，允许 5 cm"
                break
            rotation = Rotation.from_matrix(
                np.stack([v[2] for v in window])
            ).mean().as_matrix()
            points = np.median(np.stack([v[3] for v in window]), axis=0)
            result.append((center, rotation, points))
        if len(result) == len(sides):
            return result

    counts = "，".join(f"{s} {len(rows[s])} 帧" for s in sides)
    raise ValueError(f"{reason}；最近窗口收到 {counts}")



def _focus_mujoco_for_takeover():
    import os
    import shutil
    import subprocess

    tool = os.getenv("XDOTOOL") or shutil.which("xdotool")
    if not tool:
        print("未找到 xdotool，请用 Alt+Tab 切到 MuJoCo。", flush=True)
        return
    try:
        found = subprocess.run(
            [tool, "search", "--onlyvisible", "--pid", str(os.getpid())],
            capture_output=True, text=True, timeout=0.8,
        )
        windows = [w for w in found.stdout.splitlines() if w.isdigit()]
        if windows:
            result = subprocess.run(
                [tool, "windowactivate", "--sync", windows[-1]],
                capture_output=True, timeout=0.8,
            )
            if result.returncode == 0:
                return
    except (OSError, subprocess.TimeoutExpired):
        pass
    print("桌面未能自动激活 MuJoCo，请用 Alt+Tab 切换。", flush=True)

def calibrate_pair(sock, f, viewer, mode, park):
    if mode != "follow":
        return _calibrate_before_z_forward(sock, f, viewer, mode, park)

    def prompt(text):
        cmd = input(text).strip().lower()
        if cmd == "q":
            raise EOFError
        return cmd

    def right_position(message):
        while viewer.is_running():
            prompt(message)
            try:
                return _short_pose(sock, ("right",))[0][0]
            except ValueError as exc:
                print("右腕采样失败：", exc, "。只重采这一步。", flush=True)
        raise EOFError

    while viewer.is_running():
        origin = right_position(
            "① 右腕放在起点，左手随意。用左手按回车采右腕起点（q 退出）："
        )
        while viewer.is_running():
            endpoint = right_position(
                "② 右腕从原起点沿正前方平移约 20 cm，保持腕朝向，用左手按回车："
            )
            delta = endpoint-origin
            horizontal = delta.copy()
            horizontal[2] = 0.
            distance = float(np.linalg.norm(horizontal))
            print(f"右腕水平位移 {100*distance:.1f} cm，高度变化 {100*delta[2]:+.1f} cm，"
                  f"原始 ΔXYZ(m)={np.round(delta, 4)}", flush=True)
            if .09 <= distance <= .40:
                break
            print("水平位移应为 9–40 cm。起点已保留，请调整右腕终点后再按回车。")
        else:
            return None

        front = horizontal/distance
        up = np.array([0., 0., 1.])
        axes = np.stack((front, np.cross(up, front), up))
        print("前方已确定。前轴 =", np.round(front, 4), "；上轴 = [0, 0, 1]", flush=True)

        while viewer.is_running():
            cmd = prompt(
                "③ 按回车后有 6 秒摆双手：掌心向下、中指朝前、双腕同高且前后齐平。"
                "输入 redo 重测前方，q 退出："
            )
            if cmd == "redo":
                break
            if cmd:
                continue
            deadline = time.monotonic() + 6.0
            print("已确认接管，6 秒后开始采样双腕。", flush=True)
            _focus_mujoco_for_takeover()
            time.sleep(max(0.0, deadline - time.monotonic()))
            try:
                pair = _short_pose(sock, SIDES)
                span = check_human(pair, axes)
                q = follow_goal(f, span, park)
            except ValueError as exc:
                print("接管起点未通过：", exc, "。只重做双手接管。", flush=True)
                continue

            print(f"腕距 {100*span:.1f} cm。双臂平滑进场，请暂时保持双手位置。", flush=True)
            f.move(viewer, park, q)
            try:
                latest = _short_pose(sock, SIDES)
                latest_span = check_human(latest, axes)
                drift = max(np.linalg.norm(a[0]-b[0]) for a,b in zip(latest,pair))
                if drift > .05 or abs(latest_span-span) > .05:
                    raise ValueError(
                        f"进场期间单腕最大移动 {100*drift:.1f} cm，"
                        f"腕距变化 {100*abs(latest_span-span):.1f} cm，允许 5 cm"
                    )
                for i, reading in enumerate(latest):
                    basis(reading[2], i)
            except ValueError as exc:
                f.move(viewer, q, park)
                print("接管复核未通过：", exc, "。只重做双手接管。", flush=True)
                continue
            report(f.kin, q)
            print("已接管。", flush=True)
            return axes, latest, q
    return None


def ref_data(k,i,q,reading):
    k.fk(q)
    T=k.pose(i)
    p,rot,markers=reading
    rel=np.array([T[:3,:3].T@(k.finger(i,f)[0]-T[:3,3]) for f in range(4)])
    hr=basis(markers,i)
    size=np.linalg.norm(k.finger(i,2)[0]-k.body(f"{'rl'[i]}_mcp_joint_2")[0])
    scale=np.clip(size/np.linalg.norm(markers[5]-markers[4]),.55,1.65)
    return p.copy(),rot.copy(),markers[1::2].copy(),hr.copy(),T,rel,scale

def arm_track(k, q, i, target, dt):
    idx = ARM_IDX[i]
    body = "rl"[i] + "_hand_base_link"
    v = q.copy()
    limits = k.limits[idx]
    best = v[idx].copy()
    best_key = (float("inf"), float("inf"))
    eye3 = np.eye(3)
    eye6 = np.eye(6)

    for iteration in range(13):
        k.fk(v)
        T = k.pose(i)
        dp = target[:3, 3] - T[:3, 3]
        dr = Rotation.from_matrix(target[:3, :3] @ T[:3, :3].T).as_rotvec()
        pe = float(np.linalg.norm(dp))
        ae = float(np.linalg.norm(dr))
        if not np.isfinite(pe + ae):
            break

        # 位置超过 2 mm 时先比位置；到达 2 mm 内后优先改善姿态。
        key = (max(0., pe - .002), ae)
        if key < best_key:
            best_key = key
            best = v[idx].copy()
        if iteration == 12 or (pe <= .002 and ae <= .025):
            break

        Jp, Jr = k.jac(body, T[:3, 3])
        Jp = Jp[:, idx]
        Jr = Jr[:, idx]

        # 平移为主任务。转动尽量利用不影响平移的方向。
        Jpinv = Jp.T @ np.linalg.solve(Jp @ Jp.T + .015**2 * eye3, eye3)
        dp_joint = Jpinv @ dp
        null = eye6 - Jpinv @ Jp
        Jr_free = Jr @ null
        turn = dls(Jr_free, dr - Jr @ dp_joint, .045)
        dq = dp_joint + null @ turn
        if not np.isfinite(dq).all():
            break
        v[idx] = np.clip(v[idx] + dq, limits[:, 0], limits[:, 1])

    return best, np.isfinite(best_key[0])

def finger_track(k, q, i, target, dt):
    idx = FINGER_IDX[i]
    v = q.copy()
    limits = k.limits[idx]
    best = v[idx].copy()
    best_cost = float("inf")

    for iteration in range(7):
        k.fk(v)
        T = k.pose(i)
        desired = target @ T[:3, :3].T + T[:3, 3]
        points = [k.finger(i, n) for n in range(4)]
        error = (desired - np.stack([p for p, _ in points])).reshape(-1)
        cost = float(error @ error)
        if not np.isfinite(cost):
            break
        if cost < best_cost:
            best_cost = cost
            best = v[idx].copy()
        if iteration == 6 or np.max(np.linalg.norm(error.reshape(4, 3), axis=1)) < .001:
            break
        jac = np.vstack([k.jac(body, p)[0][:, idx] for p, body in points])
        dq = dls(jac, error, .018)
        if not np.isfinite(dq).all():
            break
        v[idx] = np.clip(v[idx] + dq, limits[:, 0], limits[:, 1])

    return best


def _apply_direct_tracking_pose(f, q):
    # 44 个位置执行器都接收最新目标。手指由 MuJoCo 根据接触和摩擦推进。
    f.d.ctrl[f.ctrl] = q

    # 每侧 22 个关节，前 6 个是 UR5，后 16 个是 LEAP。
    # 只直接设置两条机械臂，让腕部继续快速跟踪。
    arm_pos = f.a.reshape(2, 22)[:, :6]
    arm_vel = f.v.reshape(2, 22)[:, :6]
    arm_target = q.reshape(2, 22)[:, :6]
    f.d.qpos[arm_pos] = arm_target
    f.d.qvel[arm_vel] = 0.


def track(f,viewer,sock,axes,reads,q):
    from contact_estimator import Feedback
    feedback = Feedback(f.m)
    try:
        return track_with_feedback(f,viewer,sock,axes,reads,q,feedback)
    finally:
        feedback.close()

def track_with_feedback(f,viewer,sock,axes,reads,q,feedback):
    refs=[ref_data(f.kin,i,q,reads[i]) for i in range(2)]
    packet={}; prev=None; clock=time.monotonic()
    mon_wall,mon_sim=clock,f.d.time
    while viewer.is_running():
        t=time.monotonic(); dt=min(.05,max(.002,t-clock));clock=t
        for _ in range(32):
            try: packet=json.loads(sock.recv(65535))
            except BlockingIOError: break
            except (ValueError,UnicodeError): continue
        valid=[False, False]
        status=[]
        for i,side in enumerate(SIDES):
            try:
                pos,rot,points=sample(packet,side)
                p0,r0,m0,h,T,rel,scale=refs[i]
                goal=T.copy()
                goal[:3,3]+=axes@(pos-p0)
                goal[:3,:3]=axes@rot@r0.T@axes.T@T[:3,:3]
                q[ARM_IDX[i]],ok=arm_track(f.kin,q,i,goal,dt)
                if not ok: status.append(side+" 腕部保持")
                q[FINGER_IDX[i]]=finger_track(f.kin,q,i,rel+scale*(points[1::2]-m0)@h,dt)
                valid[i]=True
            except (KeyError,ValueError) as ex:
                status.append(f"{side} 保持: {ex}")
        with viewer.lock():
            for step in range(max(1,round(.02/f.m.opt.timestep))):
                if step and time.monotonic()-t>.017: break
                _apply_direct_tracking_pose(f, q)
                mj.mj_step(f.m,f.d)
            feedback.send(f.d,valid)
        with viewer.lock():
            _apply_direct_tracking_pose(f, q)
            mj.mj_kinematics(f.m, f.d)
        viewer.sync()
        msg="; ".join(status) or "双手跟踪"
        if msg!=prev: print(msg,flush=True);prev=msg
        now=time.monotonic()
        if now-mon_wall>=8:
            factor=(f.d.time-mon_sim)/(now-mon_wall)
            if factor<.5:
                print(f'布袋物理速度为实时的 {factor:.0%}；保持原时间步，未跳步。',flush=True)
            mon_wall,mon_sim=now,f.d.time
        time.sleep(max(0,.02-(now-t)))


def _tune_finger_response(f):
    import os

    speed = float(os.environ.get("BAG_FINGER_SPEED", "1"))
    if not np.isfinite(speed) or speed <= 0:
        raise ValueError("BAG_FINGER_SPEED 必须是正数")

    # f.ctrl 按每侧 6 个 UR5 关节、16 个 LEAP 关节排列。
    ids = np.asarray(f.ctrl).reshape(2, 22)[:, 6:].ravel()
    model = f.m
    kp = model.actuator_gainprm[ids, 0].copy()
    bias_pos = model.actuator_biasprm[ids, 1].copy()
    bias_vel = model.actuator_biasprm[ids, 2].copy()

    # 核对标准位置伺服的力模型，再修改参数。
    standard = (
        np.all(model.actuator_gaintype[ids] == mj.mjtGain.mjGAIN_FIXED)
        and np.all(model.actuator_biastype[ids] == mj.mjtBias.mjBIAS_AFFINE)
        and np.all(kp > 0)
        and np.allclose(bias_pos, -kp)
        and np.all(bias_vel <= 0)
    )
    if not standard:
        print("手指执行器与预期位置伺服不同，沿用模型原参数。", flush=True)
        return

    model.actuator_gainprm[ids, 0] = kp * speed**2
    model.actuator_biasprm[ids, 1] = bias_pos * speed**2
    model.actuator_biasprm[ids, 2] = bias_vel * speed
    print(f"LEAP 32 个执行器：响应倍率 {speed:g}，"
          f"位置增益 {kp.min():g}–{kp.max():g} → "
          f"{kp.min()*speed**2:g}–{kp.max()*speed**2:g}；"
          f"原执行器速度阻尼范围 {(-bias_vel).min():g}–{(-bias_vel).max():g}",
          flush=True)


from contextlib import contextmanager

@contextmanager
def _saved_camera_session(view, save_request):
    import json
    import math
    import os
    import tempfile
    from threading import Event, Thread

    path = Path(__file__).resolve().with_name("view_pose.json")
    free_camera = int(mj.mjtCamera.mjCAMERA_FREE)

    if path.is_file():
        try:
            values = json.loads(path.read_text(encoding="utf-8"))
            center = [float(x) for x in values["lookat"]]
            distance = float(values["distance"])
            azimuth = float(values["azimuth"])
            elevation = float(values["elevation"])
            if (len(center) != 3 or distance <= 0 or
                    not all(math.isfinite(x) for x in
                            [*center, distance, azimuth, elevation])):
                raise ValueError("相机参数无效")
            with view.lock():
                view.cam.type = free_camera
                view.cam.lookat[:] = center
                view.cam.distance = distance
                view.cam.azimuth = azimuth
                view.cam.elevation = elevation
            print("已恢复上次保存的视角。", flush=True)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            print(f"读取视角失败，使用默认视角：{exc}", flush=True)

    view.sync()
    closing = Event()

    def save_worker():
        while True:
            save_request.wait()
            save_request.clear()
            if closing.is_set():
                return
            tmp = None
            try:
                with view.lock():
                    cam = view.cam
                    if int(cam.type) != free_camera:
                        print("请切到可用鼠标旋转的自由视角，再按 V。", flush=True)
                        continue
                    values = dict(
                        lookat=[float(x) for x in cam.lookat],
                        distance=float(cam.distance),
                        azimuth=float(cam.azimuth),
                        elevation=float(cam.elevation),
                    )
                with tempfile.NamedTemporaryFile(
                    mode="w", encoding="utf-8", dir=path.parent,
                    prefix=".view_pose_", delete=False
                ) as out:
                    tmp = Path(out.name)
                    json.dump(values, out, indent=2, allow_nan=False)
                os.replace(tmp, path)
                print(f"当前视角已保存：{path}", flush=True)
            except (OSError, ValueError) as exc:
                print(f"视角保存失败：{exc}", flush=True)
            finally:
                if tmp is not None:
                    tmp.unlink(missing_ok=True)

    worker = Thread(target=save_worker, daemon=True)
    worker.start()
    print("MuJoCo 窗口：V 保存当前视角，R 复位桌面物品。", flush=True)
    try:
        yield
    finally:
        closing.set()
        save_request.set()
        worker.join()

def main():
    p=argparse.ArgumentParser()
    p.add_argument("mode",choices=("fixed","follow"))
    p.add_argument("--check-only",action="store_true")
    p.add_argument("--spans",nargs="*",type=float,default=[40,30,20])
    args=p.parse_args()
    path=Path(__file__).resolve().parent/"model/teleop_scene.xml"
    f=Full(path)
    _tune_finger_response(f)
    park=park_for(f,args.mode)
    print("待机姿势检查通过："); report(f.kin,park)
    if args.check_only:
        if args.mode=="follow":
            print("左右三指相邻指尖间隙 mm:", np.round(np.array(f.finger_gap(park))*1000,1))
            for cm in args.spans:
                try:q=follow_goal(f,cm/100,park)
                except ValueError as e: print("试算未通过：",e)
                else:print(f"试算 {cm:g} cm 及进场路径通过");report(f.kin,q)
        print("只检查完成，未启动 ROS 或仿真窗口。");return
    from mujoco import viewer as v
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1",18444));sock.setblocking(False)
        f.set(park)
        from threading import Event
        f.reset_props = Event()
        save_view = Event()
        def keypress(key):
            if key in (82, 114):
                f.reset_props.set()
            elif key in (86, 118):
                save_view.set()
        with v.launch_passive(f.m,f.d,key_callback=keypress) as view:
            view.cam.distance=2.3;view.cam.lookat[:]=[.4,0,1.06]
            view.cam.azimuth=-90;view.cam.elevation=-25
            with _saved_camera_session(view, save_view):
                try:
                    a=calibrate_pair(sock,f,view,args.mode,park)
                    if a is not None:track(f,view,sock,*a)
                except (EOFError,KeyboardInterrupt): pass

if __name__=="__main__":main()
