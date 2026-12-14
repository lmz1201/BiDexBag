import os
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parent
R_PATH = ROOT / "wrist_noise" / 'wrist_R_20261208_164250_544345.json'
Q_PATH = ROOT / "wrist_noise" / 'wrist_Q_20261208_164934_500902.json'


def skew(v):
    x, y, z = v
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def left_jacobian(v):
    theta = np.linalg.norm(v)
    k = skew(v)
    if theta < 1e-5:
        return np.eye(3) + 0.5*k + (k @ k)/6.
    return (np.eye(3) + (1.-np.cos(theta))/theta**2*k
            + (theta-np.sin(theta))/theta**3*(k @ k))


class WristKalman:
    # 局部误差状态顺序：位置、世界系旋转误差、线速度、世界系角速度。
    def __init__(self, measurement, q_pos, q_rot):
        self.R = np.asarray(measurement, dtype=float)
        if self.R.shape != (6, 6) or not np.isfinite(self.R).all():
            raise ValueError("腕部 R 必须是有限的 6×6 矩阵")
        if not np.allclose(self.R, self.R.T, atol=1e-12, rtol=1e-7):
            raise ValueError("腕部 R 不对称")
        self.R = (self.R + self.R.T)/2
        np.linalg.cholesky(self.R)
        if not all(np.isfinite(q) and q > 0 for q in (q_pos, q_rot)):
            raise ValueError("腕部 q_pos 和 q_rot 必须为有限正数")
        self.W = np.diag([q_pos]*3 + [q_rot]*3)
        self.stamp = None
        self.q0=q_rot
        self.nis=0.
        self.rejects=0
        self.pending=[]
        self.blend=None
        self.adaptive=os.getenv("V2_ADAPT","1")=="1"

    def reset(self, stamp, pos, rot):
        self.stamp = stamp
        self.pos = pos.copy()
        self.rot = rot.copy()
        self.vel = np.zeros(3)
        self.omega = np.zeros(3)
        self.P = np.zeros((12, 12))
        self.P[:6, :6] = self.R
        # 初始速度未知。用 0.1 秒过程噪声设初始速度协方差。
        self.P[6:, 6:] = 0.1*self.W

    def update(self, stamp, pos, rot):
        if self.stamp is None:
            self.reset(stamp, pos, rot)
            return self.pos.copy(), self.rot.copy()
        dt = stamp - self.stamp
        if dt <= 0:
            return self.pos.copy(), self.rot.copy()

        gap=dt>.35
        if gap: dt=.02
        speed=np.linalg.norm(self.omega)
        if self.adaptive:
            self.W[3:,3:]=np.eye(3)*self.q0*(.25+3.75*speed**2/(speed**2+.8**2))
        turn = self.omega*dt
        step = Rotation.from_rotvec(turn).as_matrix()
        predicted_pos = self.pos + self.vel*dt
        predicted_rot = step @ self.rot

        F = np.eye(12)
        F[:3, 6:9] = np.eye(3)*dt
        F[3:6, 3:6] = step
        F[3:6, 9:12] = left_jacobian(turn)*dt

        # 连续白加速度模型。旋转噪声使用每帧小角度局部近似。
        Q = np.zeros((12, 12))
        Q[:6, :6] = self.W*(dt**3/3)
        Q[:6, 6:] = Q[6:, :6] = self.W*(dt**2/2)
        Q[6:, 6:] = self.W*dt
        predicted_P = F @ self.P @ F.T + Q

        angle_error = Rotation.from_matrix(rot @ predicted_rot.T).as_rotvec()
        innovation = np.r_[pos-predicted_pos, angle_error]
        S = predicted_P[:6, :6] + self.R
        self.nis=float(angle_error@np.linalg.solve(S[3:,3:],angle_error))
        if gap or self.nis>16.266:
            self.rejects+=1
            h=self.pending
            if h and stamp-h[-1][0]>.12: h.clear()
            h.append((stamp,pos.copy(),rot.copy()))
            del h[:-3]
            if len(h)==3:
                a,b,c=h
                u=Rotation.from_matrix(b[2]@a[2].T).as_rotvec()/(b[0]-a[0])
                v=Rotation.from_matrix(c[2]@b[2].T).as_rotvec()/(c[0]-b[0])
                steady=max(np.linalg.norm(u),np.linalg.norm(v))<1.
                coherent=np.linalg.norm(v-u)<max(2.,.7*np.linalg.norm(v))
                if (steady or coherent) and np.linalg.norm(c[1]-b[1])<.12:
                    if gap or np.linalg.norm(angle_error)>.45:
                        self.blend=(stamp,self.pos.copy(),self.rot.copy())
                    self.reset(stamp,pos,rot)
                    if not steady: self.omega=v.copy()
                    h.clear()
            if h: return self.output(stamp)
            return self.output(stamp)
        self.pending.clear()
        K = np.linalg.solve(S, predicted_P[:, :6].T).T
        dx = K @ innovation

        self.pos = predicted_pos + dx[:3]
        self.rot = Rotation.from_rotvec(dx[3:6]).as_matrix() @ predicted_rot
        self.vel += dx[6:9]
        self.omega += dx[9:12]

        A = np.eye(12)
        A[:, :6] -= K
        P = A @ predicted_P @ A.T + K @ self.R @ K.T
        reset_J = np.eye(12)
        reset_J[3:6, 3:6] = left_jacobian(dx[3:6])
        P = reset_J @ P @ reset_J.T
        self.P = (P + P.T)/2
        self.stamp = stamp
        return self.output(stamp)

    def output(self,stamp):
        if self.blend is not None:
            t,p,r=self.blend
            w=min(1.,max(0.,(stamp-t)/.25))
            if w<1:
                w=w*w*(3-2*w)
                dr=Rotation.from_matrix(self.rot@r.T).as_rotvec()
                return p+w*(self.pos-p),Rotation.from_rotvec(w*dr).as_matrix()@r
            self.blend=None
        return self.pos.copy(), self.rot.copy()


def load_filters():
    r = json.loads(R_PATH.read_text())
    q = json.loads(Q_PATH.read_text())
    if r["order"] != ["x_m", "y_m", "z_m", "rx_rad", "ry_rad", "rz_rad"]:
        raise ValueError("R 的坐标顺序与滤波器不一致")
    if r["rotation_error"] != "log(R_sample * R_mean_inverse)":
        raise ValueError("R 的旋转误差约定与滤波器不一致")
    filters = {}
    for side in ("right", "left"):
        params = q["sides"][side]
        filters[side] = WristKalman(
            r["sides"][side]["R_6x6"], params["q_pos"], params["q_rot"]
        )
    return filters
