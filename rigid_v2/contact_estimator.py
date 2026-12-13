from diagnostics import Log
"""Force samples in right/left order. Runs only in the MuJoCo process."""
import os
import socket
import struct
import subprocess
import time
from pathlib import Path

import mujoco as mj
import numpy as np

FRAME = struct.Struct("!d10f")

class Feedback:
    def __init__(self, model):
        self.m = model
        self.log=Log("touch","stamp torque position velocity command free residual score truth_N")
        self.mode=os.getenv("V2_TOUCH","torque")
        if self.mode not in ("torque","direct","off"):raise ValueError("V2_TOUCH")
        self.dead=float(os.getenv("V2_DEAD","0.025"))
        self.full=float(os.getenv("V2_FULL","0.22"))
        if not 0<=self.dead<self.full: raise ValueError("torque thresholds")
        ids=np.array([model.joint(f"{s}_j{j}").id for s in "rl" for j in [12,13,14,15,*range(12)]])
        self.dof=model.jnt_dofadr[ids]
        self.addr=model.jnt_qposadr[ids]
        motors={int(a):i for i,(a,_) in enumerate(model.actuator_trnid) if model.actuator_trntype[i]==mj.mjtTrn.mjTRN_JOINT}
        self.controls=np.array([motors[int(j)] for j in ids])
        self.level=np.zeros((2,4))
        self.prev=None
        self.labels = []
        roots = {}
        for side, prefix in enumerate("rl"):
            for finger, name in enumerate(("pip_4", "mcp_joint", "mcp_joint_2", "mcp_joint_3")):
                roots[model.body(prefix+"_"+name).id] = (side, finger)
            roots[model.body(prefix+"_hand_base_link").id] = (side, -1)
        for geom, start in enumerate(model.geom_bodyid):
            b = int(start)
            label = None
            while b:
                if b in roots:
                    label = roots[b]
                    break
                name = model.body(b).name
                if name in ("apple", "basket") or name.startswith("table_tile_"):
                    label = (2, -1)
                    break
                b = int(model.body_parentid[b])
            if model.geom(geom).name == "table_real":
                label = (2,-1)
            self.labels.append(label)
        self.bag = -2
        self.force = np.zeros(6)
        self.sock, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            self.process = subprocess.Popen(["/usr/bin/python3", str(Path(__file__).with_name("haptic_feedback.py")), str(child.fileno())], pass_fds=(child.fileno(),))
        finally:
            child.close()
        self.sock.setblocking(False)

    def send(self, data, valid):
        if self.process.poll() is not None:
            raise RuntimeError("逐指触觉 ROS 进程已退出，请检查该进程的报错")
        totals = np.zeros((2,5))
        for i, c in enumerate(data.contact):
            if c.efc_address < 0:
                continue
            ends = [self.labels[g] if g >= 0 else ((2,-1) if f == self.bag else None)
                    for g,f in zip(c.geom,c.flex)]
            if None in ends or ends[0][0] == ends[1][0]:
                continue
            mj.mj_contactForce(self.m,data,i,self.force)
            n = float(self.force[0])
            if np.isfinite(n) and n > 0:
                for side, finger in ends:
                    if side < 2 and finger >= 0:
                        totals[side,finger] += n
        # Quasi-static inverse dynamics plus a velocity-derived acceleration estimate.
        # No contact force or constraint array enters the torque estimator.
        v=data.qvel.copy()
        now=data.time
        dt=0 if self.prev is None else now-self.prev[0]
        acc=(v-self.prev[1])/dt if dt>0 else np.zeros_like(v)
        self.prev=(now,v)
        inert=np.empty_like(v)
        mj.mj_mulM(self.m,data,inert,acc)
        ix=self.dof
        free=(inert+data.qfrc_bias-data.qfrc_passive)[ix]
        tau=data.qfrc_actuator[ix]
        r=tau-free
        pos=data.qpos[self.addr]
        cmd=data.ctrl[self.controls]
        vel=v[ix]
        load=np.abs(r)*(.4+.6*np.minimum(1.,np.abs(cmd-pos)/.04))/(1+.08*np.abs(vel))
        peak=load.reshape(2,4,4).max(axis=2)
        score=np.clip((peak-self.dead)/(self.full-self.dead),0,1)
        self.level+= (1-np.exp(-max(dt,0)/.04))*(score-self.level)
        self.level[~np.asarray(valid,bool)]=0
        self.log.row(time.monotonic(),tau,pos,vel,cmd,free,r,self.level,totals)
        if self.mode!="direct":
            totals.fill(0)
            if self.mode=="torque": totals[:,:4]=self.level
        totals[~np.asarray(valid,dtype=bool)] = 0
        try:
            self.sock.send(FRAME.pack(time.monotonic(),*totals.ravel()))
        except BlockingIOError:
            pass

    def close(self):
        self.log.close()
        try:
            self.sock.send(b"end")
        except OSError:
            pass
        self.sock.close()
        try:
            self.process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            self.process.wait()
