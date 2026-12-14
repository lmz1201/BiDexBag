"""CSV diagnostics for the simulation."""
import csv
import json
import os
import time

import numpy as np
from wrist_ik import deg, root


class Log:
    def __init__(self,name,header):
        self.file=None
        if os.getenv("V2_LOG","1")=="1":
            folder=root/"logs"
            folder.mkdir(exist_ok=True)
            self.file=open(folder/f"{name}-{time.time_ns()}.csv","x",newline="",buffering=1)
            self.out=csv.writer(self.file)
            self.out.writerow(header.split())
    def row(self,*args):
        if self.file:self.out.writerow([json.dumps(x.tolist()) if isinstance(x,np.ndarray) else x for x in args])
    def close(self):
        if self.file:self.file.close()

class Trace(Log):
    def __init__(self):
        super().__init__("pose","time side stamp age_ms hz rtf raw_xyz raw_R filtered_xyz filtered_R target_xyz target_R ik_mm ik_deg sigma damping solve_ms accepted nis rejects actual_mm actual_deg q_cmd q_actual velocity tips_cmd tips_actual")
        self.rows={}
    def draw(self,f,viewer,q,dt,steps):
        if not self.file:return
        k=f.kin
        actual=f.d.qpos[f.a].copy()
        def read(x,i):
            k.fk(x)
            return k.pose(i),np.stack([k.finger(i,j)[0] for j in range(4)])
        for i,(stamp,raw,R,p,r,g,stats,ok,flt,A) in self.rows.items():
            cmd,ct=read(q,i)
            act,at=read(actual,i)
            t=time.monotonic()
            sl=slice(i*22,i*22+22)
            self.row(t,i,stamp,1000*(t-stamp),1/dt,steps*f.m.opt.timestep/dt,raw,R,p,r,g[:3,3],g[:3,:3],*stats,ok,flt.nis,flt.rejects,1000*np.linalg.norm(g[:3,3]-act[:3,3]),deg(g[:3,:3]@act[:3,:3].T),q[sl],actual[sl],f.d.qvel[f.v][sl],ct,at)
