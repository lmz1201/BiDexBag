"""CSV traces and optional MuJoCo pose overlays."""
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
        show=os.getenv('V2_AXES','0')=='1'
        if not show and not self.file:return
        if show:
            import mujoco as mj
            sc=viewer.user_scn
            sc.ngeom=0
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
            if show:
                for j,(rot,col) in enumerate(zip([A@R@k.palmC[i],g[:3,:3],cmd[:3,:3],act[:3,:3]],[(1,1,1),(0,1,0),(0,0,1),(1,0,0)])):
                    for n,axis in enumerate(rot.T):
                        if sc.ngeom>=sc.maxgeom:return
                        geo=sc.geoms[sc.ngeom]
                        mj.mjv_initGeom(geo,mj.mjtGeom.mjGEOM_ARROW,np.zeros(3),np.zeros(3),np.eye(3).ravel(),np.array([*col,1],np.float32))
                        origin=act[:3,3]
                        mj.mjv_connector(geo,mj.mjtGeom.mjGEOM_ARROW,.002,origin,origin+axis*(.15-.022*j-.008*n))
                        sc.ngeom+=1

