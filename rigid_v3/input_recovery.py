"""V3.1.1 simulation wrist recovery. Does not alter the absolute reference."""
import time,csv
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

def angle(a,b):
    return Rotation.from_matrix(a@b.T).magnitude()

class Gate:
    def __init__(self):
        self.last=None
        self.seen=-np.inf
        self.window=[]
        self.reason='init'
    def check(self,t,p,R,home):
        if not np.isfinite(t) or t<=self.seen:
            return 'duplicate'
        self.seen=t
        if not np.isfinite(p).all() or not np.isfinite(R).all() or np.linalg.norm(p-home)>1.15:
            self.window.clear()
            return 'range'
        cur=t,p.copy(),R.copy()
        if self.last is None:
            normal=np.linalg.norm(p-home)<=.20
            why='start_offset'
        else:
            s,x,A=self.last
            dt=t-s
            pos=np.linalg.norm(p-x)<=min(.20,.025+4*dt)
            rot=angle(R,A)<=min(.85,.16+16*dt)
            normal=pos and rot and dt<.35
            why='gap' if dt>=.35 else ('position' if not pos else 'rotation')
        if normal:
            self.last=cur
            self.window.clear()
            return 'ok'
        w=self.window
        if w:
            s,x,A=w[-1]
            dt=t-s
            if dt>.085 or np.linalg.norm(p-x)>.005+1.2*dt or angle(R,A)>.035+4*dt:
                w.clear()
        w.append(cur)
        while len(w)>1 and t-w[0][0]>.24:w.pop(0)
        if len(w)>=6 and t-w[0][0]>=.12:
            self.last=cur
            w.clear()
            return 'recover'
        return why

class Monitor:
    def __init__(self):
        self.g=[Gate(),Gate()]
        self.file=(Path(__file__).parent/('input-'+str(time.time_ns())+'.csv')).open('x',newline='',buffering=1)
        self.log=csv.writer(self.file)
        self.log.writerow('time side stamp state home_m dx_m dR_deg x y z qx qy qz qw'.split())
    def sample(self,i,t,p,R,home,flt):
        gate=self.g[i]
        old=gate.last
        reason=gate.check(t,p,R,home)
        dx,dr=(np.linalg.norm(p-old[1]),np.rad2deg(angle(R,old[2]))) if old else (0,0)
        self.log.writerow([time.monotonic(),i,t,reason,np.linalg.norm(p-home),dx,dr,*p,*Rotation.from_matrix(R).as_quat()])
        if reason=='recover':
            start=flt.output(t) if flt.stamp is not None else (home.copy(),R.copy())
            flt.reset(t,p,R)
            flt.pending.clear()
            flt.nis=0.
            flt.blend=(t,*start)
            return flt.output(t)
        if reason=='ok':
            return flt.update(t,p,R)
        return None

