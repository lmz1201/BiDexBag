import os,time,json,csv
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as Rot
root=Path(__file__).resolve().parent
L=float(os.getenv("V2_L","0.18"))
if not 0<L<1: raise ValueError("V2_L should be in metres, 0<L<1")
def rv(r): return Rot.from_matrix(r).as_rotvec()
def deg(r): return np.degrees(np.linalg.norm(rv(r)))
def frames(pair,basis):
    file=root/'palm_axes.json'
    live=np.stack([basis(a[2],i) for i,a in enumerate(pair)])
    saved=file.exists() and os.getenv("V2_RECAL")!="1"
    c=np.array(json.loads(file.read_text())) if saved else live
    if c.shape!=(2,3,3) or not np.allclose(c@c.transpose(0,2,1),np.eye(3),atol=1e-5) or not np.allclose(np.linalg.det(c),1):
        raise ValueError("Invalid palm_axes.json")
    print("Stored vs open-hand axes (deg)",[round(deg(x@y.T),2) for x,y in zip(c,live)])
    return c,file,saved

def solve(k,q,i,target):
    start=time.perf_counter()
    ix=slice(i*22,i*22+6)
    lo,hi=k.limits[ix].T
    v=q.copy()
    seed=q[ix].copy()
    best=seed.copy()
    score=np.inf
    info=(np.inf,np.inf,0.,0.)
    for it in range(18):
        k.fk(v)
        T=k.pose(i)
        dp=target[:3,3]-T[:3,3]
        dr=rv(target[:3,:3]@T[:3,:3].T)
        e=np.r_[dp,L*dr]
        jp,jr=k.jac("rl"[i]+"_hand_base_link",T[:3,3])
        J=np.vstack([jp[:,ix],L*jr[:,ix]])
        if not np.isfinite(J).all() or not np.isfinite(e).all(): break
        s=np.linalg.svd(J,compute_uv=False)[-1]
        lam=.002+.024*max(0.,1-s/.03)**2
        d=v[ix]-seed
        cost=e@e+.000004*(d@d)
        if cost<score:
            score=cost
            best=v[ix].copy()
            info=(np.linalg.norm(dp)*1000,np.degrees(np.linalg.norm(dr)),s,lam)
        if info[0]<.4 and info[1]<.2: break
        edge=np.maximum(0,1-np.minimum(v[ix]-lo,hi-v[ix])/.15)
        M=J.T@J+np.diag(lam**2+.000004+.0004*edge**2)
        step=np.linalg.solve(M,J.T@e-.000004*d)
        v[ix]=np.clip(v[ix]+step,lo,hi)
    k.v2stats=(*info,1000*(time.perf_counter()-start))
    return best, bool(info[0]<=2 and info[1]<=1)

def entry(f,q,pair,axes,park,basis):
    c,file,saved=frames(pair,basis)
    q=q.copy()
    for i in range(2):
        f.kin.fk(q)
        T=f.kin.pose(i)
        T[:3,:3]=axes@pair[i][1]@c[i]
        sol,ok=solve(f.kin,q,i,T)
        if not ok: raise ValueError(f"arm {i} unreachable, mm/deg {f.kin.v2stats[:2]}")
        q[i*22:i*22+6]=sol
    err=f.path(park,q)
    if err: raise ValueError(err)
    f.kin.palmC=c
    if not saved:
        tmp=file.with_suffix('.tmp')
        tmp.write_text(json.dumps(c.tolist(),indent=2))
        tmp.replace(file)
        print("Saved estimated local axes",file)
    return q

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

