"""Simulation only. Continuous local wrist IK with robot clearance constraints."""
import numpy as np
import mujoco as mj
from wrist_ik import rv,L
import time,os
from scipy.spatial.transform import Rotation
CORR=Rotation.from_matrix([[.97240656,.00797037,.23315650],[.06075059,.95628465,-.28605773],[-.22524397,.29232881,.92941327]]).as_matrix()
def correction(c,saved):
    if os.getenv('ROLL_TRIAL')=='1':
        if not saved: raise ValueError("ROLL_TRIAL requires original palm_axes.json")
        c=c.copy()
        c[0]=c[0]@CORR
    return c

def group(n):
    if n=='arm_frame':return 2
    for i,s in enumerate('rl'):
        if n.startswith('arm_'+str(i)+'_'):return i
        if n.startswith(s+'_'):return 3+i
    return -1

def watch(a,b):
    return a>=0 and b>=0 and not (a>=3 and b>=3)

class Guard:
    def __init__(self,f):
        self.f=f
        self.m=m=f.m
        self.d=mj.MjData(m)
        self.G=Rotation.from_quat(np.roll(m.geom_quat,-1,axis=1)).as_matrix()
        self.d.qpos[:]=f.d.qpos
        self.tags=[m.body(i).name for i in range(m.nbody)]
        self.groups=[group(n) for n in self.tags]
        self.fp=[self.finger_pairs(i) for i in range(2)]
        self.prev={}
        self.block=[set(),set()]
        self.mode=['init','init']
        self.note=['','']
        self.count=[0,0]
        self.gap=[np.inf,np.inf]
        self.log=open(os.path.join(os.path.dirname(__file__),'clearance-'+str(time.time_ns())+'.csv'),'x',buffering=1)
        self.log.write('time,side,state,nearest_m,pair,finger_adjustments,actual_contact,rejected_pairs,basket_contacts,max_lag_deg\n')
        exclude=set(map(int,m.exclude_signature))
        pairs=[]
        for g in range(m.ngeom):
            a=int(m.geom_bodyid[g])
            if self.groups[a]<0:continue
            for h in range(g+1,m.ngeom):
                b=int(m.geom_bodyid[h])
                if not watch(self.groups[a],self.groups[b]):continue
                x,y=sorted([a,b])
                if ((x<<16)+y) in exclude:continue
                u,v=m.body_weldid[[a,b]]
                if u==v or (u and v and (m.body_weldid[m.body_parentid[u]]==v or m.body_weldid[m.body_parentid[v]]==u)):continue
                if not (m.geom_contype[g]&m.geom_conaffinity[h] or m.geom_contype[h]&m.geom_conaffinity[g]):continue
                pairs.append((g,h))
        self.pairs=[]
        for i in range(2):
            gh=np.array([(g,h) for g,h in pairs if any(self.groups[m.geom_bodyid[j]] in (i,i+3) for j in (g,h))],dtype=int)
            if not gh.size:raise ValueError('No robot clearance pairs')
            g,h=gh.T
            self.pairs.append((g,h,(m.geom_rbound[g]+m.geom_rbound[h]+.035)**2))
    def contacts(self,data):
        for c in data.contact:
            if min(c.geom)<0 or c.dist>0:continue
            a,b=self.m.geom_bodyid[c.geom]
            if watch(self.groups[a],self.groups[b]):yield self.tags[a]+'/'+self.tags[b],c.dist
    def record(self):
        basket=set()
        for c in self.f.d.contact:
            if min(c.geom)<0 or c.dist>0:continue
            a,b=self.m.geom_bodyid[c.geom]
            if self.tags[a]=='basket':basket.add(self.tags[b])
            if self.tags[b]=='basket':basket.add(self.tags[a])
        basket='|'.join(sorted(basket))
        hit='|'.join(sorted(set(n for n,_ in self.contacts(self.f.d))))
        for i in range(2):
            ix=slice(i*22,i*22+6)
            lag=np.rad2deg(np.max(abs(self.f.d.ctrl[self.f.ctrl[ix]]-self.f.d.qpos[self.f.a[ix]])))
            blocked='|'.join(sorted(self.block[i]))
            self.log.write(f'{time.monotonic()},{i},{self.mode[i]},{self.gap[i]},{self.note[i]},{self.count[i]},{hit},{blocked},{basket},{lag}\n')
    def input(self,i,t,p,R,home):
        old=self.prev.get(i)
        if not np.isfinite(p).all() or not np.isfinite(R).all() or np.linalg.norm(p-home)>1.15:return False
        if old:
            dt=t-old[0]
            if dt<=0 or np.linalg.norm(p-old[1])>min(.20,.025+4*dt) or np.linalg.norm(rv(R@old[2].T))>min(.85,.16+16*dt):return False
        elif np.linalg.norm(p-home)>.20:return False
        self.prev[i]=(t,p.copy(),R.copy())
        return True
    def position(self,q):
        m,d=self.m,self.d
        d.qpos[self.f.a]=q
        mj.mj_kinematics(m,d)
        mj.mj_comPos(m,d)
        # Position rigid geoms without changing the live simulation.
        ids=m.geom_bodyid
        d.geom_xpos[:]=d.xpos[ids]+np.einsum('nij,nj->ni',d.xmat[ids].reshape(-1,3,3),m.geom_pos)
        d.geom_xmat[:]=(d.xmat[ids].reshape(-1,3,3)@self.G).reshape(-1,9)
    def near(self,q,i,grad=False):
        self.position(q)
        m,d=self.m,self.d
        g,h,r=self.pairs[i]
        diff=d.geom_xpos[g]-d.geom_xpos[h]
        out={}
        for j in np.flatnonzero(np.einsum('ij,ij->i',diff,diff)<r):
            a,b=int(g[j]),int(h[j])
            pts=np.zeros(6)
            dist=mj.mj_geomDistance(m,d,a,b,.035,pts)
            if not np.isfinite(dist):raise ValueError('Invalid clearance')
            if dist>=.03499:continue
            A,B=m.geom_bodyid[a],m.geom_bodyid[b]
            row=None
            if grad and dist>1e-6:
                normal=pts[3:]-pts[:3]
                normal/=max(1e-10,np.linalg.norm(normal))
                J=np.empty((3,m.nv));K=np.empty_like(J)
                mj.mj_jac(m,d,J,None,pts[:3],A)
                mj.mj_jac(m,d,K,None,pts[3:],B)
                row=normal@(K-J)[:,self.f.v[22*i:22*i+6]]
            out[a,b]=(dist,row,self.tags[A]+'/'+self.tags[B])
        return out
    def minimum(self,pair,old):
        # Only the fixed base mesh and its own rotating shoulder share a mounting interface.
        if self.mount(pair):return min(0.,old)
        return min(.008,old)
    def mount(self,pair):
        a,b=pair
        for g,h in ((a,b),(b,a)):
            tag=self.tags[self.m.geom_bodyid[h]]
            if (self.m.geom(g).name,tag) in (('dual_base_mount_3','arm_0_shoulder_link'),('dual_base_mount_4','arm_1_shoulder_link')):
                return True
        return False
    def step(self,q,i,T):
        start=time.perf_counter()
        k=self.f.kin
        sl=slice(i*22,i*22+6)
        seed=q[sl].copy()
        lo,hi=k.limits[sl].T
        actual=self.f.d.qpos[self.f.a]
        self.mode[i]='hold'
        self.block[i].clear()
        def state(v):
            k.fk(v)
            P=k.pose(i)
            return P,np.r_[T[:3,3]-P[:3,3],L*rv(T[:3,:3]@P[:3,:3].T)]
        P,e=state(q)
        jp,jr=k.jac('rl'[i]+'_hand_base_link',P[:3,3])
        J=np.vstack((jp[:,sl],L*jr[:,sl]))
        sig=np.linalg.svd(J,compute_uv=False)[-1]
        lam=.008+.038*max(0.,1-sig/.045)**2
        def finish(x,E,mode):
            self.mode[i]=mode
            k.v2stats=(1000*np.linalg.norm(E[:3]),np.degrees(np.linalg.norm(E[3:])/L),sig,lam,1000*(time.perf_counter()-start))
            return x,mode in ('progress','reached')
        if np.max(abs(seed-actual[sl]))>.32:return finish(seed,e,'lag')
        if np.linalg.norm(e[:3])>.75:return finish(seed,e,'out_of_range')
        base=self.near(q,i,True)
        self.gap[i],_,self.note[i]=min(base.values(),default=(np.inf,None,''),key=lambda x:x[0])
        def reached(E):return np.linalg.norm(E[:3])<.0004 and np.linalg.norm(E[3:])<L*.0035
        if reached(e):return finish(seed,e,'reached')
        W=J.T@J+lam**2*np.eye(6)
        z=J.T@e
        for pair,(dist,row,name) in base.items():
            if self.mount(pair):continue
            if row is not None and dist<.025 and row@row>1e-12 and row@np.linalg.solve(W,z)<0:
                W+=4*np.outer(row,row)
                z+=4*row*max(0.,.009-dist)
        step=np.linalg.solve(W,z)
        # Trust region in joint space, no post-IK speed clipping.
        step/=max(1.,np.linalg.norm(step)/.095)
        for _ in range(6):
            for pair,(dist,row,name) in base.items():
                if row is None:continue
                bound=-.55*(dist-self.minimum(pair,dist))
                if row@step<bound:step+=row*((bound-row@step)/(row@row+1e-10))
            step=np.clip(step,lo-seed,hi-seed)
        if not np.isfinite(step).all() or np.linalg.norm(step)>.095001:return finish(seed,e,'invalid')
        mode='hold'
        for scale in (1.,.5,.25,.125,.0625,.03125,.015625):
            v=q.copy();v[sl]+=scale*step
            _,E=state(v)
            if E@E>=e@e-1e-13:continue
            def safe(w):
                bad=False
                for pair,(d,_,label) in self.near(w,i).items():
                    old=base.get(pair,(.035,))[0]
                    if d < self.minimum(pair,old)-1e-7:
                        self.block[i].add(label+'@'+str(pair[0])+'-'+str(pair[1]))
                        bad=True
                return not bad
            if safe(v) and safe((v+q)*.5):
                return finish(v[sl].copy(),E,'reached' if reached(E) else 'progress')
            mode='clearance'
        return finish(seed,e,mode)

    def finger_pairs(self,i):
        s='rl'[i]+'_'
        digits=[]
        for suffix in ('','_2','_3'):
            names={s+n+suffix for n in ('mcp_joint','pip','dip','fingertip')}
            digits.append([g for g,b in enumerate(self.m.geom_bodyid) if self.tags[b] in names and self.m.geom_contype[g]])
        pairs=[(a,b) for j in range(3) for z in range(j+1,3) for a in digits[j] for b in digits[z]]
        if not pairs:raise ValueError('Missing finger geometry')
        g,h=np.array(pairs).T
        return g,h,(self.m.geom_rbound[g]+self.m.geom_rbound[h]+.002)**2
    def finger_gap(self,q,i):
        self.position(q)
        g,h,r=self.fp[i];p=self.d.geom_xpos
        diff=p[g]-p[h]
        return min((mj.mj_geomDistance(self.m,self.d,int(g[j]),int(h[j]),.002,None) for j in np.flatnonzero(np.einsum('ij,ij->i',diff,diff)<r)),default=.002)
    def fingers(self,q,i,out):
        sl=slice(22*i+6,22*i+22)
        v=q.copy();v[sl]=out
        def clear():
            return self.finger_gap(v,i)>=-1e-7
        if clear():return out
        self.count[i]+=1
        # Preserve flexion first. Reduce abduction toward the previous pose.
        for w in (.75,.5,.25,0.):
            v[sl][:12:4]=q[sl][:12:4]+w*(out[:12:4]-q[sl][:12:4])
            if clear():return v[sl].copy()
        # A neutral lateral pose may free a flexing finger after a long hold.
        for w in (.75,.5,.25,0.):
            v[sl][:12:4]=w*out[:12:4]
            if clear():return v[sl].copy()
        for w in (.5,.25,.125):
            v[sl][:12]=q[sl][:12]+w*(out[:12]-q[sl][:12])
            if clear():return v[sl].copy()
        v[sl][:12]=q[sl][:12]
        return v[sl].copy()
