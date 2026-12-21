import numpy as np,time
from v2 import rv,L
class Local:
    def step(self,q,i,T):
        start=time.perf_counter()
        k=self
        sl=slice(i*22,i*22+6)
        seed=q[sl].copy()
        lo,hi=k.limits[sl].T
        actual=self.actual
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

    def fingers(self,q,i,out):
        sl=slice(22*i+6,22*i+22)
        v=q.copy();v[sl]=out
        def clear():
            return self.finger_gap(v,i)>=-1e-7
        if clear():return out
        self.count[i]+=1
        # Preserve flexion first. Reduce abduction toward the previous pose.
        for w in (.75,.5,.25,0.):
            v[sl][1:12:4]=q[sl][1:12:4]+w*(out[1:12:4]-q[sl][1:12:4])
            if clear():return v[sl].copy()
        # A neutral lateral pose may free a flexing finger after a long hold.
        for w in (.75,.5,.25,0.):
            v[sl][1:12:4]=w*out[1:12:4]
            if clear():return v[sl].copy()
        for w in (.5,.25,.125):
            v[sl][:12]=q[sl][:12]+w*(out[:12]-q[sl][:12])
            if clear():return v[sl].copy()
        v[sl][:12]=q[sl][:12]
        return v[sl].copy()
