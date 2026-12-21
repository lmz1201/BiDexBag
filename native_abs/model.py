import os,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from online_grasp.robot.kinematics import PinocchioKinematics
from online_grasp.robot.joint_order import ROBOT_REAL_JOINT_NAMES
from online_grasp.robot.collision_spheres import load_collision_spheres, load_self_collision_ignore
from online_grasp.collision.self_collision import pair_values_and_gradients
from v2 import rv,L
from solver import Local

SIDES=('right','left')
NAMES=list(ROBOT_REAL_JOINT_NAMES)
def transform(p):
    T=np.eye(4)
    T[:3,:3]=Rotation.from_quat(np.roll(p.quaternion_wxyz,-1)).as_matrix()
    T[:3,3]=p.position
    return T

class Model(Local):
    def __init__(self):
        root=Path(os.environ['WS'])/'src/grasp_real/assets/robot/dual_ur5_leap_sp'
        self.s=load_collision_spheres(root/'spheres/dual_ur5_leap_sp.yml')
        ignore=load_self_collision_ignore(root/'dual_ur5_leap_sp.yml')
        self.k=PinocchioKinematics(root/'dual_ur5_leap_sp.urdf',self.s)
        self.limits=np.column_stack((self.k.lower_robot,self.k.upper_robot))
        tags=[s.link_name for s in self.s]
        self.a,self.b=np.array([(i,j) for i,l in enumerate(tags) for j,r in enumerate(tags)
            if i<j and l!=r and r not in ignore.get(l,set()) and l not in ignore.get(r,set())]).T
        self.r=np.array([s.radius for s in self.s])
        self.mode=['init']*2
        self.gap=[0.]*2
        self.block=[set(),set()]
        self.note=['','']
        self.count=[0,0]
        self.numeric=[]
        for i,p in enumerate(('rh','lh')):
            ix=np.array([NAMES.index(f'{p}_joint_{j}') for j in range(16)])
            if sorted(ix)!=list(range(22*i+6,22*i+22)): raise ValueError(NAMES)
            self.numeric.append(ix)
        self.cache={}
    def fk(self,q):
        self.q=q.copy()
    def state_at(self,q,jac):
        key=(q.tobytes(),jac)
        if key not in self.cache:
            if len(self.cache)>12: self.cache.clear()
            self.cache[key]=self.k.evaluate_state(q,wrist_sides=SIDES,compute_jacobians=jac)
        return self.cache[key]
    def pose(self,i):
        return transform(self.k.wrist_pose(self.q,SIDES[i]))
    def jac(self,name,p):
        J=self.state_at(self.q,True).wrist_jacobians_robot[SIDES['rl'.index(name[0])]]
        return J[:3],J[3:]
    def distances(self,q,jac=False):
        data=self.state_at(q,jac).sphere_data
        c=data.centers
        d=np.linalg.norm(c[self.a]-c[self.b],axis=1)-self.r[self.a]-self.r[self.b]
        if not np.isfinite(d).all(): raise ValueError('invalid sphere geometry')
        return d,data
    def near(self,q,i,grad=False):
        d,data=self.distances(q,grad)
        idx=np.flatnonzero(d<.035)
        a,b=self.a[idx],self.b[idx]
        rows=[None]*len(a)
        if grad and len(a):
            c,J=data.centers,data.jacobians_robot[:,:,22*i:22*i+6]
            _,rows=pair_values_and_gradients(c[a],c[b],J[a],J[b],self.r[a],self.r[b])
        return {(x,y):(d[n],row,'sphere') for n,x,y,row in zip(idx,a,b,rows)}
    def mount(self,pair):
        return False  # lab YAML has already excluded mounting pairs
    def minimum(self,pair,old):
        return min(.008,old)
    def finger_gap(self,q,i):
        d,_=self.distances(q)
        return float(np.min(d-np.minimum(0.,self.before)))
    def fingers_for(self,q,i,raw):
        idx=self.numeric[i]
        values=np.array(raw,float).copy()
        values*=self.signs[i]
        lo,hi=self.limits[idx].T
        dest=q.copy()
        dest[idx]=np.clip(values,lo,hi)
        sl=slice(i*22+6,i*22+22)
        self.before=self.distances(q)[0]
        candidate=self.fingers(q,i,dest[sl])
        dest[sl]=candidate
        if self.finger_gap(dest,i)>=-1e-7 and self.finger_gap((dest+q)*.5,i)>=-1e-7:
            q[sl]=candidate
    def verify(self):
        q=np.clip(np.zeros(44),*self.limits.T)
        st=self.state_at(q,True)
        for i,side in enumerate(SIDES):
            T=transform(st.wrist_poses[side])
            J=st.wrist_jacobians_robot[side]
            for j in range(22*i,22*i+6):
                v=q.copy(); v[j]+=1e-6
                P=transform(self.k.wrist_pose(v,side))
                col=np.r_[P[:3,3]-T[:3,3],rv(P[:3,:3]@T[:3,:3].T)]/1e-6
                np.testing.assert_allclose(col,J[:,j],atol=1e-4)
            self.near(q,i,True)
            self.actual=q
            _,ok=self.step(q,i,T)
            assert ok
        print('FK/Jacobian/IK OK, spheres',len(self.s),'pairs',len(self.a),flush=True)
