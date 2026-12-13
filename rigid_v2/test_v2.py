import numpy as np
from wrist_ik import solve,Rot,deg
from wrist_kalman import load_filters
def rz(a):return Rot.from_euler('z',a,degrees=True).as_matrix()
for side,f in load_filters().items():
    def step(t,a):return f.update(t,np.zeros(3),rz(a))[1]
    for i in range(51):step(i*.02,0)
    assert deg(step(1.02,35))<1
    assert deg(step(1.04,0))<1
    for i in range(1,26):r=step(1.04+.02*i,i*4)
    assert deg(r@rz(-100))<6
    for i in range(1,21):r=step(1.54+.02*i,100)
    assert deg(r@rz(-100))<1
    assert deg(step(3.,50)@rz(-100))<2
    for i in range(1,26):r=step(3.+i*.02,50)
    assert deg(r@rz(-50))<1
    print(side,"filter PASS")
class K:
    limits=np.tile([-3.,3.],(44,1))
    def fk(self,x):self.x=x.copy()
    def pose(self,i):
        T=np.eye(4)
        T[:3,3]=self.x[:3]
        T[:3,:3]=Rot.from_rotvec(self.x[3:6]).as_matrix()
        return T
    def jac(self,n,p):
        j=np.eye(6,44)
        return j[:3],j[3:]
t=np.eye(4);t[:3,3]=[.01,.02,.03];t[:3,:3]=rz(20)
q,ok=solve(K(),np.zeros(44),0,t)
assert ok and abs(q[5]-np.deg2rad(20))<.003
t[0,3]=8
assert not solve(K(),np.zeros(44),0,t)[1]
print("synthetic weighted IK PASS")

