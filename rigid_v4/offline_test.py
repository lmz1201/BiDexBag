"""No ROS, no hardware. Exercise the actual IK iteration against a linear test model."""
import numpy as np,sys,types
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
v=types.ModuleType('v2')
v.L=.18
v.rv=lambda r:np.zeros(3)
sys.modules['v2']=v
from solver import Local
class Linear(Local):
    def __init__(self):
        self.actual=np.zeros(44)
        self.limits=np.tile([-2.,2.],(44,1))
        self.mode=[None,None]
        self.block=[set(),set()]
        self.gap=[0,0]
        self.note=['','']
    def fk(self,q): self.q=q
    def pose(self,i):
        T=np.eye(4)
        T[:3,3]=self.q[22*i:22*i+3]
        return T
    def jac(self,name,p):
        j=np.zeros((6,44))
        a=22*'rl'.index(name[0])
        j[:,a:a+6]=np.eye(6)
        return j[:3],j[3:]
    def near(self,*args,**kw): return {}
m=Linear()
for i in range(2):
    T=np.eye(4)
    T[0,3]=.02
    q,ok=m.step(m.actual,i,T)
    assert ok and np.allclose(q,[.02,0,0,0,0,0],atol=1e-5)
    T[0,3]=1
    assert not m.step(m.actual,i,T)[1]
print('Offline IK both arms OK')
