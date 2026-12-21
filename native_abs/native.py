import sys,os,time,json,socket,subprocess,contextlib
from pathlib import Path
if '/usr/lib/python3/dist-packages' not in sys.path:
    sys.path.append('/usr/lib/python3/dist-packages')
import numpy as np
from scipy.spatial.transform import Rotation
from model import Model,SIDES,NAMES,transform
from native_capture import capture,direction
from reference import StableReference
from manus_pivla_retarget import OLD,load_pi,Q0,palm,NAMES as RAW
from input_recovery import Monitor
from wrist_kalman import load_filters
from concurrent.futures import ThreadPoolExecutor
HERE=Path(__file__).resolve().parent
def sample(packet,s):
    t,p,r,m=packet[s]
    p,r,m=map(np.asarray,(p,r,m))
    if not 0<=time.monotonic()-t<=.35 or p.shape!=(3,) or r.shape!=(4,) or m.shape!=(8,3):
        raise ValueError('invalid MANUS sample')
    if not .7<np.linalg.norm(r)<1.3 or not np.isfinite(m).all() or not np.isfinite(p).all() or np.linalg.norm(p)<1e-6:
        raise ValueError('invalid MANUS pose')
    R=Rotation.from_quat(r).as_matrix()
    return p,R,(m-p)@R

from absolute import load,basis
from directions import directions
V=Path.home()/'manus/bag_teleop/rigid_v311'
SOURCE=OLD/'ws_ros2/src/my_robot_description/urdf/panda_leap_paxini.urdf'
if not SOURCE.is_file(): SOURCE=OLD/'assets/panda_leap_paxini.urdf'

def register(k):
    urdf=k.k.urdf_path
    k.signs=directions(SOURCE,urdf)
    mount,pts,C=load(V,urdf)
    for scale in (0.,.25,-.55):
        q=np.zeros(44)
        q[:6]=q[22:28]=np.array([1.,-.7,.4,.6,-.5,.8])*scale
        k.k.forward(q)
        for i,s in enumerate(SIDES):
            P=transform(k.k.wrist_pose(q,s))
            xyz=np.array([k.k.data.oMi[k.k.model.getJointId(f'{s[0]}h_joint_{n}')].translation.copy() for n in range(12)])
            np.testing.assert_allclose(P[:3,:3]@C[i].T@basis(pts[i]),basis(xyz),atol=1e-5)
    print('Fixed palm frames verified at 3 poses')
    return mount

def models():
    assert list(RAW)==[f'joint_{i}' for i in range(16)]
    api=load_pi()
    refs=[StableReference(SOURCE,api) for s in SIDES]
    for ref in refs:
        for _ in range(3):
            raw=ref.solve(ref.template)
            if raw.shape!=(16,) or not np.isfinite(raw).all(): raise ValueError('PiVLA')
        ref.state.qpos_last=Q0.copy()
    return refs

def newest(sock):
    buf=sock.recv(65535)
    sock.setblocking(False)
    try:
        for _ in range(64): buf=sock.recv(65535)
    except BlockingIOError: pass
    finally: sock.setblocking(True)
    return json.loads(buf)

def live(k,refs,filters,sock,io,execute):
    def call(op,q=None):
        io.sendall(json.dumps(dict(op=op,names=NAMES,q=None if q is None else q.tolist()),allow_nan=False).encode())
        buf=io.recv(65536)
        if not buf: raise RuntimeError('RobotReal stopped')
        actual=np.asarray(json.loads(buf),dtype=float)
        if actual.shape!=(44,) or not np.isfinite(actual).all(): raise ValueError('feedback')
        return actual
    def read(prompt):
        input(prompt+'，保持静止按回车 ')
        return capture(sock,SIDES,sample)
    print('实机反馈',call('read'))
    base=read('双手自然张开，掌心向下')
    up=direction(base,read('左手不动，右手向上约20 cm'))
    fwd=direction(base,read('从原点向前约20 cm，左手不动'))
    if abs(up@fwd)>.4: raise ValueError('标定方向不垂直')
    x=fwd-up*(up@fwd)
    x/=np.linalg.norm(x)
    A=np.stack([x,np.cross(up,x),up])
    align=[]
    for i,(_,_,points) in enumerate(base):
        z=points.copy()
        z[4]=0.
        align.append(palm(z,mirrored=i==1))
    start=read('双手摆到与实机一致的姿态，采集接管基准')
    def solve(i,m):
        out=refs[i].solve(m@align[i]@refs[i].basis.T*1.5)
        if out.shape!=(16,) or not np.isfinite(out).all(): raise ValueError('PiVLA failed')
        return out
    a=call('read')
    for i,s in enumerate(SIDES):
        measured=transform(k.k.wrist_pose(a,s))[:3,:3]
        goal=A@start[i][1]@k.mount_abs[i]
        print(s,'absolute angle gap deg',round(np.rad2deg(Rotation.from_matrix(goal@measured.T).magnitude()),2))
    test=a.copy()
    for i in range(2):
        k.fingers_for(test,i,solve(i,start[i][2]))
        sl=k.numeric[i]
        print(SIDES[i],'手指目标减实测 (度，电机顺序)',np.round(np.degrees(test[sl]-a[sl]),1))
    if execute:
        input('确认双手方向和姿态已对齐，保持静止，回车启动实验室初始化和控制 ')
        a=call('start')
    else: print('PREVIEW only')
    home=[transform(k.k.wrist_pose(a,s)) for s in SIDES]
    mount=k.mount_abs
    last=[time.monotonic()]*2
    monitor=Monitor()
    n=0
    tick=time.monotonic()
    with ThreadPoolExecutor(max_workers=2) as pool:
        while True:
            packet=newest(sock)
            q=a.copy()
            k.actual=a
            k.cache.clear()
            jobs={}
            goals={}
            for i,s in enumerate(SIDES):
                try: p,R,m=sample(packet,s)
                except (ValueError,KeyError,TypeError): continue
                t=packet[s][0]
                if t<=last[i]: continue
                last[i]=t
                flt=filters[s]
                if flt.stamp is None: flt.reset(t-.02,*start[i][:2])
                out=monitor.sample(i,t,p,R,start[i][0],flt)
                if out is None: continue
                if .02<np.linalg.norm(m,axis=1).max()<.40: jobs[i]=pool.submit(solve,i,m)
                p,R=out
                T=home[i].copy()
                T[:3,3]+=A@(p-start[i][0])
                T[:3,:3]=A@R@mount[i]
                goals[i]=T
            if not goals:
                a=call('read')
                continue
            for i,T in goals.items():
                arm,ok=k.step(q,i,T)
                if ok: q[22*i:22*i+6]=arm
            for i,job in jobs.items(): k.fingers_for(q,i,job.result())
            a=call('send',q) if execute else call('read')
            n+=1
            now=time.monotonic()
            if now-tick>=1:
                print('LIVE' if execute else 'PREVIEW',round(n/(now-tick),1),'Hz',k.mode,
                      'R6 R16 L6 L16 max delta deg',
                      [round(float(np.max(abs(np.degrees(q[l:h]-a[l:h])))),2) for l,h in [(0,6),(6,22),(22,28),(28,44)]],flush=True)
                tick,n=now,0

def main():
    k=Model()
    k.verify()
    k.mount_abs=register(k)
    filters=load_filters()
    refs=models()
    print('PiVLA, Kalman OK. MuJoCo imported:', 'mujoco' in sys.modules,flush=True)
    if '--check' in sys.argv: return
    execute='--execute' in sys.argv
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.bind(('127.0.0.1',18444))
        io,child=socket.socketpair(type=socket.SOCK_SEQPACKET)
        with io,child:
            proc=subprocess.Popen(['bash',str(HERE/'run.sh'),'ros',str(child.fileno())]+(['--execute'] if execute else []),pass_fds=(child.fileno(),))
            child.close()
            try: live(k,refs,filters,sock,io,execute)
            finally:
                io.close()
                try: proc.wait(timeout=3)
                except subprocess.TimeoutExpired: proc.terminate();proc.wait()
if __name__=='__main__': main()
