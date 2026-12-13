import hashlib
from pathlib import Path,PurePosixPath
import zipfile
import shutil
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

NAME="dual_ur5_leap_bag2_apple_20261105"
ZIP_SHA="075538c8d15eee0585d5138ee266942aa4a49bffe4bf7089d66248ace4f9e7cd"
ARM=("shoulder_pan","shoulder_lift","elbow","wrist_1","wrist_2","wrist_3")
JOINTS=tuple(n for i,s in enumerate("rl") for n in (
    *(f"arm_{i}_{a}_joint" for a in ARM),*(f"{s}_j{j}" for j in range(16))))
SIDES=("right","left")
CHUNKS=(slice(0,22),slice(22,44))
ARM_IDX=(slice(0,6),slice(22,28))
FINGER_IDX=(slice(6,22),slice(28,44))

def unit(x):
    n=np.linalg.norm(x)
    if not np.isfinite(n) or n<1e-8:
        raise ValueError("方向向量退化")
    return x/n

def source_model(archive, target):
    with archive.open("rb") as f:
        if hashlib.sha256(f.read()).hexdigest()!=ZIP_SHA:
            raise ValueError("ZIP 不匹配已检查的版本")
    with zipfile.ZipFile(archive) as z:
        prefix=NAME+"/"
        for member in z.infolist():
            if not member.filename.startswith(prefix) or member.is_dir():
                continue
            rel=PurePosixPath(member.filename[len(prefix):])
            if rel.is_absolute() or ".." in rel.parts or not rel.parts:
                raise ValueError("压缩包资源路径异常")
            if str(rel)!="scene.xml" and rel.parts[0] not in ("meshes","textures"):
                continue
            dst=target.joinpath(*rel.parts)
            dst.parent.mkdir(parents=True,exist_ok=True)
            with z.open(member) as src,dst.open("xb") as f:
                shutil.copyfileobj(src,f)
    scene=target/"scene.xml"
    tree=ET.parse(scene)
    contact=tree.getroot().find("contact")
    n=0
    for e in list(contact):
        if e.tag=="exclude" and {e.get("body1","")[:6],e.get("body2","")[:6]}=={"arm_0_","arm_1_"}:
            contact.remove(e)
            n+=1
    if n!=36:
        raise ValueError(f"双臂碰撞排除数与已检查场景不同：{n}")
    new=target/"teleop_scene.xml"
    tree.write(new,encoding="utf-8",xml_declaration=True)
    return new

def arr(x):
    return " ".join(f"{v:.17g}" for v in x)

def compact(m):
    root=ET.Element("mujoco")
    ET.SubElement(root,"compiler",angle="radian")
    world=ET.SubElement(root,"worldbody")
    parents={}
    for b in range(1,m.nbody):
        parents.setdefault(int(m.body_parentid[b]),[]).append(b)
    def add(i,p):
        el=ET.SubElement(p,"body",name=m.body(i).name,pos=arr(m.body_pos[i]),quat=arr(m.body_quat[i]))
        k=int(m.body_jntadr[i])
        for j in range(k,k+m.body_jntnum[i]):
            if m.jnt_type[j]!=mj.mjtJoint.mjJNT_HINGE:
                raise ValueError("机械臂模型中出现非旋转关节")
            ET.SubElement(el,"inertial",pos="0 0 0",mass=".1",diaginertia=".001 .001 .001")
            ET.SubElement(el,"joint",name=m.joint(j).name,axis=arr(m.jnt_axis[j]),pos=arr(m.jnt_pos[j]),
                          ref=str(m.qpos0[m.jnt_qposadr[j]]),
                          **({"range":arr(m.jnt_range[j])} if m.jnt_limited[j] else {}))
        for child in parents.get(i,[]):
            add(child,el)
    i=m.body("arm_frame").id
    if m.body_parentid[i]!=0:
        raise ValueError("arm_frame 不再直接挂在世界坐标系")
    add(i,world)
    return mj.MjModel.from_xml_string(ET.tostring(root,encoding="unicode"))

class Kin:
    def __init__(self,m,ready):
        self.m=compact(m)
        self.d=mj.MjData(self.m)
        if self.m.nq!=44:
            raise ValueError("紧凑运动学模型不是 44 个标量关节")
        j=np.array([self.m.joint(n).id for n in JOINTS])
        self.a=self.m.jnt_qposadr[j]
        self.v=self.m.jnt_dofadr[j]
        self.limits=self.m.jnt_range[j].copy()
        self.start=np.asarray(ready).copy()
        self.flat=self.start.copy()
        self.flat[6:18]=self.flat[28:40]=0.
        self.flat[18:22]=np.array([.0,-.20,.12,.10])
        self.flat[40:44]=-self.flat[18:22]
        self.fk(self.flat)
        self.rot=[]
        for s in "rl":
            p,b=self.body(f"{s}_hand_base_link")
            tip=self.finger(i="rl".index(s), which=2)[0]
            mid=self.body(f"{s}_mcp_joint_2")[0]
            x=unit(tip-mid)
            a=self.body(f"{s}_mcp_joint")[0]-self.body(f"{s}_mcp_joint_3")[0]
            y=unit(a-x*(x@a))
            if np.cross(x,y)[2]<0: y=-y
            self.rot.append(b.T@np.column_stack((x,y,np.cross(x,y))))

    def fk(self,q):
        self.d.qpos[self.a]=q
        mj.mj_kinematics(self.m,self.d)
        mj.mj_comPos(self.m,self.d)

    def body(self,n):
        b=self.d.body(n)
        return b.xpos.copy(),b.xmat.reshape(3,3).copy()

    def pose(self,i):
        p,b=self.body("rl"[i]+"_hand_base_link")
        t=np.eye(4)
        t[:3,3],t[:3,:3]=p,b@self.rot[i]
        return t

    def jac(self,n,p):
        j,k=np.zeros((3,44)),np.zeros((3,44))
        mj.mj_jac(self.m,self.d,j,k,p,self.m.body(n).id)
        return j[:,self.v],k[:,self.v]

    def finger(self,i,which):
        s="rl"[i]
        tip=(f"{s}_thumb_fingertip",f"{s}_fingertip",f"{s}_fingertip_2",f"{s}_fingertip_3")[which]
        # Distal collision pad center from this exported scene, not an old-model wrist or marker.
        v=np.array([0.,-.043,.0145]) if which==0 else np.array([0.,-.035,.0145])
        if which==0: v[2]=-.0145
        if i:
            v[1]*=-1
        p,b=self.body(tip)
        return p+b@v,tip

    def rebase_check(self,m,d,q,atol=1e-7):
        self.fk(q)
        for i,s in enumerate("rl"):
            for n in (f"{s}_hand_base_link",f"{s}_fingertip_2",f"arm_{i}_forearm_link"):
                a=d.body(n)
                p,b=self.body(n)
                if not (np.allclose(p,a.xpos,atol=atol) and np.allclose(b.ravel(),a.xmat,atol=atol)):
                    raise ValueError(f"运动学副本与完整场景不一致：{n}")
