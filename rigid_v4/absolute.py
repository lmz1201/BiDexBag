"""Fixed hand frame registration. Only XML data are read; no simulation engine."""
from pathlib import Path
import numpy as np
import json,xml.etree.ElementTree as ET

def unit(x):
    if np.linalg.norm(x)<1e-9: raise ValueError('degenerate hand')
    return x/np.linalg.norm(x)

def rot(axis,a):
    x,y,z=unit(axis)
    m=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return np.eye(3)+np.sin(a)*m+(1-np.cos(a))*m@m

def quat(q):
    w,x,y,z=unit(q)
    m=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return np.eye(3)+2*w*m+2*m@m

def vec(b,key,default='0 0 0'):
    return np.fromstring(b.get(key,default),sep=' ')

def old(scene):
    root=ET.parse(scene)
    world=root.find('worldbody')
    ready=vec(root.find(".//key[@name='ready']"),'qpos')
    q={}
    n=0
    for j in world.iter():
        if j.tag not in ('joint','freejoint'): continue
        if j.get('name','').startswith('arm_'): q[j.get('name')]=ready[n]
        n+=7 if j.tag=='freejoint' or j.get('type')=='free' else 1
    if len(q)!=12: raise ValueError('unexpected ready keyframe')
    bodies={}
    joints={}
    def walk(b,p,R):
        name=b.get('name','')
        p=p+R@vec(b,'pos')
        R=R@quat(vec(b,'quat','1 0 0 0'))
        for j in b.findall('joint'):
            key=j.get('name')
            joints[key]=p+R@vec(j,'pos')
            if key in q:
                if j.get('class') or b.get('childclass'): raise ValueError('unexpected joint class')
                R=R@rot(vec(j,'axis','0 0 1'),q[key])
        bodies[name]=p,R
        for c in b.findall('body'): walk(c,p,R)
    walk(world.find("body[@name='arm_frame']"),np.zeros(3),np.eye(3))
    for i,s in enumerate('rl'):
        p,R=bodies[s+'_fingertip_2']
        tip=p+R@np.array([0,.035 if i else -.035,.0145])
        x=unit(tip-bodies[s+'_mcp_joint_2'][0])
        a=bodies[s+'_mcp_joint'][0]-bodies[s+'_mcp_joint_3'][0]
        y=unit(a-x*(x@a))
        if np.cross(x,y)[2]<0:y=-y
        B=np.column_stack((x,y,np.cross(x,y)))
        pts=np.stack([joints[s+'_j'+str(j)] for j in range(12)])
        yield (pts-pts.mean(0))@B

def urdf_points(path):
    tree=ET.parse(path)
    edges={j.find('child').get('link'):j for j in tree.findall('joint')}
    for s in 'rl':
        def pose(link):
            if link==s+'h_palm_lower': return np.zeros(3),np.eye(3)
            j=edges[link]
            p,R=pose(j.find('parent').get('link'))
            o=j.find('origin')
            if o is None:return p,R
            x,y,z=vec(o,'rpy')
            return p+R@vec(o,'xyz'),R@rot(np.eye(3)[2],z)@rot(np.eye(3)[1],y)@rot(np.eye(3)[0],x)
        yield np.stack([pose(tree.find(f"./joint[@name='{s}h_joint_{j}']/child").get('link'))[0] for j in range(12)])

def basis(pts):
    across=unit(pts[1]-pts[9])
    along=unit(pts[7]-pts[6])
    x=unit(along-across*(along@across))
    return np.column_stack((x,across,np.cross(x,across)))

def fit(src,dst):
    C=basis(src)@basis(dst).T
    a=(src-src[1])@C
    b=dst-dst[1]
    errors=np.linalg.norm(a-b,axis=1)*1000
    print('Joint origin residuals mm',np.round(errors,4))
    if max(errors[[1,5,9]])>.1: raise ValueError('incompatible finger bases')
    for j in (2,6,10):
        x=a[j+1]-a[j]; y=b[j+1]-b[j]
        if np.linalg.norm((x-y)[[0,2]])>.0001: raise ValueError('incompatible finger links')
    return C

def load(v,urdf):
    axes=np.array(json.loads((v/'palm_axes.json').read_text()),float)
    if axes.shape!=(2,3,3) or not np.allclose(axes@axes.transpose(0,2,1),np.eye(3),atol=1e-5) or not np.allclose(np.linalg.det(axes),1): raise ValueError('palm_axes.json')
    pts=list(old(v/'model/teleop_scene.xml'))
    C=np.stack([fit(a,b) for a,b in zip(pts,urdf_points(urdf))])
    print('V3 palm to lab frame (right, left)',C,flush=True)
    return axes@C,pts,C

if __name__=='__main__':
    import sys
    for a,b in zip(old(sys.argv[1]),urdf_points(sys.argv[2])): print(fit(a,b))
