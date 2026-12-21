from absolute import ET,vec,rot,unit,np

def axes(path,prefix,mirror):
    root=ET.parse(path)
    joints={j.find('child').get('link'):j for j in root.findall('joint')}
    def pose(link):
        if link not in joints:return np.zeros(3),np.eye(3)
        j=joints[link]
        p,R=pose(j.find('parent').get('link'))
        o=j.find('origin')
        if o is None:return p,R
        x,y,z=vec(o,'rpy')
        return p+R@vec(o,'xyz'),R@rot(np.eye(3)[2],z)@rot(np.eye(3)[1],y)@rot(np.eye(3)[0],x)
    points=[]; w=[]
    for n in range(16):
        j=root.find(f"./joint[@name='{prefix}joint_{n}']")
        p,R=pose(j.find('child').get('link'))
        points.append(p)
        w.append(R@unit(vec(j.find('axis'),'xyz')))
    x=unit(points[7]-points[5])
    a=points[1]-points[9]
    y=unit(a-x*(x@a))
    B=np.column_stack((x,y,np.cross(x,y)*(-1 if mirror else 1)))
    return np.linalg.det(B)*(np.array(w)@B)

def directions(source,lab,prefix=''):
    old=axes(source,prefix,False)
    out=[]
    for s in 'rl':
        score=np.sum(old*axes(lab,s+'h_',s=='l'),axis=1)
        print(s,'axis scores',np.round(score,3),'negative',np.flatnonzero(score<0))
        if not np.all(np.abs(score)>.9): raise ValueError('finger axis mismatch')
        out.append(np.sign(score))
    return out
