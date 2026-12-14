"""Estimate independent tracker-to-casing rotations and jointly fit both translations."""
from datetime import datetime
from common import *

def convert(pair, initial):
    t,h = pair
    return t,apply(np.linalg.inv(t @ initial),h)

def fit_translation(contacts, q):
    blocks, rhs = [], []
    for c in contacts:
        l,fl = c['left']
        r,fr = c['right']
        rl,rr = l[:3,:3],r[:3,:3]
        blocks.append(np.column_stack((rl,-rr)))
        rhs.append(r[:3,3]-l[:3,3]+rr@q['right']@fr[0]-rl@q['left']@fl[0])
    a,b = np.vstack(blocks),np.concatenate(rhs)
    x,_,rank,sv = np.linalg.lstsq(a,b,rcond=None)
    print('平移矩阵奇异值',np.round(sv,3))
    if rank!=6 or sv[-1]/sv[0]<.08:
        raise ValueError('相对转轴或角度变化不足')
    return {s:pose(q[s],v) for s,v in zip(SIDES,x.reshape(2,3))}

def distance(c,offset):
    p = [apply(c[s][0] @ offset[s],c[s][1][0]) for s in SIDES]
    return np.linalg.norm(p[0]-p[1])*1000

def main():
    cap = Capture()
    initial = {s:xml(BASE,s) for s in SIDES}
    def read(prompt):
        raw = stable(cap,prompt)
        return {s:convert(raw[s],initial[s]) for s in SIDES}
    directions = {s:([],[]) for s in SIDES}
    z = np.array([0.,0.,1.])
    for repeat in range(2):
        for flat,prompt in [(True,'双手摊平掌心向下，中指伸直'),(False,'双手中指伸直，从指根指向正上方')]:
            c = read(f'第 {repeat+1} 轮：'+prompt)
            for s in SIDES:
                t,(tip,mid,idx,ring) = c[s]
                forward = unit(tip-mid)
                normal = unit(np.cross(forward,idx-ring)) * (1 if s=='right' else -1)
                source,dest = directions[s]
                source.append(normal if flat else forward)
                dest.append(t[:3,:3].T @ z)
    q = {}
    for s,(src,dst) in directions.items():
        if min(np.linalg.norm(np.cross(a,b)) for a,b in [(src[0],src[1]),(dst[0],dst[1])])<.7:
            raise SystemExit(s+' 两类方向分离不足，请重采')
        rot,_ = Rot.align_vectors(dst,src)
        angles = np.rad2deg(np.arccos(np.clip(np.sum(rot.apply(src)*np.array(dst),axis=1),-1,1)))
        print(s,'四次方向残差（度）',np.round(angles,1))
        if max(angles)>8:
            raise SystemExit('方向观测不一致，请重采')
        q[s] = rot.as_matrix()
    while True:
        contacts = [read(p) for p in ('自然姿态，左右中指尖轻触',
                    '一手明显翻掌后，两中指尖重新轻触',
                    '改变两手接近夹角，沿另一轴转动，再用中指尖轻触')]
        try:
            result = fit_translation(contacts,q)
            break
        except ValueError as exc:
            print(exc,'；重采后三姿势')
    train = [distance(c,result) for c in contacts]
    validation = read('独立验收：另选一个未用于拟合的姿态，中指尖轻触')
    old,new = distance(validation,initial),distance(validation,result)
    print('拟合三次距离 mm',np.round(train,1),f'；独立验收 旧 {old:.1f} / 新 {new:.1f} mm')
    out = Path(__file__).resolve().parent / datetime.now().strftime('candidate-%Y%m%d-%H%M%S')
    out.mkdir()
    for s in SIDES:
        xml(out,s,result[s])
    print('候选 XML:',out)
    if max(train)>8 or new>10 or new>old+3:
        print('本轮残差偏大或较旧值退化，建议重采。')
if __name__=='__main__':
    main()
