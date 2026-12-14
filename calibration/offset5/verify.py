"""One hand at a time. Operator restarts the publisher with each temporary profile."""
import argparse
import tempfile
from common import *

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('side',choices=SIDES)
    side = parser.parse_args().side
    work = Path(tempfile.mkdtemp(prefix='verify-',dir=Path(__file__).resolve().parent))
    cap = Capture()
    original = {s:xml(BASE,s) for s in SIDES}
    reference = None
    results = []
    for mode in ('baseline','translation','rotation','restore'):
        current = original[side].copy()
        if mode=='translation':
            current[:3,3] += [.025,0,0]
        if mode=='rotation':
            current[:3,:3] = Rot.from_euler('y',18,degrees=True).as_matrix() @ current[:3,:3]
        folder = BASE
        if mode in ('translation','rotation'):
            folder = work / mode
            folder.mkdir()
            for s in SIDES:
                xml(folder,s,current if s==side else original[s])
        print(f'\n{mode}：在发布端终端停止旧进程，并执行：\n'
              f'ros2 run manus_ros2 manus_data_publisher --ros-args -p tracker_offset_dir:={folder}',flush=True)
        t,h = stable(cap,'确认当前两条 casing offset applied 后，保持手和手指固定',(side,))[side]
        local = apply(np.linalg.inv(t @ current),h)
        if reference is None:
            reference = local
            t0 = t
            continue
        # Compare in actual tracker coordinates to remove small rigid tracker movement.
        observed = apply(np.linalg.inv(t),h)
        baseline = apply(original[side],reference)
        predicted = apply(current,reference)
        d = lambda x: np.linalg.norm(x,axis=1)*1000
        error = float(max(d(observed-predicted)))
        signal = float(max(d(predicted-baseline)))
        movement = np.linalg.norm(t[:3,3]-t0[:3,3])*1000
        angle = np.rad2deg(Rot.from_matrix(t[:3,:3] @ t0[:3,:3].T).magnitude())
        ok = error<=5 and movement<=5 and angle<=3 and (mode=='restore' or signal>=10)
        print(f'{mode}: 预期最大变化 {signal:.1f} mm，四点最大预测误差 {error:.1f} mm，'
              f'Tracker 移动 {movement:.1f} mm / {angle:.1f}°，{"通过" if ok else "未通过"}')
        results.append(ok)
    if not all(results):
        raise SystemExit('验证未通过。检查侧别、手指稳定性、坐标转换及实际加载目录。')
    print(side+' 单手验证通过，发布端已按提示切回正式 XML。')
if __name__=='__main__':
    main()
