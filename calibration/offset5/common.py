"""Static-window capture. Transforms map local coordinates into parent coordinates."""
import os
import socket
import struct
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as Rot

BASE = Path(os.environ.get('MANUS_OFFSET_DIR', Path(__file__).resolve().parents[1] / 'offsets')).expanduser().resolve()
SIDES = ('left', 'right')
def glove_ids():
    ids = {}
    for side in SIDES:
        key = 'MANUS_' + side.upper() + '_GLOVE_ID'
        try:
            value = int(os.environ[key], 16)
        except (ValueError, KeyError):
            raise SystemExit(f'请设置十六进制手套编号 {key}')
        if value in ids or not 0 <= value <= 0xffffffff:
            raise SystemExit('左右手套编号必须不同且为 32 位无符号数')
        ids[value] = side
    return ids

# OSC right/forward/up -> publisher forward/left/up.
B = np.array([[0,1,0],[-1,0,0],[0,0,1.]])
# Dashboard right/up/forward -> publisher forward/left/up.
D = np.array([[0,0,1],[-1,0,0],[0,1,0.]])
def pose(r, p):
    t = np.eye(4)
    t[:3,:3], t[:3,3] = r, p
    return t

def apply(t, p):
    return p @ t[:3,:3].T + t[:3,3]

def xml(dir_, side, value=None):
    path = Path(dir_) / (side.title() + 'Offset.xml')
    if value is None:
        root = ET.parse(path)
        p, e = [np.array([float(root.findtext(g+'/'+a)) for a in 'XYZ'])
                for g in ('Translation','Rotation')]
        r = Rot.from_euler('zxy', e[[2,0,1]], degrees=True).as_matrix()
        return pose(D @ r @ D.T, D @ p / 1000)
    p = D.T @ value[:3,3] * 1000
    z,x,y = Rot.from_matrix(D.T @ value[:3,:3] @ D).as_euler('zxy', degrees=True)
    root = ET.Element('TrackerOffset')
    for group, vals in [('Translation',p),('Rotation',[x,y,z])]:
        node = ET.SubElement(root,group)
        for key,v in zip('XYZ',vals):
            ET.SubElement(node,key).text = f'{v:.10g}'
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)

def unit(v):
    n = np.linalg.norm(v)
    if n < 1e-6:
        raise ValueError('骨架方向退化')
    return v/n

def landmarks(msg):
    def finger(name):
        nodes = [n for n in msg.raw_nodes if n.chain_type.lower()==name]
        tip, = [n for n in nodes if 'tip' in n.joint_type.lower()]
        # Proximal joint is the base of the proximal phalanx (MCP).
        base, = [n for n in nodes if n.joint_type.upper() == 'PIP']
        return base, tip
    mid, tip = finger('middle')
    idx, _ = finger('index')
    ring, _ = finger('ring')
    def xyz(n):
        p = n.pose.position
        return [p.x,p.y,p.z]
    return np.array(list(map(xyz,[tip,mid,idx,ring])))

class Capture:
    def __init__(self):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from manus_ros2_msgs.msg import ManusGlove
        ids = glove_ids()
        self.ros = rclpy
        rclpy.init()
        self.node = rclpy.create_node('offset5_capture')
        self.sock = socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1',18445))
        self.sock.setblocking(False)
        self.h = {}
        self.t = {}
        def callback(msg):
            side = ids.get(msg.glove_id & 0xffffffff)
            if side:
                try:
                    self.h[side] = time.monotonic(), landmarks(msg)
                except ValueError as exc:
                    types = sorted({(n.chain_type,n.joint_type) for n in msg.raw_nodes})
                    raise RuntimeError(f'无法识别指骨节点 {types}') from exc
        for i in range(2):
            self.node.create_subscription(ManusGlove,f'/manus_glove_{i}',callback,qos_profile_sensor_data)

    def pump(self):
        self.ros.spin_once(self.node,timeout_sec=0.005)
        while True:
            try:
                packet = self.sock.recv(512)
            except BlockingIOError:
                break
            address = packet.split(b'\0',1)[0]
            for s in SIDES:
                if address == ('/libsurvive/tracker/'+s).encode() and len(packet)==68:
                    v = np.array(struct.unpack('>7f',packet[-28:]))
                    r = Rot.from_quat(v[3:]).as_matrix()
                    self.t[s] = time.monotonic(), pose(B @ r @ B.T, B @ v[:3])

    def take(self, prompt, sides=SIDES):
        input(prompt+'；保持静止，按回车后再保持约 2 秒 ')
        start = time.monotonic()
        rows = {s:[] for s in sides}
        prev = {}
        while time.monotonic()-start < 2:
            self.pump()
            now = time.monotonic()
            if now-start < .5:
                continue
            for s in sides:
                if s not in self.t or s not in self.h:
                    continue
                a,t = self.t[s]
                b,h = self.h[s]
                if now-min(a,b)>.04 or min(a,b)<start+.4:
                    continue
                old = prev.get(s,(-1,-1))
                if a>old[0] and b>old[1]:
                    rows[s].append((t,h))
                    prev[s] = a,b
        result = {}
        for s,data in rows.items():
            if len(data)<15:
                raise ValueError(f'{s} 只有 {len(data)} 对新样本，请检查 OSC 副本和 ROS 手套话题')
            ts,hs = map(np.stack,zip(*data))
            rs = Rot.from_matrix(ts[:,:3,:3])
            avg = rs.mean()
            p = np.median(ts[:,:3,3],axis=0)
            h = np.median(hs,axis=0)
            if (np.max(np.linalg.norm(ts[:,:3,3]-p,axis=1))>.005 or
                np.max((avg.inv()*rs).magnitude())>np.deg2rad(3) or
                np.max(np.linalg.norm(hs-h,axis=2))>.007 or not np.isfinite(hs).all()):
                raise ValueError(s+' 采样期间移动或数据无效，请重新采集')
            result[s] = pose(avg.as_matrix(),p), h
        return result

def stable(cap,prompt,sides=SIDES):
    while True:
        try:
            return cap.take(prompt,sides)
        except ValueError as exc:
            print(exc)
