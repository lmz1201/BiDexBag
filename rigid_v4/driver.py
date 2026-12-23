"""ROS process. Only RobotReal owns the two control publishers."""
import sys,json,time,threading,math
import rclpy
from rclpy.executors import MultiThreadedExecutor
from grasp_real_core.robot.robot_real import RobotReal,LeapPosition,DUAL_JOINT_NAMES
if LeapPosition is None: raise ImportError('LeapPosition unavailable')
if '--check' in sys.argv:
    print('RobotReal import OK',len(DUAL_JOINT_NAMES))
    raise SystemExit
import socket
sock=socket.socket(fileno=int(sys.argv[1]))
execute='--execute' in sys.argv
class Robot(RobotReal):
    def wait_for_initialization(self):
        pass
    def start_live(self):
        super().wait_for_initialization()
    def _publish_robot_joint_pos_command(self,joint_pos):
        for side in ('right','left'):
            if self.node.count_publishers('/'+side+'/robot/ctrl/qpos_low_freq')!=1:
                raise RuntimeError('publisher conflict '+side)
        super()._publish_robot_joint_pos_command(joint_pos)

rclpy.init(args=[])
node=rclpy.create_node("native_manus_v311")
ex=MultiThreadedExecutor(num_threads=4)
ex.add_node(node)
threading.Thread(target=ex.spin,daemon=True).start()
try:
    robot=Robot(node,virtual_hardware=False,use_high_freq_interp=True,ctrl_freq=60,executor=ex)
    from touch import Feed
    feed=Feed() if execute else None
    live=False
    while True:
        line=sock.recv(65536)
        if not line: break
        msg=json.loads(line)
        if msg['names']!=list(robot.joint_names): raise ValueError('RobotReal order mismatch')
        if msg['op']=='start':
            if not execute or live: raise RuntimeError('incorrect mode')
            robot.start_live()
            live=True
        elif msg['op']=='send':
            q=msg['q']
            if not live or len(q)!=44 or not all(map(math.isfinite,q)): raise ValueError('bad target')
            robot.ctrl_joint_pos(q)
            feed.pulse()
        elif msg['op']!='read': raise ValueError(msg)
        a=robot.get_joint_pos()
        while not math.isfinite(robot.joint_feedback_age_sec()):
            time.sleep(.05)
            a=robot.get_joint_pos()
        sock.sendall(json.dumps(a.tolist(),allow_nan=False).encode())
finally:
    if globals().get('feed'): feed.close()
    ex.shutdown(timeout_sec=1)
    node.destroy_node()
    if rclpy.ok(): rclpy.shutdown()
