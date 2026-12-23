"""One-way LEAP telemetry and MANUS vibration. No actuator commands."""
import os, sys, time, json, math, socket, subprocess
from pathlib import Path

SIDES = ("right", "left")
ZERO = [0.0]*5
TTL = .18
clock = time.monotonic

class Feed:
    def __init__(self):
        self.sock = self.proc = None
        if os.getenv("LEAP_TOUCH", "off") == "off":
            return
        try:
            self.sock, child = socket.socketpair(type=socket.SOCK_DGRAM)
            self.sock.setblocking(False)
            with child:
                self.proc = subprocess.Popen(["bash","run.sh","touch-worker",str(child.fileno())],
                                             pass_fds=(child.fileno(),))
        except Exception as exc:
            print("Touch unavailable:", exc, flush=True)

    def pulse(self):
        if self.proc is None:
            return
        if self.proc.poll() is not None:
            print("Touch worker exited, feedback disabled", flush=True)
            self.proc = None
            return
        try:
            self.sock.send(str(clock()).encode())
        except OSError:
            pass

    def close(self):
        if self.sock:
            try:
                self.sock.send(b"stop")
            except OSError:
                pass
            self.sock.close()
        if self.proc:
            try:
                self.proc.wait(timeout=.7)
            except subprocess.TimeoutExpired:
                self.proc.terminate()

def choose(graph, side, override=""):
    names = [n for n,t in graph if n.endswith("/leap_pos_vel_eff")
             and "leap_hand/srv/LeapPosVelEff" in t
             and (n == override if override else side in n.lower().split("/")[:-1])]
    return names[0] if len(names)==1 else None

def route(side, state, now):
    found = [i for i,(s,t) in state.items() if s==side and 0<=now-t<.2]
    return found[0] if len(found)==1 else None

def next_tick(previous, now, period):
    # Maintain cadence without replaying missed cycles.
    return previous+period if 0 <= now-previous < period*.5 else now+period

class Hand:
    def __init__(self, divisor=1.34, low=65., high=250., cap=.5):
        if not (0<divisor<math.inf and 0<=low<high<math.inf and 0<cap<=1):
            raise ValueError("invalid current scale, thresholds or cap")
        self.divisor,self.low,self.high,self.cap = divisor,low,high,cap
        self.clear()

    def clear(self):
        self.at = -math.inf
        self.level = ZERO.copy()

    def update(self, stamp, now, pos, vel, effort):
        if not 0<=now-stamp<TTL or not all(len(x)==16 and all(map(math.isfinite,x)) for x in (pos,vel,effort)):
            self.clear()
            raise ValueError("invalid or stale LEAP response")
        ma = [v/self.divisor for v in effort]
        if stamp-self.at>=TTL:
            self.clear()
        # LEAP numeric order index, middle, ring, thumb -> MANUS thumb first.
        for finger,start in enumerate((12,0,4,8)):
            load = max(abs(ma[j]) for j in range(start,start+4))
            target = self.cap*min(1.,max(0.,(load-self.low)/(self.high-self.low)))
            self.level[finger] = target
        self.at = stamp
        return ma

    def output(self, now, pulse):
        return self.level.copy() if 0<=now-self.at<TTL and 0<=now-pulse<TTL else ZERO.copy()

def worker():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from leap_hand.srv import LeapPosVelEff
    from manus_ros2_msgs.msg import ManusGlove, ManusVibrationCommand
    mode = os.environ["LEAP_TOUCH"]
    if mode not in ("log","on"):
        raise ValueError("LEAP_TOUCH=off/log/on")
    ids = {int(os.environ["MANUS_"+s.upper()+"_GLOVE_ID"],0)&0xffffffff:s for s in SIDES}
    if len(ids)!=2:
        raise ValueError("duplicate glove IDs")
    hands = {s:Hand(float(os.getenv("EFFORT_DIV_"+s.upper(),"1.34")),
                    float(os.getenv("TOUCH_LOW_MA","65")),float(os.getenv("TOUCH_HIGH_MA","250")),
                    float(os.getenv("TOUCH_CAP",".5"))) for s in SIDES}
    hz = float(os.getenv("TOUCH_HZ","100"))
    if not 1<=hz<=100:
        raise ValueError("TOUCH_HZ must be 1..100")
    parent = os.getppid()
    sock = socket.socket(fileno=int(sys.argv[1]))
    sock.setblocking(False)
    rclpy.init(args=[])
    node = rclpy.create_node("leap_load_feedback")
    state,clients,pending,due,pubs = {},{},{},dict.fromkeys(SIDES,0.),[]
    def observe(i,m):
        state[i]=(ids.get(m.glove_id & 0xffffffff),clock())
    def emit(i,values):
        msg=ManusVibrationCommand()
        msg.intensities=values
        pubs[i].publish(msg)
    for i in range(2):
        base=f"/manus_glove_{i}"
        node.create_subscription(ManusGlove,base,lambda m,i=i:observe(i,m),qos_profile_sensor_data)
        pubs.append(node.create_publisher(ManusVibrationCommand,base+"/vibration_cmd",1))
    pulse=-math.inf
    scan=publish=0.
    last=dict.fromkeys(SIDES,None)
    count=dict.fromkeys(SIDES,0)
    report=clock()
    path=Path("runtime")/f"touch_{time.time_ns()}.jsonl"
    print("LEAP feedback",mode,path,flush=True)
    try:
        with path.open("x",buffering=1) as log:
            while rclpy.ok() and os.getppid()==parent and parent!=1:
                rclpy.spin_once(node,timeout_sec=.001)
                while True:
                    try:
                        data=sock.recv(64)
                    except BlockingIOError:
                        break
                    if data==b"stop": return
                    pulse=float(data)
                now=clock()
                if now>=scan:
                    scan=now+3
                    graph=node.get_service_names_and_types()
                    names={s:choose(graph,s,os.getenv("LEAP_SERVICE_"+s.upper(),"")) for s in SIDES}
                    if not all(names.values()) or names["right"]==names["left"]:
                        node.get_logger().warn("Missing/ambiguous LEAP services: "+str(names))
                        names={}
                    for s,h in hands.items():
                        if s in clients and clients[s][0]!=names.get(s):
                            node.destroy_client(clients.pop(s)[1])
                            pending.pop(s,None)
                            h.clear()
                        if s in names and s not in clients:
                            clients[s]=(names[s],node.create_client(LeapPosVelEff,names[s]))
                            print(s,names[s],flush=True)
                for s,(name,c) in clients.items():
                    h=hands[s]
                    if s in pending:
                        sent,f=pending[s]
                        if f.done():
                            del pending[s]
                            try:
                                r=f.result()
                                p,v,e=map(list,(r.position,r.velocity,r.effort))
                                ma=h.update(sent,now,p,v,e)
                            except Exception as exc:
                                h.clear()
                                node.get_logger().warn(str(exc))
                            else:
                                interval=None if last[s] is None else (now-last[s])*1000
                                last[s]=now
                                count[s]+=1
                                log.write(json.dumps(dict(side=s,interval_ms=interval,target_hz=hz,rtt_ms=(now-sent)*1000,service=name,request_mono=sent,
                                    received_mono=now,ros_ns=node.get_clock().now().nanoseconds,
                                    position=p,velocity=v,effort=e,estimated_mA=ma,
                                    divisor=h.divisor,level=h.level,mode=mode))+"\n")
                        elif now-sent>=TTL:
                            c.remove_pending_request(f)
                            del pending[s]
                            h.clear()
                            due[s]=now+.5
                    if now-pulse>=TTL:
                        h.clear()
                    elif s not in pending and now>=due[s] and c.service_is_ready():
                        due[s]=next_tick(due[s],now,1/hz)
                        pending[s]=(now,c.call_async(LeapPosVelEff.Request()))
                if now-report>=2:
                    if now-pulse<TTL or any(count.values()):
                        print("Valid samples Hz:", {s:round(count[s]/(now-report),1) for s in SIDES},flush=True)
                    report=now
                    count=dict.fromkeys(SIDES,0)
                if now>=publish and mode=="on":
                    publish=next_tick(publish,now,.01)
                    out=[ZERO.copy(),ZERO.copy()]
                    for s,h in hands.items():
                        i=route(s,state,now)
                        if i is not None:
                            out[i]=h.output(now,pulse)
                    for i,x in enumerate(out): emit(i,x)
    finally:
        if rclpy.ok() and mode=="on":
            for i in range(2): emit(i,ZERO.copy())
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        sock.close()

if __name__=="__main__":
    worker()
