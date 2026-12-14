#!/usr/bin/env python3
"""VIVE Tracker 3.0 -> libsurvive Simple API -> MANUS Integrated 3.2.1.

python3 vive_to_core_ubuntu.py [--check]
Only the Integrated SDK receiver needs to enable OSC. No ROS environment needed.
"""
import argparse
import ctypes as C
import errno
import math
import os
from pathlib import Path
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time


ROOT = Path(os.environ.get("MANUS_ROOT", str(Path.home() / "manus"))).expanduser().resolve()
WS = ROOT / "vive_ws"
LIB_DIRS = (
    WS / "build/libsurvive_ros2/libsurvive-install/lib",
    WS / "install/libsurvive_ros2/lib",
)
FIELD_CONFIG = WS / "config/field/config.json"
TRACKERS = {}
GAP = 1.0  # Report lack of updates after one second.


def osc_string(value):
    data = value.encode("ascii") + b"\0"
    return data + b"\0" * (-len(data) % 4)


COORDS = b"".join(osc_string(s) for s in
                  ("/coordsystem", ",sssf", "right-handed", "z-up", "y-positive"))
COORDS += struct.pack(">f", 1)
HEADERS = {side: osc_string("/libsurvive/tracker/" + side) + osc_string(",fffffff")
           for side in ("left", "right")}


def pose_packet(side, pose):
    x, y, z = pose.Pos
    w, qx, qy, qz = pose.Rot
    if not all(math.isfinite(v) for v in (x, y, z, w, qx, qy, qz)):
        return None
    norm = math.hypot(w, qx, qy, qz)
    if not 0.7 < norm < 1.3:
        return None
    try:
        return HEADERS[side] + struct.pack(">7f", x, y, z, qx/norm, qy/norm, qz/norm, w/norm)
    except OverflowError:
        return None


def library_path(requested):
    if requested:
        return requested.resolve(strict=True)
    for directory in LIB_DIRS:
        for name in ("libsurvive.so.0", "libsurvive.so"):
            if (directory / name).is_file():
                return directory / name
    raise RuntimeError("找不到 libsurvive.so.0。请用 --lib 指定 518 上实际编译的共享库。")


def setup_loader(path):
    # ld.so reads LD_LIBRARY_PATH at process startup. Keep the selected build first.
    dirs = list(dict.fromkeys(str(p) for p in (path.parent, *LIB_DIRS) if p.is_dir()))
    old = os.environ.get("LD_LIBRARY_PATH", "").split(os.pathsep)
    wanted = os.pathsep.join(dirs + [p for p in old if p and p not in dirs])
    if wanted != os.environ.get("LD_LIBRARY_PATH"):
        env = dict(os.environ, LD_LIBRARY_PATH=wanted)
        os.execve(sys.executable, [sys.executable, *sys.argv], env)


def scalar_type(path):
    # The library's own ABI guard exits the caller on mismatch. Probe out of process
    # before allocating any pose buffer. No assumptions about another CMake tree.
    probe = ("import ctypes as c,sys; lib=c.CDLL(sys.argv[1]); "
             "f=lib.survive_verify_FLT_size; f.argtypes=[c.c_uint32]; "
             "f.restype=None; f(int(sys.argv[2]))")
    errors = []
    for scalar in (C.c_double, C.c_float):
        r = subprocess.run([sys.executable, "-c", probe, str(path), str(C.sizeof(scalar))],
                           capture_output=True, text=True, timeout=10)
        if r.returncode == 0:
            return scalar
        errors.append(r.stderr.strip() or f"exit {r.returncode}")
    raise RuntimeError("无法确认 libsurvive 的浮点 ABI 或加载依赖。\n" + "\n".join(errors))


class Survive:
    def __init__(self, path, scalar):
        class Pose(C.Structure):
            _fields_ = [("Pos", scalar * 3), ("Rot", scalar * 4)]
        self.Pose = Pose
        self.lib = C.CDLL(str(path), mode=C.RTLD_GLOBAL)
        ptr = C.c_void_p

        def bind(name, result, *args):
            fn = getattr(self.lib, "survive_simple_" + name)
            fn.restype, fn.argtypes = result, list(args)
            return fn

        self.init = bind("init", ptr, C.c_int, C.POINTER(C.c_char_p))
        self.start = bind("start_thread", None, ptr)
        self.running = bind("is_running", C.c_bool, ptr)
        self.updated = bind("get_next_updated", ptr, ptr)
        self.serial = bind("serial_number", C.c_char_p, ptr)
        self.name = bind("object_name", C.c_char_p, ptr)
        self.latest = bind("object_get_latest_pose", scalar, ptr, C.POINTER(Pose))
        self.close = bind("close", None, ptr)


class Hand:
    def __init__(self):
        self.stamp = None
        self.last_sent = None
        self.restart_stamp = None
        self.sent = 0
        self.invalid = 0

    def fresh(self, stamp, now):
        if not math.isfinite(stamp) or stamp <= 0:
            self.invalid += 1
            return False
        if self.stamp is None or stamp > self.stamp:
            self.restart_stamp = None
            return True
        if stamp == self.stamp or now - self.last_sent < GAP:
            return False
        # A receiver can restart its device clock. Require progression on the
        # new timeline after a gap before accepting it, not one late sample.
        previous, self.restart_stamp = self.restart_stamp, stamp
        return previous is not None and previous < stamp

    def summary(self, now):
        if self.last_sent is None:
            return "等待首帧"
        age = now - self.last_sent
        return "有新位姿" if age < GAP else f"已 {age:.1f}s 无新位姿"


def stream(api, ctx, sock, dest, stopping, mirror=False):
    hands = {side: Hand() for side in TRACKERS.values()}
    next_coords = next_status = 0
    pose = api.Pose()
    linked = set()
    while not stopping():
        if not api.running(ctx):
            raise RuntimeError("libsurvive 采集线程已退出，请查看前面的驱动日志。")
        now = time.monotonic()
        if now >= next_coords:
            sock.sendto(COORDS, dest)
            next_coords = now + 1
        # Bound each drain so exit, coordinate announcements and health reporting
        # still run if one tracker continuously produces data.
        for _ in range(64):
            obj = api.updated(ctx)
            if not obj:
                break
            serial = (api.serial(obj) or b"").strip().upper()
            side = TRACKERS.get(serial)
            if side is None:
                continue
            if serial not in linked:
                name = (api.name(obj) or b"?").decode("ascii", "replace")
                print(f"{side} = {serial.decode()} ({name})", flush=True)
                linked.add(serial)
            hand = hands[side]
            stamp = api.latest(obj, C.byref(pose))
            now = time.monotonic()
            if not hand.fresh(stamp, now):
                continue
            packet = pose_packet(side, pose)
            if packet is None:
                hand.invalid += 1
                continue
            sock.sendto(packet, dest)
            if mirror:
                sock.sendto(packet, ("127.0.0.1", 18445))
            hand.stamp, hand.last_sent, hand.restart_stamp = stamp, now, None
            hand.sent += 1
        now = time.monotonic()
        if now >= next_status:
            print(" | ".join(f"{side}: {h.summary(now)}，已发 {h.sent}，无效 {h.invalid}"
                             for side, h in hands.items()), flush=True)
            next_status = now + 2
        time.sleep(0.002)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mirror-offset", action="store_true", help="额外向本机 UDP 18445 发送标定用位姿")
    parser.add_argument("--check", action="store_true", help="检查共享库、ABI、API 和配置，不打开 USB")
    parser.add_argument("--lib", type=Path, help="libsurvive.so.0 的绝对路径")
    parser.add_argument("--config", type=Path, default=FIELD_CONFIG, help="现场配置，运行时使用副本")
    parser.add_argument("--host", default="127.0.0.1", help="Integrated 接收程序地址")
    parser.add_argument("--port", type=int, default=8000, help="Integrated OSC UDP 端口")
    for side in ("left", "right"):
        parser.add_argument(f"--{side}-tracker", default=os.environ.get(f"VIVE_{side.upper()}_SERIAL"),
                            help=f"{side} tracker serial (or VIVE_{side.upper()}_SERIAL)")
    args = parser.parse_args()
    global TRACKERS
    if not args.left_tracker or not args.right_tracker:
        parser.error("需要左右 Tracker 的序列号")
    left, right = (s.strip().upper().encode("ascii") for s in (args.left_tracker, args.right_tracker))
    if not left or not right or left == right:
        parser.error("左右 Tracker 的序列号必须非空且不同")
    TRACKERS = {right: "right", left: "left"}
    if not sys.platform.startswith("linux"):
        parser.error("请在 Ubuntu 上运行")
    if not 1 <= args.port <= 65535:
        parser.error("--port 需在 1–65535 之间")
    lib = library_path(args.lib)
    setup_loader(lib)
    source = args.config.resolve(strict=True)
    if not source.read_bytes().strip():
        raise RuntimeError(f"配置文件为空：{source}")
    scalar = scalar_type(lib)
    api = Survive(lib, scalar)
    dest = socket.getaddrinfo(args.host, args.port, socket.AF_INET, socket.SOCK_DGRAM)[0][4]
    print(f"libsurvive={lib} (FLT={C.sizeof(scalar)*8} bit)\n配置={source}\n"
          f"Base Station 2.0 / MPFIT -> OSC {dest[0]}:{dest[1]}", flush=True)
    if args.check:
        print("检查通过。尚未打开 USB 或向 Core 发送数据。")
        return

    # Kernel releases the abstract socket even after a crash. It has no file on disk.
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as lock:
        try:
            lock.bind("\0manus-libsurvive-osc-" + str(os.getuid()))
        except OSError as exc:
            if exc.errno != errno.EADDRINUSE:
                raise
            raise RuntimeError("当前用户已启动这个桥接脚本。") from exc
        run_dir = ROOT / "osc"
        run_dir.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(prefix="vive-session-", dir=run_dir) as session:
            config = Path(session) / "config.json"
            shutil.copyfile(source, config)
            # Keep any relative files emitted by the driver inside the session.
            os.chdir(session)
            args_b = [b"vive_to_core", b"-c", os.fsencode(config), b"--poser", b"MPFIT",
                      b"--lighthouse-gen", b"2", b"--force-calibrate", b"0",
                      b"--light-relock-timeout", b"3"]  # Used by the 518 build.
            argv = (C.c_char_p * (len(args_b) + 1))(*args_b, None)
            stopped = False

            def stop(signum, frame):
                nonlocal stopped
                stopped = True

            signal.signal(signal.SIGINT, stop)
            signal.signal(signal.SIGTERM, stop)
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                ctx = api.init(len(args_b), argv)
                if not ctx:
                    raise RuntimeError("libsurvive 初始化失败，请查看驱动/插件/USB 日志。")
                try:
                    if not stopped:
                        api.start(ctx)
                        stream(api, ctx, sock, dest, lambda: stopped, mirror=args.mirror_offset)
                finally:
                    api.close(ctx)
                    os.chdir(run_dir)


if __name__ == "__main__":
    try:
        main()
    except (OSError, AttributeError, RuntimeError, subprocess.TimeoutExpired) as error:
        sys.exit(f"启动或采集失败：{error}")
