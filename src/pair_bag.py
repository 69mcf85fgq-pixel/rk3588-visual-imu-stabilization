"""Record the three live topics to a private MCAP. Never touches CAN or UVC."""
import fcntl
import hashlib
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
import uuid
from bisect import bisect_left

from dual_probe import ROOT, LIMIT
from capture_quality import usable_clip
from ros_pair import IMAGE, RAW, FUSED, Imu, CompressedImage, rclpy, qos, SignalHandlerOptions
from imu_bag import bag, storage, OPTIONS, stamp, deserialize_message

TOPICS = {IMAGE: CompressedImage, RAW: Imu, FUSED: Imu}
BAGS = ROOT / "bags"
LATEST = BAGS / "latest.txt"
RESERVE = 512 * 1024**2
MAX_BYTES = 512 * 1024**2


def choose(arg=None):
    if arg is None:
        if not LATEST.is_file():
            raise SystemExit("还没有联合录制。请先在 ros-live 窗口按 B。")
        path = BAGS / LATEST.read_text().strip()
    else:
        path = Path(arg)
    if not (path/"metadata.yaml").is_file():
        raise SystemExit("未找到录制目录中的 metadata.yaml")
    return path.resolve()


def reader(path):
    r = bag.SequentialReader()
    r.open(storage(path), OPTIONS)
    return r


def entries(path):
    r = reader(path)
    try:
        while r.has_next():
            topic, data, when = r.read_next()
            if topic not in TOPICS:
                raise ValueError("请选择三路联合录制的包")
            yield topic, data, when
    finally:
        r.close()


def nearest(times, t):
    i = bisect_left(times, t)
    ts = times[max(0, i-1):i+1]
    p = min(ts, key=lambda s: abs(s-t), default=None)
    return p if p is not None and abs(p-t) <= LIMIT*1000 else None


class Index:
    """Only keep time, orientation, and optional hashes. JPEGs stay on disk."""
    def __init__(self, path, hashes=False):
        self.path = path
        self.frames, self.arrivals = [], []
        self.poses = {}
        self.hashes = {key: [] for key in TOPICS}
        raw = set()
        last = dict.fromkeys(TOPICS, 0)
        first = end = None
        for key, data, when in entries(path):
            if first is None:
                first = when
            if end is not None and when < end:
                raise ValueError("录制时钟回退")
            end = when
            msg = deserialize_message(data, TOPICS[key])
            s = stamp(msg)
            if s <= last[key]:
                raise ValueError(f"{key} 时间戳未递增")
            last[key] = s
            if hashes:
                self.hashes[key].append(hashlib.sha256(data).digest())
            if key == IMAGE:
                if msg.format != "jpeg" or msg.data[:2].tobytes() != b"\xff\xd8":
                    raise ValueError("无效 JPEG")
                self.frames.append(s)
                self.arrivals.append(when)
            elif key == RAW:
                raw.add(s)
            else:
                o = msg.orientation
                q = (o.w, o.x, o.y, o.z)
                if not math.isclose(math.hypot(*q), 1., abs_tol=1e-6):
                    raise ValueError("无效姿态")
                self.poses[s] = q
        self.duration = (end-first)/1e9 if first is not None else 0.
        self.common = sorted(raw.intersection(self.poses))
        self.matches = [nearest(self.common, s) for s in self.frames]
        self.errors = sorted(abs(p-t)/1e6 for p,t in zip(self.matches,self.frames) if p is not None)
        self.raw_count = len(raw)

    def report(self):
        print(self.path)
        print(f"{self.duration:.2f} s  JPEG={len(self.frames)}  raw={self.raw_count}  "
              f"fused={len(self.poses)}  同时间戳={len(self.common)}  "
              f"图像配对={len(self.errors)}/{len(self.frames)}")
        if self.errors:
            print(f"已配对帧 |Δt| P95={self.errors[math.ceil(.95*len(self.errors))-1]:.2f} ms")
        if not self.frames or not self.errors:
            raise SystemExit("未取得可配对的三路数据，未更新默认回放。")


def record(seconds):
    if not 2 <= seconds <= 60:
        raise SystemExit("录制时长为 2～60 整秒。")
    os.umask(0o077)
    BAGS.mkdir(exist_ok=True, mode=0o700)
    lock = (BAGS/".record.lock").open("a")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise SystemExit("已经在录制。")
    if shutil.disk_usage(BAGS).free < RESERVE + 16*1024**2:
        raise SystemExit("剩余空间不足，未录制。")
    path = BAGS / ("pair-"+uuid.uuid4().hex[:12])
    stop = False
    def request_stop(*_):
        nonlocal stop
        stop = True
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, request_stop)
    writer = None
    total = 0
    start = None
    origin = time.time_ns()-time.monotonic_ns()
    # The last topic to appear is usually fused. Keep the corresponding
    # raw sample instead of dropping it while waiting for calibration.
    pending = {}
    last = {}
    image_seen = False
    draining = False
    def save(topic, data):
        nonlocal writer, start, total, image_seen
        now = time.monotonic_ns()
        if draining and topic == IMAGE:
            return
        if topic != IMAGE:
            ts = stamp(deserialize_message(data, Imu))
            last[topic] = ts
        if writer is None:
            if topic == IMAGE:
                image_seen = True
                return
            pending[topic] = (now, data)
            if not image_seen or last.get(RAW) != last.get(FUSED):
                return
            writer = bag.SequentialWriter()
            writer.open(storage(path), OPTIONS)
            for i,(k,cls) in enumerate(TOPICS.items(),1):
                writer.create_topic(bag.TopicMetadata(id=i, name=k,
                    type="sensor_msgs/msg/"+cls.__name__, serialization_format="cdr"))
            start = now/1e9
            # Optional private pipe to the GUI. Start the guide only when the
            # writer has received all topics, not when ROS is still starting.
            notify=os.environ.pop("K8C_REC_START_FD",None)
            if notify is not None:
                with os.fdopen(int(notify),"wb") as pipe:
                    try:
                        os.write(pipe.fileno(),str(now).encode("ascii"))
                    except BrokenPipeError:
                        pass
            print("正在录制", path, flush=True)
            for key,(at,payload) in sorted(pending.items(),key=lambda item:item[1][0]):
                writer.write(key,payload,origin+at)
                total += len(payload)
            pending.clear()
            return
        writer.write(topic, data, origin + now)
        total += len(data)

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("k8c_pair_recorder")
    try:
        for k, cls in TOPICS.items():
            node.create_subscription(cls, k, lambda data, key=k: save(key,data), qos, raw=True)
        print("等待图像、原始六轴与姿态，静置到实时跟随。Ctrl+C 提前结束。",flush=True)
        deadline = time.monotonic()+12
        poll = 0.
        while not stop:
            now = time.monotonic()
            if start is None and now >= deadline:
                break
            if start is not None and now-start >= seconds:
                break
            if now >= poll:
                poll = now+.25
                if shutil.disk_usage(BAGS).free < RESERVE+8*1024**2:
                    print("接近 512 MiB 空间预留，提前结束。")
                    break
            if total >= MAX_BYTES:
                print("单包数据达到 512 MiB，提前结束。")
                break
            rclpy.spin_once(node, timeout_sec=.03)
        if writer is not None:
            # Give the last JPEG a real sample on its far side if available.
            draining = True
            previous = max(last.values())
            until = time.monotonic()+.09
            while time.monotonic()<until:
                rclpy.spin_once(node, timeout_sec=.006)
                if last[RAW] == last[FUSED] and last[RAW] > previous:
                    break
    finally:
        try:
            if writer is not None:
                writer.close()
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    if start is None:
        raise SystemExit("未收到完整三路话题，请先启动 ros-live。保留原默认包。")
    index = Index(path)
    index.report()
    if not usable_clip(index.frames,index.errors):
        print("已保留短包，图像跨度不足 1.5 秒或有效配对少于 10 帧，未更换默认回放。",flush=True)
        raise SystemExit(3)
    tmp = BAGS/(path.name+".tmp")
    tmp.write_text(path.name+"\n")
    tmp.replace(LATEST)
    print("已保存，可运行 bash run.sh bag-view")


def play_args(path):
    return ["ros2","bag","play",str(path),"--disable-keyboard-controls","--delay","1",
            "--topics",*TOPICS,"--remap",*[t+":=/replay"+t for t in TOPICS]]


def check(index):
    seen = {k:[] for k in TOPICS}
    rclpy.init(args=[])
    node = rclpy.create_node("k8c_pair_replay_check")
    child = None
    try:
        for k, cls in TOPICS.items():
            node.create_subscription(cls, "/replay"+k,
                lambda data,key=k: seen[key].append(hashlib.sha256(data).digest()), qos, raw=True)
        child = subprocess.Popen(play_args(index.path))
        deadline = time.monotonic()+index.duration+12
        end = None
        while time.monotonic()<deadline:
            rclpy.spin_once(node, timeout_sec=.025)
            if child.poll() is not None:
                if end is None:
                    end = time.monotonic()
                if seen==index.hashes or time.monotonic()-end>1:
                    break
        for k, expected in index.hashes.items():
            print("/replay"+k, f"{len(seen[k])}/{len(expected)}",
                  "MATCH" if seen[k]==expected else "DIFFERENT")
        if child.poll()!=0 or seen!=index.hashes:
            raise SystemExit("DDS 回放未完整匹配。")
        print("PASS: per-topic ordered SHA256 of serialized messages including headers")
    finally:
        if child and child.poll() is None:
            child.terminate()
            child.wait(timeout=5)
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    mode, *args = sys.argv[1:]
    if len(args)>1:
        raise SystemExit("只接受一个时长或路径参数")
    arg = args[0] if args else None
    if mode=="bag-record":
        if arg is not None and not arg.isdecimal():
            raise SystemExit("请输入整数秒。")
        return record(int(arg or 12))
    path = choose(arg)
    index = Index(path, hashes=mode=="bag-check")
    index.report()
    if mode=="bag-view":
        from pair_view import show
        show(index, reader)
    elif mode=="bag-play":
        os.execvp("ros2", play_args(path))
    elif mode=="bag-check":
        check(index)


if __name__=="__main__":
    main()
