"""Local ROS 2 sidecar of the existing capture pipeline. Never opens a device."""
import math
import queue
import sys
import threading
import time
from types import SimpleNamespace
from dual_probe import CAN, LIMIT
sys.path.insert(0, str(CAN / "host"))
import rclpy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CompressedImage
from imu_ros import RAW, FUSED, Imu, message, qos

IMAGE = "/camera/image_raw/compressed"


class Publisher:
    def __init__(self):
        self.pending = queue.Queue(maxsize=12)
        self.done = threading.Event()
        self.failed = False
        self.dropped = self.pictures = self.samples = self.poses = 0
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        try:
            self.node = rclpy.create_node("k8c_camera_imu")
            self.image = self.node.create_publisher(CompressedImage, IMAGE, qos)
            self.raw = self.node.create_publisher(Imu, RAW, qos)
            self.fused = self.node.create_publisher(Imu, FUSED, qos)
            # Freeze the offset for this run. ROS stamps are host observations,
            # not shutter times or the fitted horizontal preview offset.
            self.origin_ns = time.time_ns() - time.monotonic_ns()
            self.worker = threading.Thread(target=self.publish, daemon=True)
            self.worker.start()
        except Exception:
            rclpy.try_shutdown()
            raise
        print("ROS 2 本机发布", IMAGE, RAW, FUSED, flush=True)

    def offer(self, t, data):
        if not self.done.is_set():
            try:
                self.pending.put_nowait((t, data))
            except queue.Full:
                self.dropped += 1

    def motion(self, t, sample, pose):
        # The calibration filter can smooth acceleration. Keep the original
        # sensor measurements in data_raw. Snapshot immutable tuples, not Pose.
        self.offer(t, SimpleNamespace(accel=tuple(v/16384 for v in sample[2:5]),
                                      gyro=pose.gyro, bias=pose.bias, q=pose.q))

    def publish(self):
        try:
            while not self.done.is_set():
                try:
                    t, data = self.pending.get(timeout=.05)
                except queue.Empty:
                    continue
                if time.monotonic_ns()//1000 - t > 250_000:
                    self.dropped += 1
                    continue
                stamp = rclpy.time.Time(nanoseconds=self.origin_ns+t*1000).to_msg()
                if isinstance(data, bytes):
                    msg = CompressedImage()
                    msg.header.frame_id = "camera_optical_frame"
                    msg.header.stamp = stamp
                    msg.format = "jpeg"
                    msg.data.frombytes(data)
                    self.image.publish(msg)
                    self.pictures += 1
                else:
                    self.raw.publish(message(data, stamp, False))
                    self.samples += 1
                    if data.q is not None:
                        self.fused.publish(message(data, stamp, True))
                        self.poses += 1
        except Exception as exc:
            self.failed = True
            self.done.set()
            print("ROS 2 发布停止，保留本地预览", repr(exc), flush=True)

    def close(self):
        self.done.set()
        self.worker.join()
        self.node.destroy_node()
        rclpy.try_shutdown()
        print(f"ROS image={self.pictures} raw={self.samples} fused={self.poses} "
              f"dropped={self.dropped} failed={self.failed}", flush=True)


def listen():
    import gi
    gi.require_version("GdkPixbuf", "2.0")
    from gi.repository import GdkPixbuf
    rclpy.init(args=[])
    node = rclpy.create_node("k8c_camera_imu_check")
    times = {IMAGE: [], RAW: [], FUSED: []}

    def receive(topic, msg):
        t = msg.header.stamp
        ns = t.sec*10**9+t.nanosec
        if ns <= 0 or (times[topic] and times[topic][-1] >= ns):
            raise ValueError(f"{topic} 时间戳没有递增")
        if topic == IMAGE:
            if msg.header.frame_id != "camera_optical_frame" or msg.format != "jpeg":
                raise ValueError("图像头不符")
            decoder = GdkPixbuf.PixbufLoader.new_with_type("jpeg")
            decoder.write(msg.data.tobytes())
            decoder.close()
            img = decoder.get_pixbuf()
            if (img.get_width(), img.get_height()) != (1280, 720):
                raise ValueError("期望 1280×720 JPEG")
        else:
            a, w = msg.linear_acceleration, msg.angular_velocity
            if msg.header.frame_id != "imu_link" or not all(
                    math.isfinite(x) for x in (a.x,a.y,a.z,w.x,w.y,w.z)):
                raise ValueError("IMU 坐标系或数值异常")
            if topic == RAW and msg.orientation_covariance[0] != -1:
                raise ValueError("原始 IMU 不应携带姿态")
            if topic == FUSED:
                o = msg.orientation
                if not math.isclose(math.hypot(o.w,o.x,o.y,o.z), 1., abs_tol=1e-6):
                    raise ValueError("四元数未归一化")
        times[topic].append(ns)

    try:
        for key in times:
            node.create_subscription(CompressedImage if key == IMAGE else Imu,
                                     key, lambda m, k=key: receive(k, m), qos)
        until = time.monotonic()+15
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.15)
            if len(times[FUSED]) >= 60 and len(times[IMAGE]) >= 60:
                break
        frames, raw, poses = times[IMAGE], times[RAW], times[FUSED]
        matched = sorted(set(raw).intersection(poses))
        print(f"decoded={len(frames)} raw={len(raw)} fused={len(poses)} common={len(matched)}")
        if len(matched) < 50 or len(frames) < 60:
            raise SystemExit("样本不足，请启动 ros-live，保持静止直到实时跟随。")
        # Only compare data within the shared interval. Count each JPEG once.
        err = sorted(min(abs(t-p) for p in matched)/1e6 for t in frames
                     if matched[0] <= t <= matched[-1])
        good = sum(ms <= LIMIT/1000 for ms in err)
        if len(err) < 40 or good < .90*len(err):
            raise SystemExit(f"时间重叠不足或偏差过大 {good}/{len(err)}")
        print(f"PASS subscriber: 1280x720 JPEG, IMU, quaternion, nearest <= {LIMIT/1000:g} ms "
              f"{good}/{len(err)}, p95={err[math.ceil(.95*len(err))-1]:.2f} ms, max={err[-1]:.2f} ms")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    listen()
