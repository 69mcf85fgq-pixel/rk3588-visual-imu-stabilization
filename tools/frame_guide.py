"""Read-only framing aid for eis-accept. No image output or device access."""
from collections import deque
import ctypes as ct
from pathlib import Path
import sys
import signal
import time
import gi
gi.require_version("Gtk", "3.0")
from gi.repository import Gtk, GLib
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from eis_report import engine
from ros_pair import rclpy, CompressedImage, IMAGE, qos


def classify(pairs):
    if len(pairs) < 5:
        return "等待取景", "#414966"
    if sum(lost and grid >= 20 for lost, grid in pairs) >= 4:
        return "取景合适  ·  放稳后点主窗口 B 录制", "#006741"
    if sum(not lost for lost, grid in pairs) >= 3:
        return "细节太多  ·  让空白占满上半幅，字往下移", "#994000"
    return "参照偏少  ·  下方多露一点印刷小字", "#194c91"


def main():
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    GLib.unix_signal_add(GLib.PRIORITY_DEFAULT, signal.SIGTERM, Gtk.main_quit)
    node = rclpy.create_node("eis_framing")
    lib = engine()
    ctx = lib.create_trial()
    pairs = deque(maxlen=5)
    win = Gtk.Window(title="弱纹理取景提示")
    win.set_keep_above(True)
    win.set_accept_focus(False)
    win.set_position(Gtk.WindowPosition.NONE)
    win.move(510, 39)
    win.set_decorated(False)
    label = Gtk.Label()
    label.set_size_request(510, 48)
    win.add(label)
    win.connect("destroy", lambda *_: Gtk.main_quit())
    started = last = time.monotonic()
    prev = None
    initial = set((ROOT/"bags").glob("pair-*"))

    def show():
        message, color = classify(pairs)
        label.set_markup(f'<span foreground="{color}" font="bold 14">{message}</span>')

    def sample(msg):
        nonlocal prev, last
        t = time.monotonic()
        if prev is None and t-last < .16:
            return
        s = msg.header.stamp
        ts = s.sec*1000000000+s.nanosec
        data = bytes(msg.data)
        if prev is None or not 0 < ts-prev[0] < 65000000:
            prev = ts, data
            return
        first, prev = prev[1], None
        last = t
        out = (ct.c_double*4)()
        for reset, jpg in ((1, first), (0, data)):
            if not lib.measure(ctx, jpg, len(jpg), reset, out):
                pairs.clear()
                show()
                return
            lost = out[0] < 8
            lib.select_image(ctx, reset)
            if not lib.rendered(ctx, 0, 1., 0., 0., out):
                pairs.clear()
                show()
                return
        pairs.append((lost, int(out[0])))
        show()

    def poll():
        if ("k8c_pair_recorder" in node.get_node_names()
                or set((ROOT/"bags").glob("pair-*")) - initial
                or time.monotonic()-last > 10 or time.monotonic()-started > 600):
            Gtk.main_quit()
            return False
        if time.monotonic()-last > .8:
            pairs.clear()
            show()
        rclpy.spin_once(node, timeout_sec=0)
        return True

    try:
        node.create_subscription(CompressedImage, IMAGE, sample, qos)
        show()
        win.show_all()
        GLib.timeout_add(10, poll)
        Gtk.main()
    finally:
        lib.destroy_trial(ctx)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
