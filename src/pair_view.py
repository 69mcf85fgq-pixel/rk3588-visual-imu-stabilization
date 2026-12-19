"""Local, read-only MCAP viewer. No DDS, camera or CAN connection."""
from bisect import bisect_right
import time
import gi
gi.require_version("Gtk","3.0")
gi.require_version("Gdk","3.0")
gi.require_version("GdkPixbuf","2.0")
from gi.repository import Gdk, GdkPixbuf, GLib, Gtk
from imu_view import paint, title
from robot import Head, relative
from pose import angles
from ros_pair import IMAGE, CompressedImage
from rclpy.serialization import deserialize_message


class Viewer:
    def __init__(self, index, reader):
        self.idx = index
        self.stream = reader(index.path)
        self.head = Head()
        self.zero = index.poses[index.common[0]]
        self.start = index.frames[0]
        self.end = index.frames[-1]
        self.frame = -1
        self.paused = False
        self.drag = False
        self.win = Gtk.Window(title="K8C  |  画面与姿态回放")
        self.win.set_default_size(1120,640)
        self.win.set_size_request(860,510)
        self.canvas = Gtk.DrawingArea()
        self.win.add(self.canvas)
        self.canvas.add_events(Gdk.EventMask.BUTTON_PRESS_MASK |
                               Gdk.EventMask.BUTTON_RELEASE_MASK |
                               Gdk.EventMask.POINTER_MOTION_MASK)
        self.canvas.connect("button-press-event",self.press)
        self.canvas.connect("button-release-event",self.release)
        self.canvas.connect("motion-notify-event",self.move)
        self.canvas.connect("draw",self.draw)
        self.win.connect("key-press-event",self.key)
        self.win.connect("destroy",lambda *_: Gtk.main_quit())
        self.load(0)
        self.win.show_all()
        self.origin = time.monotonic_ns()
        GLib.timeout_add(16,self.tick)

    def load(self,i):
        i = max(0,min(i,len(self.idx.frames)-1))
        if self.frame==i:
            return
        if i != self.frame+1:
            self.stream.seek(self.idx.arrivals[i])
        while self.stream.has_next():
            key,data,at = self.stream.read_next()
            if key == IMAGE and at==self.idx.arrivals[i]:
                break
        else:
            raise ValueError("没有找到选中的画面")
        msg = deserialize_message(data,CompressedImage)
        decoder = GdkPixbuf.PixbufLoader.new_with_type("jpeg")
        decoder.write(msg.data.tobytes())
        decoder.close()
        self.image = decoder.get_pixbuf()
        self.frame = i
        self.when = self.idx.frames[i]
        matched = self.idx.matches[i]
        self.rot = relative(self.zero,self.idx.poses[matched]) if matched is not None else None
        self.delay = (matched-self.when)/1e6 if matched is not None else None
        self.canvas.queue_draw()

    def tick(self):
        if not self.paused:
            t = self.start+time.monotonic_ns()-self.origin
            if t>=self.end:
                self.paused = True
            self.load(bisect_right(self.idx.frames,t)-1)
        return True

    def toggle(self):
        self.paused = not self.paused
        if not self.paused:
            if self.when==self.end:
                self.load(0)
            self.origin = time.monotonic_ns()-(self.when-self.start)
        self.canvas.queue_draw()

    def key(self,_,e):
        if e.keyval==Gdk.KEY_Escape:
            self.win.close()
        elif e.keyval==Gdk.KEY_space:
            self.toggle()
        elif e.keyval in (Gdk.KEY_Left,Gdk.KEY_Right,Gdk.KEY_Home,Gdk.KEY_End):
            self.paused=True
            self.load({Gdk.KEY_Left:self.frame-1,Gdk.KEY_Right:self.frame+1,
                       Gdk.KEY_Home:0,Gdk.KEY_End:len(self.idx.frames)-1}[e.keyval])
            self.canvas.queue_draw()

    def press(self,w,e):
        if e.button!=1 or e.y < w.get_allocated_height()-92:
            return
        if e.x < 124:
            self.toggle()
        else:
            self.drag=self.paused=True
            self.move(w,e)

    def release(self,*_):
        self.drag=False

    def move(self,w,e):
        if self.drag:
            f=max(0,min(1,(e.x-145)/(w.get_allocated_width()-182)))
            self.load(bisect_right(self.idx.frames,self.start+round(f*(self.end-self.start)))-1)
            self.canvas.queue_draw()

    def draw(self,w,c):
        W,H=w.get_allocated_width(),w.get_allocated_height()
        white,grey,green,orange="#ecf5ff","#a2b7ca","#65e3c8","#ffb568"
        def box(x,y,a,b,col):
            paint(c,col)
            c.rectangle(x,y,a,b)
            c.fill()
        def text(x,y,s,size=14,col=white,bold=False):
            title(c,x,y,s,size,col,bold)
        box(0,0,W,H,"#091321")
        text(24,17,"画面与姿态回放",22,white,True)
        text(214,24,"本地 MCAP   /   "+self.idx.path.name,13,green)
        text(W-353,22,"空格  播放 / 暂停      ← →  逐帧      Esc  退出",14,grey)
        split=int(W*.40)
        bottom=H-102
        box(20,64,split-25,bottom-64,"#112337")
        box(split+9,64,W-split-29,bottom-64,"#112337")
        text(40,80,"相对姿态",16,white,True)
        if self.rot is None:
            text(split-131,82,"无匹配姿态",14,orange)
        else:
            text(split-155,82,f"Δt   {self.delay:+.2f} ms",14,green)
        self.head.draw(c,split*.5+7,(bottom+45)*.5,min(split-44,bottom-185),self.rot)
        values=angles(self.rot) if self.rot else None
        for i,key in enumerate(("横滚","俯仰","相对航向")):
            x=38+(split-45)*i/3
            text(x,bottom-72,key,13,grey)
            text(x,bottom-50,f"{values[i]:+.1f}°" if values else "—",21)
        text(split+27,80,"原始画面",16,white,True)
        text(W-194,83,f"第 {self.frame+1} / {len(self.idx.frames)} 帧",13,green)
        a,b=W-split-59,bottom-132
        scale=min(a/self.image.get_width(),b/self.image.get_height())
        x=split+24+(a-self.image.get_width()*scale)/2
        y=116+(b-self.image.get_height()*scale)/2
        c.save()
        c.translate(x,y)
        c.scale(scale,scale)
        Gdk.cairo_set_source_pixbuf(c,self.image,0,0)
        c.paint()
        c.restore()
        box(21,H-78,100,48,"#16635f")
        action="重播" if self.when==self.end else "播放" if self.paused else "暂停"
        text(54,H-66,action,16,white,True)
        text(145,H-83,f"{(self.when-self.start)/1e9:.2f} / {(self.end-self.start)/1e9:.2f} 秒",14)
        text(W-304,H-83,"拖动进度条定位    ·    橙色为缺失姿态",13,grey)
        length=W-182
        pos=(self.when-self.start)/max(1,self.end-self.start)*length
        box(145,H-44,length,5,"#344e65")
        box(145,H-44,pos,5,green)
        for t,match in zip(self.idx.frames,self.idx.matches):
            if match is None:
                box(145+length*(t-self.start)/max(1,self.end-self.start),H-47,2,11,orange)
        box(142+pos,H-50,6,17,white)
        return False


def show(index,reader):
    app = Viewer(index,reader)
    try:
        Gtk.main()
    finally:
        app.stream.close()
