"""Convert a body-relative quaternion to the 3D view without Euler interpolation."""
import ctypes as ct
from pathlib import Path
from pose import matrix,mul

def relative(base,q):
    w,x,y,z=base
    return mul((w,-x,-y,-z),q)

def view_matrix(q):
    # IMU +X forward, +Y left, +Z up; viewer +X right, +Y up, +Z towards eye.
    m=matrix(q)
    return [m[i][j] for i in (1,2,0) for j in (1,2,0)]

class Head:
    def __init__(self):
        self.render=ct.CDLL(str(Path(__file__).resolve().parents[1]/"build/head.so")).render_head
        self.render.argtypes=(ct.c_void_p,ct.c_int,ct.POINTER(ct.c_float),ct.c_int)
        self.render.restype=None
        self.key=None

    def draw(self,c,x,y,side,q):
        size=min(640,max(320,int(side*1.15)))
        key=(q,size)
        if key!=self.key:
            pixels=bytearray(size*size*4)
            a=(ct.c_float*9)(*view_matrix(q or (1,0,0,0)))
            self.render(ct.addressof(ct.c_ubyte.from_buffer(pixels)),size,a,int(q is not None))
            import cairo
            self.surface=cairo.ImageSurface.create_for_data(pixels,cairo.FORMAT_ARGB32,size,size)
            self.key=key
        c.save()
        c.translate(x-side*.5,y-side*.5)
        c.scale(side/size,side/size)
        c.set_source_surface(self.surface,0,0)
        c.paint()
        c.restore()

class LiveHead(Head):
    """Render one orientation at a time off the GUI thread. Discard superseded requests."""
    def __init__(self):
        super().__init__()
        from threading import Condition, Thread
        self.cv=Condition()
        self.pending=self.ready=self.requested=None
        self.stopping=False
        self.worker=Thread(target=self._render_loop,name='robot-raster',daemon=True)
        self.worker.start()

    def _render_loop(self):
        while True:
            with self.cv:
                self.cv.wait_for(lambda:self.pending is not None or self.stopping)
                if self.stopping:return
                key=self.pending
                self.pending=None
            q,size=key
            pixels=bytearray(size*size*4)
            a=(ct.c_float*9)(*view_matrix(q or (1,0,0,0)))
            self.render(ct.addressof(ct.c_ubyte.from_buffer(pixels)),size,a,int(q is not None))
            with self.cv:
                self.ready=(key,pixels)

    def request(self,q,side):
        key=(tuple(q) if q is not None else None,min(640,max(256,int(side))))
        with self.cv:
            if key!=self.requested:
                self.requested=self.pending=key
                self.cv.notify()

    def draw(self,c,x,y,side,q):
        self.request(q,side)
        with self.cv:
            result,self.ready=self.ready,None
        # Only the GTK thread owns Cairo objects. Never paint an active pose
        # when the CAN link is down (or a disconnected face during recovery).
        if result is not None:
            self.key,pixels=result
            size=self.key[1]
            import cairo
            self.surface=cairo.ImageSurface.create_for_data(pixels,cairo.FORMAT_ARGB32,size,size)
        if not self.key or (self.key[0] is None)!=(q is None):return
        c.save()
        c.translate(round(x-side/2),round(y-side/2))
        size=self.key[1]
        c.scale(side/size,side/size)
        c.set_source_surface(self.surface,0,0)
        c.paint()
        c.restore()

    def close(self):
        with self.cv:
            self.stopping=True
            self.cv.notify()
        self.worker.join()
