"""Local UVC + G431 monitor. Only bounded memory, no image files."""
from collections import deque
import math
import os
import signal
import subprocess as sp
import sys
import threading
import time
import gi
gi.require_version("Gtk","3.0")
from gi.repository import Gtk, Gdk, GdkPixbuf, GLib
from dual_probe import CAN, ROOT, pair, rate, frame_issue
sys.path.insert(0,str(CAN/"host"))
from pose import sample
from tracking import Tracking,recent
from motion_check import Pan
from stabilizer import Baseline,Stabilizer,preview_wait,transform
from fusion import Assist, AlignedAssist
from capture_quality import guide
import cairo
from imu_view import paint, title
from robot import LiveHead,relative
from pose import angles

def us():
    return time.monotonic_ns()//1000

class Monitor:
    def __init__(self, device, ros=None):
        self.ros=ros
        self.details=False
        self.probe=None
        if ros and os.environ.get("K8C_ACCEPT")=="1":
            from acceptance import Probe
            self.probe=Probe()
        self.fault=os.environ.get("K8C_EIS_CAN_TEST")=="1"
        self.during=self.draws_during=self.after=self.bad_assist=0
        self.link_phase="normal"
        self.recorder=None
        self.record_label="B  录制 12 秒"
        self.start_pipe=None
        self.record_start=None
        self.record_stopping=False
        self.win=Gtk.Window(title="K8C  |  机器人头部姿态")
        if self.fault:
            self.win.set_title("CAN 回退实验 · 静放 18 秒，自动关闭")
        self.win.set_default_size(1160,655)
        self.win.set_size_request(920,560)
        self.win.set_position(Gtk.WindowPosition.CENTER)
        self.canvas=Gtk.DrawingArea()
        self.win.add(self.canvas)
        self.win.connect("destroy",lambda *_: Gtk.main_quit())
        self.win.connect("key-press-event",self.key)
        self.canvas.connect("draw",self.draw)
        self.reset=threading.Event()
        self.head=LiveHead()
        self.auto_pan=os.environ.get("K8C_PAN_ON_MOVE")=="1"
        self.pan=Pan(self.auto_pan)
        if self.pan.model:
            print("已加载水平标定",self.pan.model,flush=True)
            self.pan.status="已加载水平标定 · M 重新标定"
        self.baseline=os.environ.get("K8C_EIS_BASELINE")=="1"
        self.assist=Assist() if self.baseline else AlignedAssist()
        self.filter_type=Baseline if self.baseline else Stabilizer
        self.stabilizer=self.filter_type()
        self.ages=deque(maxlen=1800)
        self.preview_count=0
        self.last_draw_stamp=None
        self.fusion=True
        self.helped=0
        self.flow_points=0
        self.eis=True
        self.shift=(0.,0.)
        self.canvas.add_events(Gdk.EventMask.BUTTON_PRESS_MASK)
        self.canvas.connect("button-press-event",self.click)
        self.zero=None
        self.epoch=0
        self.shown_epoch=0
        self.frames=deque(maxlen=5)
        self.poses=deque(maxlen=48)
        self.frame_times=deque(maxlen=32)
        self.trace=deque(maxlen=180)
        self.image=self.sync=None
        self.displayed=self.offset=None
        self.updates=0
        self.last=self.paired=self.seen=self.drawn=self.fused=0
        self.fps=self.hz=0
        self.imu_state="等待六轴数据"
        self.cam_state="摄像头启动中"
        self.half_preview=True
        self.cam=sp.Popen([str(ROOT/"build/frame-clock"),device,"live","720"],stdout=sp.PIPE)
        try:
            self.imu=sp.Popen(["bash","run.sh","can-fault-stream" if self.fault else "pose-stream"],cwd=CAN,stdin=sp.PIPE,
                              stdout=sp.PIPE,stderr=sp.STDOUT)
        except Exception:
            self.cam.terminate()
            self.cam.wait()
            raise
        for fn in (self.video,self.motion):
            threading.Thread(target=fn,daemon=True).start()
        self.win.show_all()
        # Consume once per GTK frame. A wall-clock timer could overwrite an
        # already selected preview image before the next paint callback.
        self.canvas.add_tick_callback(lambda *_: self.update())
        GLib.timeout_add(250,self.check_hidden)
        GLib.unix_signal_add(GLib.PRIORITY_DEFAULT,signal.SIGTERM,self.win.close)
        GLib.unix_signal_add(GLib.PRIORITY_DEFAULT,signal.SIGINT,self.win.close)

    def check_hidden(self):
        # GTK may stop the frame clock when minimized. Let an active
        # recorder finish even if a paint is no longer requested.
        if self.recorder is not None and us()-getattr(self,"last_tick",0)>220000:
            self.poll_record()
        return True

    def start_pan(self):
        self.details=True
        self.pan.begin(us(),bool(self.image and self.sync and self.sync[1]))
        if self.pan.start is not None:
            self.auto_pan=False
    def toggle_fusion(self):
        if not self.pan.model:
            self.pan.status="先按 M 完成水平标定"
        else:
            self.fusion=not self.fusion
            print("水平防抖模式","融合" if self.fusion else "视觉",flush=True)
        self.canvas.queue_draw()

    def toggle_eis(self):
        self.eis=not self.eis
        self.canvas.queue_draw()
        print("预览防抖", "开" if self.eis else "关",flush=True)

    def toggle_record(self):
        if not self.ros or self.ros.failed:
            return
        if self.recorder is not None:
            if not self.record_stopping:
                self.record_stopping=True
                self.recorder.send_signal(signal.SIGINT)
                self.record_label="正在保存"
        elif not (self.image and self.sync and self.sync[1]):
            self.record_label="B  等待跟随"
        else:
            rd,wr=os.pipe()
            try:
                os.set_blocking(rd,False)
                self.recorder=sp.Popen(["bash","run.sh","bag-record","12"],cwd=ROOT,
                    pass_fds=(wr,),env=dict(os.environ,K8C_REC_START_FD=str(wr)))
            except OSError:
                os.close(rd)
                self.record_label="启动失败"
                return
            finally:
                os.close(wr)
            self.start_pipe=rd
            self.record_start=None
            self.record_stopping=False
            self.record_label="准备中 · 静放"
        self.canvas.queue_draw()

    def click(self,widget,event):
        if event.button==1 and widget.get_allocated_width()-322<=event.x<=widget.get_allocated_width()-218 and 14<=event.y<=54:
            self.details=not self.details
            self.canvas.queue_draw()
            return
        if self.ros and event.button==1 and 237<=event.x<=372 and 14<=event.y<=54:
            self.toggle_record()
            return
        x=int(widget.get_allocated_width()*.56)+16
        if event.button==1 and x+78<=event.x<=x+202 and 78<=event.y<=112:
            self.toggle_eis()
        if event.button==1 and x+215<=event.x<=x+320 and 78<=event.y<=112:
            self.toggle_fusion()
        if (event.button==1 and event.y<68 and widget.get_allocated_width()-467<=event.x<=widget.get_allocated_width()-326):
            self.start_pan()

    def key(self,_,event):
        if event.keyval==Gdk.KEY_Escape:
            self.win.close()
        elif event.keyval in (Gdk.KEY_d,Gdk.KEY_D):
            self.details=not self.details
            self.canvas.queue_draw()
        elif event.keyval in (Gdk.KEY_b,Gdk.KEY_B):
            self.toggle_record()
        elif event.keyval in (Gdk.KEY_r,Gdk.KEY_R):
            self.reset.set()
        elif event.keyval in (Gdk.KEY_f,Gdk.KEY_F):
            self.toggle_fusion()
        elif event.keyval in (Gdk.KEY_s,Gdk.KEY_S):
            self.toggle_eis()
        elif event.keyval in (Gdk.KEY_m,Gdk.KEY_M):
            self.start_pan()
        elif event.keyval==Gdk.KEY_space and self.sync and self.sync[1]:
            self.zero=self.sync[1]
            self.canvas.queue_draw()

    def video(self):
        try:
            for line in self.cam.stdout:
                if not line.startswith(b"FRAME,"):
                    continue
                _,n,t,d,b,m,gap,count,dx,dy=line.split(b",")
                f=int(n),int(t),int(d),int(b),float(m)
                if not 0<f[3]<=8*1024*1024:
                    break
                data=self.cam.stdout.read(f[3])
                if len(data)!=f[3]:
                    break
                if not frame_issue(f):
                    if self.probe:
                        self.probe.events["rx"].append((f[1],f[0],us()))
                    if self.ros:
                        self.ros.offer(f[1],data)
                    elapsed=int(gap)
                    vx=vy=0.
                    count=int(count)
                    if count and elapsed>0:
                        vx,vy=float(dx)*1e6/elapsed,float(dy)*1e6/elapsed
                    if 10000<=elapsed<=160000:
                        self.pan.flow.append((f[1]-elapsed//2,count,vx,vy))
                    # Publish full JPEG above. Decode only the bounded preview on the
                    # reader thread. No Gtk widget is accessed from this thread.
                    try:
                        loader=GdkPixbuf.PixbufLoader.new_with_type("jpeg")
                        if self.half_preview:
                            loader.set_size(640,360)
                        loader.write(data)
                        loader.close()
                        image=loader.get_pixbuf()
                    except GLib.Error:
                        image=None
                    if self.probe:
                        self.probe.events["decode"].append((f[1],us()))
                    self.frames.append((f,image,math.hypot(vx,vy) if count else None,
                                        (elapsed,count,float(dx),float(dy))))
        finally:
            self.cam_state="视频未更新，请检查摄像头"

    def motion(self):
        track=Tracking()
        p=track.pose
        try:
            for line in self.imu.stdout:
                t=us()
                txt=line.decode(errors="replace").strip()
                if self.reset.is_set():
                    self.reset.clear()
                    self.pan.last_cut=t
                    track.reset()
                    self.poses.clear()
                    self.epoch=track.epoch
                    self.imu_state="等待重新校准"
                if txt.startswith(("CAN_","IMU_")):
                    tag=txt.partition(",")[0]
                    if self.fault:
                        if tag=="CAN_RESUMED":
                            self.link_phase="recovered"
                        elif tag in ("CAN_RETRY","CAN_WAIT"):
                            self.link_phase="lost"
                    self.pan.last_cut=t
                    track.event(tag)
                    self.poses.clear()
                    self.epoch=track.epoch
                    self.imu_state={"CAN_RETRY":"CAN 重试中","CAN_WAIT":"CAN 无回复",
                        "IMU_WAIT":"传感器无数据"}.get(tag,"正在恢复")
                    print(txt,flush=True)
                    continue
                try:
                    s=sample(txt)
                except ValueError:
                    print("丢弃异常六轴样本",flush=True)
                    continue
                if s is None:
                    if txt:
                        print(txt,flush=True)
                    continue
                ready,cut=track.add(t,s)
                if self.ros:
                    self.ros.motion(t,s,p)
                if cut:
                    self.pan.last_cut=t
                    self.poses.clear()
                    self.epoch=track.epoch
                    print("恢复方式", "保留零偏，跳过缺失区间" if ready else "重新静置校准",flush=True)
                if ready:
                    self.pan.gyro.append((t,*(v-b for v,b in zip(p.gyro,p.bias))))
                speed=math.dist(p.gyro,p.bias) if ready else None
                self.poses.append((t,p.q,p.att,speed,p.warning))
                self.imu_state=(p.warning or "静置约 2 秒") if not ready else "六轴在线"
        finally:
            self.poses.clear()
            self.imu_state="CAN 已退出"

    def poll_record(self):
        if self.recorder is None:
            return
        if self.start_pipe is not None:
            try:
                data=os.read(self.start_pipe,64)
            except BlockingIOError:
                pass
            else:
                os.close(self.start_pipe)
                self.start_pipe=None
                if data.isdigit():
                    self.record_start=int(data)
        code=self.recorder.poll()
        if code is not None:
            if self.start_pipe is not None:
                os.close(self.start_pipe)
                self.start_pipe=None
            self.record_label={0:"B  已保存",3:"短包 · 未替换"}.get(code,"B  未保存")
            self.recorder=None
            if code==0 and self.probe and self.record_start:
                try:
                    self.probe.finish(self.record_start)
                except Exception:
                    import traceback
                    traceback.print_exc()
        elif not self.record_stopping and self.record_start is not None:
            self.record_label=guide((time.monotonic_ns()-self.record_start)/1e9)

    def update(self):
        self.last_tick=us()
        self.poll_record()
        poses=list(self.poses)
        now=us()
        if self.probe:
            self.probe.sample(now,self.ros.dropped)
        self.pan.update(now)
        if self.shown_epoch!=self.epoch:
            self.zero=self.sync=self.offset=None
            self.trace.clear()
            self.shown_epoch=self.epoch
        latest=recent(poses,now)
        self.hz=rate([p[0] for p in poses]) if latest and len(poses)>1 and poses[-1][0]>poses[0][0] else 0
        # Only the statistics wait for a paired observation. The head uses the latest IMU.
        current=None
        model=self.pan.model if self.fusion and self.eis else None
        # F compares vision and fusion with the same calibrated delay.
        delay=preview_wait(self.pan.model if self.eis else None)
        if not latest or not latest[1]:
            model=None
        if self.baseline and model:
            delay=max(45000,50000-model.lag_ms*1000)
        gyro=list(self.pan.gyro)[-12:] if model else []
        while self.frames and self.frames[0][0][1]<=now-delay:
            current=self.frames.popleft()
            frame=current[0]
            gap,n,dx,dy=current[3]
            self.flow_points=n
            if getattr(self,"prev_seq",None)!=(frame[0]-1)%2**32:
                self.stabilizer=self.filter_type()
                self.shift=(0.,0.)
            else:
                dx,used=self.assist.horizontal(model,frame[1],gap,dx,n,gyro,
                                               self.pan.last_cut,now)
                if used:
                    self.helped=now
                if self.baseline:
                    self.shift=self.stabilizer.update(gap,n,dx,dy)
                else:
                    following=None
                    if self.frames:
                        nxt=self.frames[0]
                        if nxt[0][0]==(frame[0]+1)%2**32 and nxt[0][1]<=now:
                            following=nxt[3]
                    self.shift=self.stabilizer.update(gap,n,dx,dy,following,
                                                     inertial=self.assist.state=="inertial")
                    self.preview_count+=int(self.stabilizer.previewed)
            self.prev_seq=frame[0]
        if current:
            f,data,image_speed,_=current
            self.image=data
            if self.probe:
                decoded=us()
            self.last=f[1]
            self.seen+=1
            self.frame_times.append(self.last)
            self.fps=rate(self.frame_times)
            try:
                _,k,dt=next(pair([f],poses,[]))
            except ValueError:
                k=dt=None
            self.offset=None
            speed=None
            if k is not None and self.image:
                self.offset=dt
                speed=poses[k][3]
                self.paired+=1
                self.fused+=int(poses[k][1] is not None)
            if self.probe:
                self.probe.events["gui"].append((self.last,now,decoded,self.offset is not None,
                    not self.baseline and self.assist.state=="inertial"))
            self.trace.append((self.last,image_speed,speed))
        if now-self.last>400000:
            self.image=self.offset=None
            self.fps=0
        if not latest:
            self.offset=None
        if self.fault and current and self.image:
            if self.link_phase=="lost":
                self.during+=1
                self.bad_assist+=int(getattr(self.assist,"weight",0)>0)
            elif self.link_phase=="recovered" and k is not None and poses[k][1]:
                self.after+=1
        self.sync=(self.offset,latest[1],latest[2],latest[4]) if latest else None
        if self.sync and self.sync[1] and self.zero is not None and latest[0]!=self.displayed:
            w,h=self.canvas.get_allocated_width(),self.canvas.get_allocated_height()
            self.head.request(relative(self.zero,self.sync[1]),min(int(w*.56)-52,h-204))
        if self.auto_pan and self.image and latest and latest[1]:
            self.pan.status="已就绪 · 左右转动自动开始"
            if latest[3] is not None and latest[3]>=7:
                self.auto_pan=False
                self.pan.begin(now-1000000,True)
        stamp=latest[0] if latest else None
        if stamp!=self.displayed and latest and latest[1]:
            self.updates+=1
        if current or stamp!=self.displayed or now-getattr(self,"refresh",0)>200000:
            self.refresh=now
            self.displayed=stamp
            self.canvas.queue_draw()
        return True

    def draw(self,widget,c):
        w,h=widget.get_allocated_width(),widget.get_allocated_height()
        ink,sub,mint,blue="#eaf4ff","#9fb3ca","#62e8d1","#83afff"
        def card(x,y,a,b,col,r=15):
            paint(c,col)
            c.new_sub_path()
            for i,(u,v) in enumerate(((x+a-r,y+r),(x+a-r,y+b-r),(x+r,y+b-r),(x+r,y+r))):
                c.arc(u,v,r,(i-1)*math.pi/2,i*math.pi/2)
            c.close_path()
            c.fill()
        def line(x,y,u,v,col="#273c53"):
            paint(c,col)
            c.set_line_width(1)
            c.move_to(x,y);c.line_to(u,v);c.stroke()
        def text(x,y,s,sz=14,col=ink,bold=False):
            title(c,x,y,s,sz,col,bold)
        paint(c,"#091321");c.paint()
        text(24,16,"实时采集" if self.ros else "本地预览",23,ink,True)
        if self.ros:
            text(140,24,"联合录制",14,sub)
            card(237,14,135,40,"#983d46" if self.recorder else "#16635f",9)
            text(254,23,self.record_label,15,ink,True)
            text(383,25,"中断" if self.ros.failed else "ROS 2",13,
                 "#ffb568" if self.ros.failed else mint)
        else:
            text(222,25,"K8C   /   MPU6050",13,sub)
        card(w-462,14,130,40,"#223b53",9)
        text(w-448,23,"M   运动测试",15,ink,True)
        card(w-322,14,104,40,"#16635f" if self.details else "#223b53",9)
        text(w-306,23,"D   简洁" if self.details else "D   曲线",15,ink,True)
        text(w-200,25,"空格 归正    R 校准    Esc 退出",13,sub)
        split=int(w*.56)
        top=72
        bottom=h-20
        cx=(split+20)/2
        card(20,top,split-20,bottom-top,"#112337")
        dt,q,att,warning=self.sync or (None,None,None,"")
        if q is not None:
            if self.zero is None:
                self.zero=q
            rot=relative(self.zero,q)
            att=angles(rot)
            state=warning or "实时跟随"
        else:
            rot=None
            state=self.imu_state if self.imu_state!="六轴在线" else "等待六轴更新"
            if self.poses and not self.sync:
                state="六轴数据中断"
        text(40,top+16,"三维姿态",17,ink,True)
        paint(c,mint if q else "#ffb568")
        c.arc(split-153,top+30,4,0,2*math.pi);c.fill()
        text(split-142,top+18,state,14,mint if q else "#ffb568")
        side=min(split-52,bottom-top-112)
        cy=(top+bottom-43)/2
        rad=cairo.RadialGradient(cx,cy,5,cx,cy,side*.55)
        rad.add_color_stop_rgba(0,.13,.41,.52,.69)
        rad.add_color_stop_rgba(1,.13,.41,.52,0)
        c.set_source(rad);c.arc(cx,cy,side*.55,0,2*math.pi);c.fill()
        for i in range(60):
            a=i*math.pi/30
            xx,yy=math.cos(a)*side,math.sin(a)*side
            line(cx+.48*xx,cy+.48*yy,cx+(.46 if i%5==0 else .472)*xx,cy+(.46 if i%5==0 else .472)*yy,"#44637b" if i%5==0 else "#27435a")
        self.head.draw(c,cx,cy,side,rot)
        line(40,bottom-90,split-20,bottom-90)
        for i,label in enumerate(("横滚","俯仰","相对航向")):
            left=48+i*(split-40)/3
            text(left,bottom-77,label,14,sub)
            text(left,bottom-54,("%+.1f°"%att[i]) if rot else "—",24,ink,True)
        x=split+16
        width=w-x-20
        self.half_preview=width<=580
        vh=min(int(width*9/16),int((bottom-top)*.49))
        curve=top+vh+76
        card(x,top,width,curve-top-14,"#112337")
        text(x+17,top+11,"摄像头",16,ink,True)
        card(x+78,top+7,124,32,"#16635f" if self.eis else "#253e58",9)
        text(x+89,top+12,"S   防抖  ·  "+("开" if self.eis else "关"),14,ink,True)
        mode="待标定" if not self.pan.model else "融合" if self.fusion else "视觉"
        active=self.pan.model and self.eis and self.fusion and us()-self.helped<350000
        if not self.eis:mode="已关闭"
        if self.pan.model and self.eis and self.fusion and not self.baseline:
            state=self.assist.state
            if state=="fallback" or not self.sync or not self.sync[1]:
                active=False
                mode="回退视觉"
            elif state=="inertial":
                mode="惯性接管"
            elif state=="weak":
                mode="弱纹理"
                active=False
            elif state=="blend":
                mode="渐入融合"
            elif not active:
                mode="融合待命"
            else:
                mode="快速转动" if self.stabilizer.fast>.5 else "轻晃融合"
        card(x+215,top+7,105,32,"#16635f" if active else "#253e58",9)
        text(x+229,top+12,"F   "+mode,14,ink,True)
        slow=0<self.fps<18
        text(x+width-85,top+13,"%.1f fps"%self.fps,13,"#ffb568" if slow else sub)
        paint(c,"#060d16");c.rectangle(x,top+46,width,vh);c.fill()
        if self.image:
            left,up,cw,ch,tx,ty,s=transform(width,vh,self.image.get_width(),self.image.get_height(),self.shift,self.eis)
            c.save()
            c.rectangle(x+left,top+46+up,cw,ch)
            c.clip()
            c.translate(x+tx,top+46+ty)
            c.scale(s,s)
            Gdk.cairo_set_source_pixbuf(c,self.image,0,0)
            c.paint()
            c.restore()
            if not self.baseline and self.details:
                count=self.flow_points
                badge=f"跟踪点 {count}   ·   惯性接管 {self.assist.bridged} 帧"
                card(x+12,top+vh+12,222,26,"#112337",6)
                text(x+22,top+vh+15,badge,13,mint if count>=8 else "#ffb568")
            if self.last_draw_stamp!=self.last:
                if self.fault and self.link_phase=="lost":
                    self.draws_during+=1
                end=us()
                if self.probe:
                    self.probe.events["draw"].append((self.last,end))
                self.ages.append(end-self.last)
                self.last_draw_stamp=self.last
            self.drawn+=1
        else:
            text(x+24,top+44+vh*.45,self.cam_state,16,sub)
        card(x,curve,width,bottom-curve,"#112337")
        if not self.details and self.pan.start is None:
            text(x+18,curve+14,"采集状态",16,ink,True)
            text(x+width-121,curve+16,"D  查看曲线",13,sub)
            space=bottom-curve
            metrics=(("跟踪点",str(self.flow_points) if self.image else "···"),
                     ("接管帧",str(getattr(self.assist,"bridged",0))),
                     ("六轴采样",f"{self.hz:.1f} Hz" if self.hz else "等待"))
            for i,(name,val) in enumerate(metrics):
                col=x+18+i*(width-18)/3
                text(col,curve+space*.31,name,13,sub)
                text(col,curve+space*.31+21,val,19,
                     "#ffbe75" if not i and self.flow_points<8 else mint,True)
            line(x+18,bottom-45,x+width-18,bottom-45)
            hint="静置校准完成后即可录制。" if self.ros else "当前只预览，不写入录包。"
            if self.ros and self.sync and self.sync[1]:
                hint="按 B 同步保存 12 秒画面与姿态。"
            if self.recorder:hint="按上方倒计时操作，保存完成后再退出。"
            if self.record_label.endswith("已保存"):hint="已保存。按 Esc 返回工作台查看回放。"
            if self.ros and self.ros.failed:hint="ROS 2 发布中断，当前仅预览。"
            text(x+18,bottom-33,hint,13,sub)
            return False
        text(x+16,curve+13,"运动对照",16,ink,True)
        text(x+105,curve+14,self.pan.status,13,mint if self.pan.start or "运动对应" in self.pan.status else sub)
        text(x+16,curve+44,"●  像速  0–160 px/s",13,blue)
        text(x+width*.46,curve+44,"●  角速度  0–180 °/s",13,mint)
        y0,y1=curve+74,bottom-49
        for k in range(3):
            z=y0+(y1-y0)*k/2
            line(x+18,z,x+width-18,z)
        for j,col in [(1,blue),(2,mint)]:
            prev=0
            c.new_path()
            for row in self.trace:
                t,val=row[0],row[j]
                if val is None or val<0 or self.last-t>6000000:
                    prev=0
                    continue
                u=x+width-18-(width-36)*(self.last-t)/6000000
                v=y1-(y1-y0)*min(1,val/(160 if j==1 else 180))
                (c.line_to if 0<t-prev<200000 and prev else c.move_to)(u,v)
                prev=t
            paint(c,col)
            c.set_line_width(2)
            c.stroke()
        off=f"{dt/1000:+.1f} ms" if dt is not None else "—"
        text(x+16,bottom-35,"六轴  %.1f Hz"%self.hz,14,sub)
        text(x+width*.46,bottom-35,"到达时间差  "+off,14,sub)
        return False

    def close(self):
        if self.recorder is not None and self.recorder.poll() is None:
            self.recorder.send_signal(signal.SIGINT)
            try:
                self.recorder.wait(timeout=5)
            except sp.TimeoutExpired:
                print("录制进程仍在收尾，请等保存完成再回放。",flush=True)
        if self.start_pipe is not None:
            os.close(self.start_pipe)
            self.start_pipe=None
        self.head.close()
        self.pan.snapshot(us())
        self.imu.stdin.close()
        self.cam.terminate()
        for p in (self.cam,self.imu):
            try:
                p.wait(timeout=3)
            except sp.TimeoutExpired:
                p.terminate()
                p.wait(timeout=2)
        if self.probe:self.probe.preview()
        if self.ages:
            ages=sorted(self.ages)
            if not self.baseline:
                print(f"alignment integral={self.assist.integrated} midpoint={self.assist.midpoints} "
                      f"bridged={self.assist.bridged} interruptions={self.assist.gaps} resumed={self.assist.resumed}",flush=True)
            print("EIS", "baseline" if self.baseline else "adaptive",
                  f"next={self.preview_count} unique_draws={len(ages)}",
                  f"dq_to_cairo_ms median={ages[len(ages)//2]/1000:.2f}",
                  f"p95={ages[math.ceil(.95*len(ages))-1]/1000:.2f}",flush=True)
        print(f"live frames={self.seen} paired={self.paired} fused={self.fused} draws={self.drawn} head_updates={self.updates} assisted={self.assist.used} skipped={self.assist.skipped} disagree={self.assist.mismatch}",flush=True)

if __name__=="__main__":
    ros=None
    if sys.argv[2:]==["--ros"]:
        from ros_pair import Publisher
        ros=Publisher()
    try:
        app=Monitor(sys.argv[1],ros)
        try:
            if app.fault:
                GLib.timeout_add_seconds(18,app.win.close)
            elif os.environ.get("K8C_LIVE_TEST")=="1":
                GLib.timeout_add_seconds(9,app.win.close)
            Gtk.main()
        finally:
            app.close()
        if app.fault:
            print(f"CAN TEST video_during={app.during} draws_during={app.draws_during} imu_during={app.bad_assist} paired_after={app.after}",flush=True)
            if min(app.during,app.draws_during)<10 or app.bad_assist or app.after<10 or app.link_phase!="recovered":
                raise SystemExit("CAN 回退检查未通过，检查窗口显示、接线与静置校准")
            print("PASS CAN host drop and recovery")
    finally:
        if ros:
            ros.close()
    if ros and ros.failed:
        sys.exit(1)
    if os.environ.get("K8C_LIVE_TEST")=="1" and min(app.fused,app.drawn)<10:
        sys.exit(1)
