"""Offline-first GTK entry for K8C. Hardware is opened only after a user action."""
from pathlib import Path
import re,sys,os,subprocess,tempfile
import gi
gi.require_version('Gtk','3.0')
from gi.repository import Gtk,Gio,Gdk,GLib,Pango
ROOT=Path(__file__).resolve().parents[1]
BAGS=ROOT/'bags'
CHECK='evidence/check-20261218'
NAMES={'db6fae169597':'独立实拍 02 · 弱纹理','b5b36ed7a342':'独立实拍 01 · 场景切换',
       '3be7c622006c':'白墙与边缘 · 调参','20c69ea97ef6':'浅色背景','5a5671e2092f':'轻晃与转动',
       'cea1d90f1dac':'早期独立实拍'}
PAGES=[('实时采集','camera-video-symbolic'),('录制回放','media-playback-start-symbolic'),
       ('防抖对照','view-dual-symbolic'),('项目资料','folder-symbolic')]
def box(vertical=False,gap=0,style=None):
    b=Gtk.Box(orientation=Gtk.Orientation.VERTICAL if vertical else Gtk.Orientation.HORIZONTAL,spacing=gap)
    if style:b.get_style_context().add_class(style)
    return b

def add(parent,w,grow=False):
    parent.pack_start(w,grow,grow,0)
    return w

def label(parent,s,style='body',grow=False):
    w=Gtk.Label(label=s,xalign=0)
    w.set_selectable(False)
    w.get_style_context().add_class(style)
    w.set_ellipsize(Pango.EllipsizeMode.END)
    return add(parent,w,grow)

def button(parent,s,fn,style='action',icon=None):
    w=Gtk.Button()
    w.get_style_context().add_class(style)
    b=box(gap=10)
    if icon:
        add(b,Gtk.Image.new_from_icon_name(icon,Gtk.IconSize.BUTTON))
    add(b,Gtk.Label(label=s,xalign=0),True)
    w.add(b)
    w.connect('clicked',lambda *_:fn())
    return add(parent,w)

def recordings():
    latest=BAGS/'latest.txt'
    current=latest.read_text().strip() if latest.is_file() else ''
    rows=[]
    for p in BAGS.glob('pair-*'):
        if p.is_symlink() or not re.fullmatch(r'pair-[0-9a-f]{12}',p.name):continue
        meta=p/'metadata.yaml'
        if not meta.is_file() or not any(p.glob('*.mcap')):continue
        try:
            m=re.search(r'duration:\s+nanoseconds:\s*(\d+)',meta.read_text()[:4000])
            duration=f"{int(m[1])/1e9:.1f} 秒" if m else '时长未知'
            if m and int(m[1])<1500000000:duration="短片  ·  "+duration
            rows.append((p.name==current,meta.stat().st_mtime,p.name,duration))
        except OSError:continue
    return sorted(rows,key=lambda r:(r[0],not r[3].startswith("短片"),r[1]),reverse=True)

class Desk(Gtk.ApplicationWindow):
    def __init__(self,app):
        super().__init__(application=app,title="视觉防抖工作台")
        self.set_icon_name('camera-video')
        self.set_default_size(940,568)
        self.set_size_request(840,510)
        self.set_position(Gtk.WindowPosition.CENTER)
        self.job=None
        base=box()
        self.add(base)
        menu=add(base,box(True,6,'rail'))
        menu.set_size_request(202,-1)
        label(menu,'K8C   /   VISION','mark')
        label(menu,'视觉防抖','brand')
        self.nav=[]
        for i,(name,icon) in enumerate(PAGES):
            self.nav.append(button(menu,name,lambda i=i:self.go(i),'nav',icon))
        add(menu,box(),True)
        label(menu,'RK3588   ·   G431','small')
        label(menu,'USB 相机  +  MPU6050','small')
        main=add(base,box(True,0,'main'),True)
        self.head=label(main,'','heading')
        self.sub=label(main,'','sub')
        scroll=add(main,Gtk.ScrolledWindow(),True)
        scroll.set_policy(Gtk.PolicyType.NEVER,Gtk.PolicyType.AUTOMATIC)
        self.content=box(True,0)
        scroll.add(self.content)
        self.scroll=scroll
        self.notice=label(main,'','footer')
        self.connect("key-press-event",self.key)
        self.go(0)
        self.show_all()

    def key(self,_,e):
        if e.keyval==Gdk.KEY_Escape:self.close()
        elif Gdk.KEY_1<=e.keyval<=Gdk.KEY_4:self.go(e.keyval-Gdk.KEY_1)
        else:return False
        return True

    def row(self,name,desc,action,fn,main=False):
        parent=add(self.content,box(gap=14,style='primaryrow' if main else 'row'))
        left=add(parent,box(True,5),True)
        w=label(left,name,'item')
        w.set_tooltip_text(name)
        w=label(left,desc,'body')
        w.set_tooltip_text(desc)
        b=button(parent,action,fn,'primary' if main else 'action')
        b.set_valign(Gtk.Align.CENTER)
        return b

    def go(self,i):
        self.page=i
        for n,w in enumerate(self.nav):
            style=w.get_style_context()
            (style.add_class if n==i else style.remove_class)('selected')
        for w in self.content.get_children():w.destroy()
        self.head.set_text(PAGES[i][0])
        self.sub.set_text([
          '同时观察镜头画面与三维姿态。打开预览后，保持设备静止约 2 秒。',
          '回看原始画面和同步姿态，无需连接相机。空格暂停，方向键逐帧。',
          '同一段实拍，左侧原画，中间关闭惯性接管，右侧开启接管。',
          '先看使用说明和本轮验收结果。旧版实验与开发记录单独保留。'][i])
        rows=recordings()
        if i==0:
            self.row('实时预览与录制','出现「实时跟随」后按 B，录制 12 秒原画和姿态。','打开相机',lambda:self.run('ros-live'),True)
            label(self.content,'设备状态','section')
            dev=list(Path('/dev/v4l/by-id').glob('usb-HD_720P_Webcam_*-video-index0'))
            can=Path('/sys/class/net/can1/operstate')
            try:up=can.read_text().strip() in ('up','unknown')
            except OSError:up=False
            line=add(self.content,box(gap=26,style='status'))
            for k,ok in [('相机节点',len(dev)==1 and dev[0].exists()),('CAN 接口',up),('水平标定',(ROOT/'evidence/pan-calibration.json').is_file())]:
                label(line,'●  '+k+('可用' if ok else '待检查'),'ok' if ok else 'warn')
            button(line,'刷新',lambda:self.go(0),'link')
            label(self.content,'最近录制','section')
            if rows and rows[0][0]:self.clip(rows[0])
            else:label(self.content,'暂无默认录制，按 B 完成一次录制后会显示在这里。')
        elif i==1:
            if not rows:label(self.content,'还没有可回放的录制。请前往「实时采集」。')
            for entry in rows:self.clip(entry)
        elif i==2:
            self.row('独立实拍  ·  两段对照','N 切换录包，I 跳至接管，空格暂停，左右键逐帧。','开始对照',
                 lambda:self.run('eis-view','--versions',CHECK+'/previous',CHECK+'/current'),True)
            self.row('验收结果','本轮实时性能、图像配对率与防抖效果。','查看结果',lambda:self.doc('ACCEPTANCE.md'))
            self.row('纯视觉与融合','观察同一版本在开启和关闭陀螺辅助时的差别。','逐帧对照',lambda:self.run('eis-view'))
            self.row('实时性能采集','按 B 录制一次，保存取帧延迟、绘制间隔和配对数据。','开始采集',lambda:self.run('eis-accept'))
        else:
            self.row('使用说明','连接方式、操作快捷键、文件位置与排障。','阅读',lambda:self.doc('README.md'))
            self.row('项目目录','源码、驱动、录包、构建工具及原始验收记录。','打开目录',lambda:self.open(ROOT))
            self.row('本地预览','只看镜头和姿态，不启动 ROS 2，也不录制。','打开预览',lambda:self.run('live'))
            label(self.content,'历史实验','section')
            for title,case in [('独立防抖验证','cea1d90f1dac'),('水平防抖对照','6be8c8a10e80'),('新场景防抖实测','615e86322a71')]:
                self.row(title,'离线曲线   /   '+case,'查看曲线',lambda k=case:self.open(ROOT/f'evidence/eis-pair-{k}/report.html'))
            self.row('开发记录','按主题整理的算法、驱动及早期实验。','打开目录',lambda:self.open(ROOT/'docs'))
        self.notice.set_tooltip_text(None)
        self.notice.set_text(['接口状态仅供排查，实际采样请看预览。','共 %d 段录制   ·   播放不会修改原片。'%len(rows),
                              '回放不占用相机或 CAN。','快捷键  1 至 4 切换页面，Esc 关闭工作台。'][i])
        self.content.show_all()
        self.scroll.get_vadjustment().set_value(0)

    def clip(self,entry):
        latest,_,name,length=entry
        title=NAMES.get(name[5:],'联合录制 '+name[-6:])
        self.row(title+("   ·   最近" if latest and self.page==1 else ""),length+'     /     '+name,'回放',lambda:self.run('bag-view','bags/'+name))

    def doc(self,name):
        d=Gtk.Dialog(title='视觉防抖  /  '+name,transient_for=self,modal=True)
        d.set_default_size(740,510)
        d.add_button('关闭',Gtk.ResponseType.CLOSE)
        sw=Gtk.ScrolledWindow()
        sw.set_policy(Gtk.PolicyType.NEVER,Gtk.PolicyType.AUTOMATIC)
        body=box(True,8,'document')
        for s in (ROOT/name).read_text().splitlines():
            s=re.sub(r'\[([^]]+)\]\([^)]+\)',r'\1',s).replace('**','').replace('`','')
            if not s.strip():continue
            w=label(body,s.lstrip('# '),'item' if s.startswith('#') else 'body')
            w.set_ellipsize(Pango.EllipsizeMode.NONE)
            w.set_line_wrap(True)
            w.set_max_width_chars(54)
            w.set_selectable(True)
        sw.add(body)
        d.get_content_area().pack_start(sw,True,True,0)
        d.show_all()
        d.run()
        d.destroy()

    def open(self,path):
        try:Gio.AppInfo.launch_default_for_uri(path.as_uri(),None)
        except GLib.Error:self.notice.set_text('无法打开 '+str(path))
    def run(self,*args):
        if self.job:return
        self.log=tempfile.TemporaryFile()
        try:
            self.job=subprocess.Popen(['/bin/bash','run.sh',*args],cwd=ROOT,
                stdout=self.log,stderr=subprocess.STDOUT)
        except OSError as e:
            self.log.close()
            self.notice.set_text(str(e))
            return
        self.hide()
        GLib.timeout_add(240,self.check)
    def check(self):
        rc=self.job.poll()
        if rc is None:return True
        self.job=None
        self.go(self.page)
        if rc:
            self.log.seek(max(0,self.log.tell()-4096))
            lines=self.log.read().decode(errors='replace').strip().splitlines()
            msg=lines[-1] if lines else '请检查设备状态'
            self.notice.set_text('启动或运行异常   '+msg)
            self.notice.set_tooltip_text(msg)
        self.log.close()
        self.present()
        return False

def start(app):
    w=app.get_active_window()
    if w is None:w=Desk(app)
    if not w.job:w.present()

def style():
    css=Gtk.CssProvider()
    css.load_from_path(str(ROOT/'src/workbench.css'))
    Gtk.StyleContext.add_provider_for_screen(Gdk.Screen.get_default(),css,Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION)

if __name__=='__main__':
    app=Gtk.Application(application_id='cn.kickpi.Stabilizer')
    app.connect('startup',lambda *_:style())
    app.connect('activate',start)
    sys.exit(app.run(sys.argv))
