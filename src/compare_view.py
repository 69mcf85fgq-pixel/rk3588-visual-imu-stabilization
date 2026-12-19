"""Side-by-side review of the exact same source frames. Uses no live hardware."""
import json,sys,time
from pair_bag import ROOT,BAGS,reader,Index
from pair_view import Viewer,GLib,Gtk,Gdk,paint,title
from stabilizer import transform,ZOOM

class Review(Viewer):
    def __init__(self,folder,before=None):
        self.folder=folder
        self.versions=before is not None
        if self.versions:
            from revision import compare
            pairs=compare(before,folder)
            results=[case for case,_ in pairs]
            self.traces={c['bag']:rows for c,rows in pairs}
        else:
            results=json.loads((folder/'metrics.json').read_text())
        self.cases=[q for q in results if q.get('details') and
                    q['details'].get('vision_wait_ms')==q['details']['fusion_wait_ms']
                    and (BAGS/q['bag']/'metadata.yaml').is_file()]
        if not self.cases:raise ValueError("没有可回放的同预算记录")
        self.cases.sort(key=lambda q:(q['details']['valid']<q['details']['frames']*.5,
                                       q['gain_pct'] is None,-q['details']['valid'],q['bag']))
        self.n=next((i for i,q in enumerate(self.cases) if q['bag']=='pair-cea1d90f1dac'),0)
        self.grid=True
        idx=self.read_case(self.n)
        super().__init__(idx,reader)
        self.win.set_title("K8C   /   水平防抖对照")
        self.win.resize(984,598)

    def read_case(self,i):
        case=self.cases[i]
        p=BAGS/case['bag']
        idx=Index(p)
        rows=self.traces[p.name] if self.versions else json.loads((self.folder/(p.name+'.json')).read_text())
        stats=case['details']
        if (not idx.common or stats['zoom']!=ZOOM or len(idx.frames)!=len(rows) or
            any(t//1000-idx.frames[0]//1000!=r['t_us'] for t,r in zip(idx.frames,rows))):
            raise ValueError("原包、时间戳或裁切倍率不匹配，需要重新计算")
        self.n=i
        for r in rows:
            r.setdefault("inertial",r.get("assist_state")=="inertial")
        self.rows,self.stats=rows,stats
        self.handoffs=[j for j,r in enumerate(rows) if r["inertial"] and
                       (j==0 or not rows[j-1]["inertial"])]
        self.ymax=max(1.,max(abs(r[m+'_res'] or 0.) for r in rows for m in ('raw','vision','fusion')))
        return idx

    def change(self,direction):
        idx=self.read_case((self.n+direction)%len(self.cases))
        self.stream.close()
        self.idx,self.stream=idx,reader(idx.path)
        self.start,self.end=idx.frames[0],idx.frames[-1]
        self.zero=idx.poses[idx.common[0]]
        self.paused=self.drag=False
        self.frame=-1
        self.load(0)
        self.origin=time.monotonic_ns()

    def key(self,w,e):
        if e.keyval in (Gdk.KEY_n,Gdk.KEY_N) and len(self.cases)>1:self.change(1)
        elif e.keyval in (Gdk.KEY_i,Gdk.KEY_I) and self.handoffs:
            self.paused=True
            self.load(next((i for i in self.handoffs if i>self.frame),self.handoffs[0]))
            self.canvas.queue_draw()
        elif e.keyval in (Gdk.KEY_g,Gdk.KEY_G):
            self.grid=not self.grid
            self.canvas.queue_draw()
        else:super().key(w,e)

    def press(self,w,e):
        if len(self.cases)>1 and e.button==1 and e.y<60 and e.x>w.get_allocated_width()-138:self.change(1)
        else:super().press(w,e)

    def draw(self,w,c):
        W,H=w.get_allocated_width(),w.get_allocated_height()
        white,grey,mint,amber,blue="#eff5ff","#9faec4","#52ddbd","#ffbc76","#72afff"
        def box(x,y,a,b,col):
            paint(c,col);c.rectangle(x,y,a,b);c.fill()
        def text(x,y,s,size=14,col=white,bold=False):
            title(c,x,y,s,size,col,bold)
        box(0,0,W,H,"#091220")
        stress=self.stats.get("stress_mode")
        heading={"normal":"实录接管对照","weak":"弱纹理模拟","blur":"模糊模拟","sparse":"低对比度模拟","burst":"间歇模糊模拟"}
        text(22,15,heading.get(stress,"改版前后对照" if self.versions else "水平防抖对照"),22,white,True)
        text(195,22,f"{self.n+1:02} / {len(self.cases):02}     {self.idx.path.name}",14,grey)
        text(W-338,21,"相同等待预算  %.0f ms"%self.stats['fusion_wait_ms'],14,mint)
        box(W-138,13,116,34,"#183853")
        text(W-122,19,"下一段  N   ›" if len(self.cases)>1 else "同帧回放",15,white,True)
        row=self.rows[self.frame]
        col=(W-64)/3
        h=min(col*9/16,H-360)
        colors=(grey,blue,mint)
        modes=('raw','vision','fusion')
        labels=('原画','改动前 · 融合','改动后 · 融合') if self.versions else ('原画','纯视觉','视觉 + IMU')
        for i,(m,name,color) in enumerate(zip(modes,labels,colors)):
            x=20+i*(col+12)
            box(x,64,col,h+94,"#122237")
            text(x+12,74,name,16,color,True)
            if i==2:
                tag="惯性接管" if row.get("inertial") else "本帧已辅助" if row["used"] else "回中" if row.get("points")==0 else "本帧用视觉"
                text(x+col-102,76,tag,12,amber if row.get("inertial") else white)
            offset=(row.get(m+'_x',0)/8,row.get(m+'_y',0)/8)
            a,b,cw,ch,tx,ty,s=transform(col,h,self.image.get_width(),self.image.get_height(),offset,i!=0)
            c.save()
            c.translate(x,105);c.rectangle(a,b,cw,ch);c.clip()
            c.translate(tx,ty);c.scale(s,s)
            Gdk.cairo_set_source_pixbuf(c,self.image,0,0);c.paint();c.restore()
            if self.grid:
                c.save();c.set_source_rgba(1,1,1,.4);c.set_line_width(1)
                c.move_to(x+col/2,105);c.line_to(x+col/2,105+h)
                c.move_to(x,105+h/2);c.line_to(x+col,105+h/2);c.stroke();c.restore()
            if m not in self.stats:
                text(x+12,119+h,"轨迹不足，不评分",14,grey)
                continue
            text(x+12,119+h,"RMS  %.3f"%self.stats[m]['rms'],15,color,True)
            text(x+col-117,120+h,"P95  %.3f"%self.stats[m]['p95'],14,grey)
        gain=self.cases[self.n]['gain_pct']
        stats=self.stats
        poor=stats['valid']<stats['frames']*.5
        label=("有效窗口不足一半，不下结论" if poor else "低残差片段，比较绝对值" if gain is None else
               ("新版相对旧版  RMS " if self.versions else "融合相对纯视觉  RMS ")+("降低" if gain>=0 else "升高")+f" {abs(gain):.2f}%")
        if stress=="normal":
            from acceptance import LIMITS
            poor=stats['valid']<stats['frames']*LIMITS['min_valid']
            if poor:
                label="全段有效覆盖不足，暂不判定"
            label+=f"   ·   接管可评分 {stats['bridge_valid']} / {stats['bridged']}"
            if stats['bridge_valid']<LIMITS['min_scored_bridge']:
                label+="（样本不足）"
        elif stress and stats["bridged"]:
            label=f"橙色标记为惯性接管   {stats['bridged']} 帧中 {stats['bridge_valid']} 帧可评分"
        text(22,175+h,label,16,amber if poor or (gain or 0)<0 else mint,True)
        text(W-386,177+h,f"有效帧 {stats['valid']} / {stats['frames']}    ·    水平残差 (px)    ·    越低越好",13,grey)
        y=210+h
        height=H-104-y
        box(20,y,W-40,height,"#101f32")
        box(20,y+height/2,W-40,1,"#344a60")
        def xat(r):return 22+(W-44)*r['t_us']/max(1,self.rows[-1]['t_us'])
        for r in self.rows:
            if r.get("inertial"):box(xat(r),y+1,3,5,amber)
        for m,color in zip(modes,colors):
            paint(c,color);c.set_line_width(1.45)
            fresh=True
            for r in self.rows:
                value=r[m+'_res']
                if value is None:
                    fresh=True;continue
                (c.move_to if fresh else c.line_to)(xat(r),y+height*(.5-.45*value/self.ymax))
                fresh=False
            c.stroke()
        box(xat(row),y,1,height,white)
        box(24,H-78,96,42,"#1a625d")
        text(54,H-69,"重播" if self.when==self.end else "播放" if self.paused else "暂停",15,white,True)
        text(145,H-84,f"{(self.when-self.start)/1e9:.2f} / {(self.end-self.start)/1e9:.2f} s   ·   第 {self.frame+1} 帧",14)
        hint="空格 暂停     ← → 逐帧     G 参考线     " + ("N 下一段     " if len(self.cases)>1 else "") + "Esc 退出"
        if self.handoffs:
            hint="I 接管   "+hint
        text(W-482,H-84,hint,13,grey)
        pos=(self.when-self.start)/max(1,self.end-self.start)*(W-182)
        box(145,H-48,W-182,7,"#2e4059");box(145,H-48,pos,7,mint)
        box(142+pos,H-53,6,17,white)
        return False

def main():
    if "--versions" in sys.argv:
        from pathlib import Path
        args=[arg for arg in sys.argv[1:] if arg not in ("--versions","--test")]
        if len(args)!=2:raise SystemExit("用法 eis-view --versions 旧结果目录 新结果目录")
        app=Review(Path(args[1]),Path(args[0]))
    else:
        dirs=[p.parent for p in (ROOT/'evidence').glob('compare-*/metrics.json')
              if any(p.parent.glob('pair-*.json'))]
        if not dirs:raise SystemExit("先运行 bash run.sh eis-compare")
        marker=ROOT/"evidence"/"compare-latest.txt"
        latest=marker.read_text().strip() if marker.is_file() else None
        dirs.sort(key=lambda p:(p.name==latest,(p/'metrics.json').stat().st_mtime_ns),reverse=True)
        for folder in dirs:
            try:
                app=Review(folder)
                break
            except (ValueError,KeyError,TypeError,OSError,IndexError) as err:
                print(f"跳过不可用的报告 {folder.name} · {err}",file=sys.stderr)
        else:
            raise SystemExit("没有与原包匹配的同预算记录，请运行 bash run.sh eis-compare")
    try:
        if '--test' in sys.argv:
            import cairo
            for _ in app.cases:
                app.load(len(app.rows)//2)
                app.load(1)
                surface=cairo.ImageSurface(cairo.FORMAT_ARGB32,984,598)
                app.draw(app.canvas,cairo.Context(surface))
                print("PASS seek & render",app.idx.path.name,len(app.rows))
                app.change(1)
            return
        Gtk.main()
    finally:app.stream.close()
if __name__=="__main__":main()
