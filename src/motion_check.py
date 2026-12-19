"""Horizontal pan experiment. Timestamps use the K8C monotonic arrival clock."""
from bisect import bisect_left
from statistics import pstdev
from collections import deque
import tempfile
import math
from pathlib import Path
from dual_probe import save
from fusion import fit, Model, MODEL

def correlation(a,b):
    n=len(a)
    u=sum(a)/n
    v=sum(b)/n
    x=[i-u for i in a]
    y=[i-v for i in b]
    d=(sum(i*i for i in x)*sum(i*i for i in y))**.5
    return sum(i*j for i,j in zip(x,y))/d if d else 0.

def estimate(flow,gyro,accepted=None):
    # flow = (frame midpoint, tracked points, horizontal px/s, vertical px/s)
    valid=[r for r in flow if r[1]>=8]
    detail=[f"可用画面对 {len(valid)}/{len(flow)}，已校准六轴样本 {len(gyro)}"]
    if len(gyro)<80 or gyro[-1][0]-gyro[0][0]<8_000_000:
        return "六轴样本不足，静置后重试",detail
    ts=[r[0] for r in gyro]
    if any(not 0<b-a<=120000 for a,b in zip(ts,ts[1:])):
        return "六轴采集中断，请重试",detail
    if len(valid)<55 or len(valid)<.45*len(flow):
        return "画面特征不足，请对准书架",detail
    # Every trial shift uses the same frames. No extrapolation or gap filling.
    rows=[r for r in valid if ts[0]+250000<r[0]<ts[-1]-250000]
    if len(rows)<45 or any(b[0]-a[0]>1_000_000 for a,b in zip(rows,rows[1:])):
        return "画面跟踪中断，请慢一点",detail
    x=[r[2] for r in rows]
    if pstdev(x)<7 or min(sum(z>5 for z in x),sum(z< -5 for z in x))<5:
        return "水平画面运动不足",detail
    if pstdev(r[3] for r in rows)>1.3*pstdev(x):
        return "请保持水平，减少上下晃动",detail
    # Compare all axes. Roll can dominate the IMU without causing a horizontal pan.
    candidates=[]
    mid=len(x)//2
    for axis in (1,2,3):
        g=[r[axis] for r in gyro]
        if pstdev(g)<4 or min(sum(z>5 for z in g),sum(z< -5 for z in g))<7:
            continue
        def at(t):
            i=bisect_left(ts,t)
            return g[i-1]+(g[i]-g[i-1])*(t-ts[i-1])/(ts[i]-ts[i-1])
        scores=[]
        for lag in range(-240,241,10):
            # A positive lag means image motion arrived later.
            y=[at(r[0]-lag*1000) for r in rows]
            scores.append((correlation(x,y),lag,y))
        r,lag,y=max(scores,key=lambda v:abs(v[0]))
        name="XYZ"[axis-1]
        halves=[correlation(x[:mid],y[:mid]),correlation(x[mid:],y[mid:])]
        detail.append(f"{name} 轴相关系数 {r:+.3f}，前后半段 {halves[0]:+.3f} / {halves[1]:+.3f}，候选偏移 {lag:+d} ms")
        candidates.append((abs(r),name,r,lag,halves,scores,y))
    if not candidates:
        return "请左右往返转动两到三次",detail
    candidates.sort(reverse=True)
    _,name,r,lag,halves,scores,y=candidates[0]
    if any(sum(abs(j)>5 and abs(k)>6 for j,k in zip(gy,vx))<max(4,len(gy)*.10)
           for gy,vx in ((y[:mid],x[:mid]),(y[mid:],x[mid:]))):
        return "前后两段都要转动，请重试",detail
    if len(candidates)>1 and candidates[0][0]-candidates[1][0]<.045:
        return "多轴运动相近，请只左右转动",detail
    if abs(r)<.72 or min(h*r for h in halves)<.32 or abs(lag)==240:
        return "对应不稳定，请分两段左右转动",detail
    if max(abs(v) for v,d,_ in scores if abs(d-lag)>=100)>abs(r)-.025:
        return f"运动对应 · {name} 轴 · 时差不明确",detail
    if accepted is not None:
        model=fit(name,lag,x,y,halves,detail)
        if model:
            accepted.append(model)
            return f"{name} 轴融合就绪 · 时移 {lag:+d} ms",detail
        return "标定不稳定，保留视觉防抖",detail
    return f"运动对应 · {name} 轴 · 画面 {lag:+d} ms",detail

class Pan:
    def __init__(self,automatic=False,profile=MODEL):
        self.flow=deque(maxlen=600)
        self.gyro=deque(maxlen=480)
        self.start=None
        self.status="按 M 标定左右转动"
        self.last_cut=0
        self.profile=profile
        self.model=Model.load(profile)
        self.path=None
        self.automatic=automatic
        self.next_check=0
        self.saved_at=0
        self.started=0

    def begin(self,now,ready):
        if self.start is not None:
            return
        if not ready:
            self.status="等实时跟随后再按 M"
            return
        # A changed mounting can invert the sign. Never reload the old
        # calibration after a failed or interrupted re-calibration.
        self.model=None
        try:
            self.path=Path(tempfile.mkdtemp(prefix="pan-",dir=self.profile.parent))
            (self.path/"result.txt").write_text("记录中，尚未完成标定。\n")
            if self.profile.exists():
                self.profile.replace(self.path/"previous-calibration.json")
        except OSError as exc:
            self.path=None
            self.status="无法保存标定，请检查存储后重试"
            print(self.status,exc,flush=True)
            return
        self.started=self.start=now
        self.next_check=now+12_000_000
        self.saved_at=0
        print("标定目录",self.path,flush=True)

    def window(self,now):
        return ([r for r in list(buf) if self.start<=r[0]<now] for buf in (self.flow,self.gyro))

    def snapshot(self,now,lines=None):
        if not self.path or self.start is None:
            return
        self.saved_at=now
        data,imu=self.window(now)
        try:
            for name,header,rows in (("flow","mid_us,points,vx_px_s,vy_px_s",data),
                                      ("gyro","host_us,gx_deg_s,gy_deg_s,gz_deg_s",imu)):
                tmp=self.path/(name+".tmp")
                save(tmp,header,rows)
                tmp.replace(self.path/(name+".csv"))
            if lines:
                (self.path/"result.txt").write_text("\n".join(lines)+"\n")
        except OSError as err:
            print("未能保存对照数据",err,flush=True)
            self.path=None

    def update(self,now):
        if self.start is None:
            return
        elapsed=(now-self.start)/1e6
        if now<self.next_check:
            if now-self.saved_at>=1_000_000:
                self.snapshot(now)
            prompt="慢慢左右转动，往返三四次" if self.automatic or 1<=elapsed<11 else "保持静止"
            self.status="继续左右转动，正在检查" if elapsed>=0 and self.next_check-self.started>12_000_000 else f"{math.ceil((self.next_check-now)/1e6)} s  ·  {prompt}"
            return
        end=self.next_check
        self.start=end-12_000_000
        data,imu=self.window(end)
        accepted=[]
        if self.start<=self.last_cut<=end:
            self.status,details="六轴采集中断，请重试",[]
        else:
            self.status,details=estimate(data,imu,accepted)
        print(self.status,*details,sep=" / ",flush=True)
        if accepted:
            self.model=accepted[0]
            try:
                self.model.save(self.profile)
            except OSError as err:
                print("标定仅在本次运行生效",err,flush=True)
        self.snapshot(end,[self.status,*details,
            "正值表示画面运动晚于陀螺仪到达。仅是该动作的主机时序估计，未作硬件同步。"])
        if self.automatic and not accepted and end-self.started<85_000_000:
            self.next_check=end+2_000_000
            self.start=self.next_check-12_000_000
            return
        self.start=None
        self.automatic=False
