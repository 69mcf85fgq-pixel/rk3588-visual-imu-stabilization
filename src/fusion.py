"""Local pan calibration and bounded horizontal gyro assistance for 720p preview."""
from dataclasses import asdict,dataclass
import json
import math
from pathlib import Path
from statistics import median

MODEL=Path(__file__).resolve().parents[1]/"evidence/pan-calibration.json"

@dataclass(frozen=True)
class Model:
    axis:int
    lag_ms:int
    gain:float   # signed pixels per degree on the 160x90 optical-flow plane

    def __post_init__(self):
        if (type(self.axis)!=int or not 1<=self.axis<=3 or type(self.lag_ms)!=int
            or not -80<=self.lag_ms<=120 or not .25<=abs(self.gain)<=8):
            raise ValueError("invalid pan calibration")

    def save(self,path=MODEL):
        tmp=path.with_suffix(".tmp")
        tmp.write_text(json.dumps(asdict(self))+"\n")
        tmp.replace(path)

    @classmethod
    def load(cls,path=MODEL):
        try:
            return cls(**json.loads(path.read_text()))
        except (OSError,ValueError,TypeError,OverflowError):
            return None

def fit(name,lag,x,y,halves,detail):
    # Each half must support the same sign and comparable gain independently.
    midpoint=len(x)//2
    slopes=[]
    for j,sl in enumerate((slice(None,midpoint),slice(midpoint,None))):
        samples=[a/b for a,b in zip(x[sl],y[sl]) if abs(b)>6]
        if len(samples)<10 or abs(halves[j])<.72:
            detail.append("有效转动或分段相关性不足")
            return None
        slopes.append(median(samples))
    a,b=slopes
    detail.append(f"两段水平增益 {a:+.3f} / {b:+.3f} px/°")
    if a*b<=0 or abs(a-b)>.30*max(abs(a),abs(b)):
        detail.append("两段运动增益不一致")
        return None
    try:
        return Model("XYZ".index(name)+1,lag,(a+b)/2)
    except ValueError:
        detail.append("时移或增益超出实时补偿范围")
        return None

class Assist:
    def __init__(self):
        self.used=0
        self.skipped=0
        self.mismatch=0

    def horizontal(self,model,t,dt,dx,n,gyro,cut,now):
        # t is camera dequeue time. Timestamp both streams on the same host.
        # Require bracketing IMU samples, never extrapolate through a loss.
        if not model or n<8 or not 10000<=dt<=160000 or not gyro:
            return dx,False
        center=t-dt//2-model.lag_ms*1000
        if min(center,t-dt)<=cut or now-t>220000 or now-gyro[-1][0]>120000:
            self.skipped+=1
            return dx,False
        for i in range(len(gyro)-1,0,-1):
            a,b=gyro[i-1],gyro[i]
            if not a[0]<=center<=b[0]:
                continue
            span=b[0]-a[0]
            if a[0]<=cut or not 0<span<=90000:
                break
            axis=model.axis
            omega=a[axis]+(b[axis]-a[axis])*(center-a[0])/span
            predicted=model.gain*omega*dt/1e6
            if not math.isfinite(predicted) or abs(predicted)>16 or abs(dx-predicted)>.65+.60*abs(dx):
                self.mismatch+=1
                return dx,False
            # Do not turn sensor noise at rest into synthetic camera motion.
            if max(abs(dx),abs(predicted))<.12:
                return dx,False
            weight=.25 if n>=25 else .45
            self.used+=1
            return dx+weight*(predicted-dx),True
        self.skipped+=1
        return dx,False

def interval_rate(samples,axis,left,right):
    """Trapezoidal mean on an exactly bracketed interval; never extrapolate."""
    if not samples or left>=right or left<samples[0][0] or right>samples[-1][0]:
        return None
    area=0.
    covered=0
    for a,b in zip(samples,samples[1:]):
        if a[0]>=right or b[0]<=left:
            continue
        span=b[0]-a[0]
        if not 0<span<=90000:
            return None
        lo,hi=max(a[0],left),min(b[0],right)
        rate=a[axis]+(b[axis]-a[axis])*((lo+hi)*.5-a[0])/span
        area+=rate*(hi-lo)
        covered+=hi-lo
    return area/covered if covered==right-left and math.isfinite(area) else None


class AlignedAssist(Assist):
    """Bounded causal alignment, vision fallback and progressive re-entry."""
    def __init__(self,*,bridge=True):
        super().__init__()
        self.bridge=bridge
        self.bridged=0
        self.quiet_us=0
        self.engage=1.
        self.cut=0
        self.last_sample=None
        self.ramp=3
        self.gaps=self.resumed=self.integrated=self.midpoints=0
        self.state="vision"
        self.weight=0.
        self.method="none"

    def interrupt(self,cut):
        if cut>self.cut:
            if self.ramp:
                self.gaps+=1
            self.cut=cut
            self.ramp=0
            self.state="fallback"
            self.weight=0.

    def horizontal(self,model,t,dt,dx,n,gyro,cut,now):
        self.weight=0.
        self.method="none"
        self.interrupt(cut)
        if n>=8 or not model or not 10000<=dt<=90000:
            self.quiet_us=0
            self.engage=1.
        if not model:
            self.state="vision"
            return dx,False
        # Only the samples observable at this update are eligible.
        g=[r for r in gyro if self.cut<r[0]<=now]
        if g:
            if self.last_sample is not None and g[0][0]-self.last_sample>90000:
                self.interrupt(g[0][0]-1)
            for a,b in zip(g,g[1:]):
                if b[0]-a[0]>90000:
                    self.interrupt(b[0]-1)
            self.last_sample=g[-1][0]
            g=[r for r in g if r[0]>self.cut]
        if not g or now-g[-1][0]>90000:
            if self.last_sample is not None and now-self.last_sample>90000:
                self.interrupt(self.last_sample)
            self.state="fallback"
            self.skipped+=1
            return dx,False
        self.state="fallback" if not self.ramp else "vision"
        if (n<8 and not self.bridge) or not 10000<=dt<=90000 or not math.isfinite(dx):
            return dx,False
        right=t-model.lag_ms*1000
        left=right-dt
        if min(left,t-dt)<=self.cut or not 0<=now-t<=220000 or len(g)<2:
            self.skipped+=1
            return dx,False
        omega=interval_rate(g,model.axis,left,right)
        how="integral"
        if omega is None:
            # A full trailing edge may not arrive in the preview budget.
            # Use the midpoint only when it too is bracketed.
            mid=(left+right)*.5
            for a,b in zip(g,g[1:]):
                if a[0]<=mid<=b[0] and 0<b[0]-a[0]<=90000:
                    omega=a[model.axis]+(b[model.axis]-a[model.axis])*(mid-a[0])/(b[0]-a[0])
                    break
            how="midpoint"
        if omega is None:
            self.skipped+=1
            return dx,False
        pred=model.gain*omega*dt/1e6
        if not math.isfinite(pred) or abs(pred)>16:
            self.mismatch+=1
            return dx,False
        # Zero support means no trustworthy image displacement. Use only
        # bracketed gyro observations. Never integrate into a free-running pose.
        if n<8:
            if abs(pred)<.06 or abs(omega)<.8:
                self.quiet_us=min(120000,self.quiet_us+dt)
                if self.quiet_us>=120000:
                    self.engage=0.
                self.state="weak"
                return dx,False
            if self.ramp<3:
                self.ramp+=1
                self.resumed+=int(self.ramp==3)
            # After a featureless pause the gyro can lead the first
            # visible motion. Ease in over 120 ms without delaying frames.
            self.quiet_us=0
            self.engage=min(1.,self.engage+dt/120000.)
            self.weight=.80*min(self.ramp/3,self.engage)
            self.state="inertial"
            self.method=how
            self.bridged+=1
            self.used+=1
            self.integrated+=int(how=="integral")
            self.midpoints+=int(how=="midpoint")
            return self.weight*pred,True
        if abs(dx-pred)>.65+.60*abs(dx):
            self.mismatch+=1
            return dx,False
        if max(abs(dx),abs(pred))<.12:
            return dx,False
        if self.ramp<3:
            self.ramp+=1
            if self.ramp==3:
                self.resumed+=1
        self.method=how
        self.integrated+=int(how=="integral")
        self.midpoints+=int(how=="midpoint")
        self.state="blend" if self.ramp<3 else "fusion"
        # On high-support flow the gyro is an assistant, not a replacement.
        # Attenuate continuously before the gross disagreement rejection.
        disagreement=abs(dx-pred)
        gate=.65+.60*abs(dx)
        tolerance=.16+.10*abs(dx)
        trust=min(1.,(gate-disagreement)/(gate-tolerance))
        self.weight=(.25 if n>=25 else .45)*trust*trust*self.ramp/3
        self.used+=1
        return dx+self.weight*(pred-dx),True
