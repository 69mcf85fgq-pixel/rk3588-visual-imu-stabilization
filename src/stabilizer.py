"""Bounded, causal translation compensation in the 160 x 90 flow plane."""
from math import exp,hypot,isfinite,tanh,copysign

ZOOM=1.10

class Baseline:
    def __init__(self):
        self.x=self.y=0.
        self.vx=self.vy=0.

    def update(self,dt_us,count,dx,dy):
        if not 10000<=dt_us<=160000:
            self.__init__()
            return 0.,0.
        dt=dt_us/1e6
        if count<8 or not isfinite(dx+dy):
            # No reliable global flow. Return to center rather than integrating noise.
            dx=dy=0.
            self.vy=0.
            tau=.085
        else:
            k=1-exp(-dt/.115)
            self.vx+=k*(dx/dt-self.vx)
            self.vy+=k*(dy/dt-self.vy)
            # Persistent motion shortens the smoothing horizon during a pan.
            tau=.06+.15/(1+(hypot(self.vx,self.vy)/42)**2)
        decay=exp(-dt/tau)
        limit=.46*(1-1/ZOOM)
        self.x=max(-160*limit,min(160*limit,(self.x-dx)*decay))
        self.y=max(-90*limit,min(90*limit,(self.y-dy)*decay))
        return self.x,self.y

# With a nominal 50 ms IMU period, the interpolation point is the
# midpoint of the frame pair, not the end. Missing brackets use vision.
def preview_wait(model):
    if model is None:
        return 45000
    return min(65000,max(45000,32000-model.lag_ms*1000))

def continuous_gap(dt_us, previous_us):
    # Preserve the 80 ms dropout guard after a fast cadence. A camera running
    # at 12.5 Hz oscillates around 80 ms, even with consecutive frame IDs.
    return 10000 <= dt_us <= (90000 if 65000 <= previous_us <= 90000 else 80000)


class Stabilizer:
    """Leaky displacement with available one-frame preview and a soft knee."""
    def __init__(self):
        self.x=self.y=self.vy=0.
        self.previewed=False
        self.previous_us=0
        self.peak=0.
        self.fast=0.
        self.last_sign=0
        self.turns=0.

    @staticmethod
    def horizontal(offset,d,after,dt,limit,fast,preview,shake):
        # A short look-ahead on position, in actual pixels. Do not turn the
        # next frame's time jitter into an alternating position correction.
        if abs(d)<.012 and abs(after)<.012:
            return offset*exp(-dt/.075)
        # At 30 Hz retain ~86% of the accumulated displacement. Reserve
        # more crop for reversals on fast pans by following the next frame.
        keep=exp(-dt/.22)
        lead=(.26+.14*fast)*(1-shake)+.5*(1-keep)*shake if preview else 0.
        target=keep*(offset-d)+lead*after
        limit*=1-.12*fast
        knee=(.75-.32*fast)*limit
        if abs(target)<=knee:
            return target
        room=limit-knee
        return copysign(knee+room*tanh((abs(target)-knee)/room),target)

    @staticmethod
    def vertical(offset,velocity,d,after,dt,limit):
        # Persistent signed motion changes the time constant. Alternating
        # motion largely cancels in this estimate and keeps strong smoothing.
        velocity+=(d/dt-velocity)*(1-exp(-dt/.095))
        speed=max(abs(velocity),.32*abs(d)/dt)
        pan=speed**2/(speed**2+48**2)
        # Match the frame interval, not the UI refresh rate.
        alpha=1-exp(-dt*(2.65+12.3*pan))
        if abs(d)<.012 and abs(after)<.012 and abs(velocity)<2:
            d=after=0.
            alpha=max(alpha,1-exp(-dt/.075))
        # Smooth absolute image positions, expressed in this frame's
        # coordinates. The next displacement is used only if already ready.
        target=(1-alpha)*(offset-d)+alpha*after
        # Keep small corrections linear. Compress only near the crop edge:
        # applying tanh over the entire range weakens slow-pan stabilization.
        # Narrow the linear range when a pan can cross the budget in <70 ms.
        knee=.45*limit*min(1.,limit/max(.070*speed,1e-6))
        if abs(target)>knee:
            room=limit-knee
            target=copysign(knee+room*tanh((abs(target)-knee)/room),target)
        return target,velocity

    def update(self,dt_us,count,dx,dy,following=None,*,inertial=False):
        self.previewed=False
        if not continuous_gap(dt_us,self.previous_us):
            self.__init__()
            self.previous_us=dt_us
            return 0.,0.
        self.previous_us=dt_us
        dt=dt_us/1e6
        # A calibrated horizontal rate cannot substitute for vertical flow.
        inertial=inertial and count<8 and isfinite(dx) and abs(dx)<=16
        if not inertial and (count<8 or not isfinite(dx+dy)):
            self.peak*=exp(-dt/.35)
            self.vy=0.
            self.last_sign=0
            self.turns=0.
            self.x*=exp(-dt/.075)
            self.y*=exp(-dt/.075)
            return self.x,self.y
        nx=ny=0.
        if following is not None:
            gap,n,x,y=following
            if n>=8 and continuous_gap(gap,dt_us) and isfinite(x+y) and .65<=gap/dt_us<=1.5:
                self.previewed=True
                nx,ny=x,y*dt_us/gap
        limit=.46*(1-1/ZOOM)
        # Horizontal px/s on 160x90. Fast attack, slow release through a reversal.
        self.peak=max(self.peak*exp(-dt/.35),abs(dx)/dt,abs(nx)*1e6/gap if self.previewed else 0.)
        u=min(1.,max(0.,(self.peak-55.)/60.))
        self.fast=u*u*(3.-2.*u)
        # A rapid train of reversals is shake even when peak speed is
        # high. Avoid feeding it back through the next-frame term.
        self.turns*=exp(-dt/.32)
        if abs(dx)>.20:
            sign=1 if dx>0 else -1
            if self.last_sign and self.last_sign!=sign:
                self.turns+=1.
            self.last_sign=sign
        shake=max(0.,min(1.,(self.turns-1.5)/1.25))
        self.x=self.horizontal(self.x,dx,nx,dt,160*limit,self.fast,self.previewed,shake)
        if inertial:
            self.y*=exp(-dt/.075)
            self.vy=0.
        else:
            self.y,self.vy=self.vertical(self.y,self.vy,dy,ny,dt,90*limit)
        return self.x,self.y

def transform(w,h,iw,ih,offset,enabled):
    # Coordinates relative to the top-left corner of the preview.
    s=min(w/iw,h/ih)
    cw,ch=iw*s,ih*s
    left,top=(w-cw)*.5,(h-ch)*.5
    if enabled:
        s*=ZOOM
    dx,dy=offset if enabled else (0.,0.)
    tx=(w-iw*s)*.5+dx/160*iw*s
    ty=(h-ih*s)*.5+dy/90*ih*s
    return left,top,cw,ch,tx,ty,s
