"""Make display liveness independent of the camera and pairing statistics."""
from calibration import RestInput
from pose import Pose

STALE_US=250_000
MAX_BRIDGE_US=1_250_000

def recent(poses,now):
    return poses[-1] if poses and 0 <= now-poses[-1][0] < STALE_US else None

class Tracking:
    def __init__(self):
        self.pose=Pose()
        self.rest=RestInput()
        self.stamp=None
        self.paused=False
        self.epoch=0
        self.reused=0

    def reset(self):
        self.pose.invalidate()
        self.rest.window.clear()
        self.stamp=None
        self.paused=False
        self.epoch+=1

    def event(self,tag):
        if tag in ("CAN_WAIT","IMU_WAIT"):
            if not self.paused or self.stamp is not None:
                self.reset()
        self.paused=True

    def add(self,t,s):
        p=self.pose
        gap=t-self.stamp if self.stamp is not None else 0
        cut=self.paused or gap>120_000
        if p.previous:
            seq,tick=p.previous
            dt=(s[1]-tick)&0xffffffff
            n=(s[0]-seq)&0xffff
            scale=1000 if len(s)==9 and s[8]==1000 else 250
            # Resume only with advancing MCU time and sequence in the same range.
            # Never integrate the first gyro reading across the missing interval.
            if not (0<n<32768 and 0<dt<=1250 and scale==p.range_dps
                    and 0<gap<=MAX_BRIDGE_US and abs(dt*1000-gap)<250000):
                self.reset()
                cut=True
            elif cut or dt>250:
                cut=True
                if p.bias is None:
                    self.reset()
                else:
                    p.previous=None
                    self.reused+=1
        self.paused=False
        self.stamp=t
        ready=p.add(s if p.bias is not None else self.rest.feed(s))
        return ready,cut
