"""K8C arrival-time pairing. All host times are CLOCK_MONOTONIC microseconds."""
from bisect import bisect_left, bisect_right
import csv
import math
from pathlib import Path
import subprocess as sp
import sys
from tempfile import mkdtemp
from threading import Event, Thread
import time

ROOT = Path(__file__).resolve().parents[1]
CAN = ROOT.parent / "k8c-g431-can"
LIMIT = 40_000

def frame_issue(f):
    _,dq,driver,_,diff=f
    if diff < -1:
        return "decode_error"
    if dq-driver>100000:
        return "stale"
    return ""

def pair(frames, samples, breaks):
    # Each link transition is a cut, even if the outage was short.
    ts = [s[0] for s in samples]
    for t in (ts, [f[1] for f in frames], breaks):
        if any(a >= b for a,b in zip(t,t[1:])):
            raise ValueError("时间戳未严格递增")
    for seq, dq, driver, size, diff in frames:
        i = bisect_left(ts, dq)
        near = [k for k in (i-1, i) if 0 <= k < len(ts)
                and bisect_right(breaks,ts[k]) == bisect_right(breaks,dq)]
        if not near or frame_issue((seq,dq,driver,size,diff)):
            yield seq, None, None
            continue
        k = min(near, key=lambda k: abs(ts[k]-dq))
        dt = ts[k]-dq
        yield (seq, k, dt) if abs(dt)<=LIMIT else (seq, None, None)

def rate(ts):
    return (len(ts)-1)*1e6/(ts[-1]-ts[0]) if len(ts)>1 else 0

def save(path, header, rows):
    with path.open("x", newline="") as f:
        w = csv.writer(f)
        w.writerow(header.split(","))
        w.writerows(rows)

def capture(device, seconds, height):
    sys.path.insert(0,str(CAN/"host"))
    from pose import sample
    samples, cuts, errors, frames = [], [], [], []
    mode = "MODE,unknown"
    ready = Event()
    proc = sp.Popen(["bash","run.sh","pose-stream"],cwd=CAN, stdin=sp.PIPE,
                    stdout=sp.PIPE,stderr=sp.STDOUT)
    def read_imu():
        try:
            for raw in proc.stdout:
                stamp = time.monotonic_ns()//1000
                line = raw.decode(errors="replace").strip()
                s = sample(line)
                if s is None:
                    if line.startswith(("CAN_","IMU_")):
                        cuts.append(stamp)
                    print(line,flush=True)
                    continue
                if samples and (s[1] <= samples[-1][2] or stamp-samples[-1][0]>120000):
                    cuts.append(stamp)
                samples.append((stamp,*s[:8],s[8] if len(s)==9 else 250))
                if len(samples)>=3:
                    ready.set()
        except Exception as exc:
            errors.append(str(exc))
        finally:
            ready.set()
    thread = Thread(target=read_imu,daemon=True)
    thread.start()
    try:
        if not ready.wait(15) or len(samples)<3:
            raise RuntimeError("未收到连续六轴样本 " + " ".join(errors))
        print(f"两路采集中，持续 {seconds} 秒，图像只在内存中处理。", flush=True)
        result = sp.run([str(ROOT/"build/frame-clock"),device,str(seconds),height],
                        stdout=sp.PIPE,timeout=seconds+5,text=True)
        time.sleep(0.10)
        for line in result.stdout.splitlines():
            if line.startswith("MODE,"):
                mode=line
            if line.startswith("FRAME,"):
                _,seq,dq,driver,size,diff = line.split(",")
                frames.append((int(seq),int(dq),int(driver),int(size),float(diff)))
        if result.returncode or len(frames)<2:
            raise RuntimeError(f"摄像头采集失败，返回值 {result.returncode}")
        if proc.poll() is not None:
            raise RuntimeError("CAN 进程提前退出")
    finally:
        proc.stdin.close()
        try:
            proc.wait(timeout=3)
        except sp.TimeoutExpired:
            proc.terminate()
            proc.wait(timeout=2)
        thread.join(timeout=1)
        proc.stdout.close()
    if errors or thread.is_alive() or proc.returncode:
        raise RuntimeError(f"六轴采集异常 {proc.returncode} {errors}")
    return frames, samples, sorted(set(cuts)), mode

def steady(frames):
    # Only the first frame may be labelled startup; later stalls count as failures.
    return frames[1:] if frame_issue(frames[0])=="stale" else frames

def report(frames,samples,cuts,mode):
    out=Path(mkdtemp(prefix="dual-",dir=ROOT/"evidence"))
    save(out/"imu.csv","host_us,seq,tick_ms,ax,ay,az,gx,gy,gz,range_dps",samples)
    save(out/"cuts.csv","host_us",((x,) for x in cuts))
    rows=list(pair(frames,samples,cuts))
    save(out/"frames.csv","seq,dq_us,driver_or_dq_us,mjpg_bytes,luma_mad,imu_index0,imu_minus_dq_us,status",
         ((*f,k,dt,frame_issue(f) or ("paired" if k is not None else "no_imu")) for f,(_,k,dt) in zip(frames,rows)))
    diffs=sorted(abs(dt) for _,_,dt in rows if dt is not None)
    p95=diffs[math.ceil(.95*len(diffs))-1]/1000 if diffs else None
    gaps=sum((b[0]-a[0])%2**32!=1 for a,b in zip(frames,frames[1:]))
    bad=sum(f[4]<-1 for f in frames)
    valid=len(diffs)
    stale=sum(frame_issue(f)=="stale" for f in frames)
    active=[s[0] for s in samples if frames[0][1]<=s[0]<=frames[-1][1]]
    useful=steady(frames)
    paired=sum(k is not None for _,k,_ in rows[-len(useful):])
    skips=sum((b[0]-a[0])%2**32!=1 for a,b in zip(useful,useful[1:]))
    startup=len(frames)-len(useful)
    good=(len(useful)>=2 and paired==len(useful) and not bad and not cuts and not skips
          and len(active)>=2 and max(b-a for a,b in zip(active,active[1:]))<=120000)
    lines=[mode,
        f"启动剔除 {startup} 帧，后续配对 {paired}/{len(useful)}，后续帧号不连续 {skips} 处，{'采集通过' if good else '需检查'}",
        f"图像采集期间 IMU {rate(active):.2f} Hz，驱动至取帧超过 100 ms {stale} 帧",
        f"视频 {len(frames)} 帧，{rate([f[1] for f in frames]):.2f} fps，帧号不连续 {gaps} 处，解码失败 {bad} 帧",
        f"IMU {len(samples)} 组，{rate([s[0] for s in samples]):.2f} Hz，分段边界 {len(cuts)} 个",
        f"主机到达时间匹配 {valid}/{len(frames)}，窗口 ±40 ms，绝对时间差 P95 {p95} ms",
        "该值含 USB、轮询和用户态调度延迟，不代表曝光与采样的物理同步误差。"]
    (out/"summary.txt").write_text("\n".join(lines)+"\n")
    print(*lines,out,sep="\n")
    return good

if __name__=="__main__":
    try:
        duration=int(sys.argv[2])
        if not 2<=duration<=60:
            raise ValueError("采集时长须为 2 到 60 秒")
        if sys.argv[3] not in ("480","720"):
            raise ValueError("高度请选择 480 或 720")
        ok=report(*capture(sys.argv[1], duration, sys.argv[3]))
        sys.exit(0 if ok else 1)
    except (OSError,ValueError,RuntimeError,sp.TimeoutExpired) as exc:
        sys.exit(str(exc))
