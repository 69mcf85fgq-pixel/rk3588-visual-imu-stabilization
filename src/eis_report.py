"""Compare four bounded preview paths on identical MCAP images and timestamps."""
from bisect import bisect_right
import csv
import ctypes as ct
from dataclasses import asdict
import json
import math
from pathlib import Path
import sys
from time import perf_counter_ns
from pair_bag import (ROOT, IMAGE, FUSED, RAW, TOPICS, choose, entries,
                      deserialize_message, stamp)
from stabilizer import ZOOM, Stabilizer, Baseline, preview_wait, continuous_gap
from fusion import Model, Assist, AlignedAssist
from capture_quality import annotate_imu, quality
from dual_probe import LIMIT

MODES=("raw","vision","fusion","baseline")
WINDOW=100000  # 100 ms either side
def p95(xs):
    return sorted(xs)[math.ceil(.95*len(xs))-1] if xs else None

def gyro_data(path):
    raw=set()
    gyro=[]
    for topic,data,_ in entries(path):
        if topic==IMAGE:
            continue
        m=deserialize_message(data,TOPICS[topic])
        s=stamp(m)
        if topic==RAW:
            raw.add(s)
        elif topic==FUSED:
            v=m.angular_velocity
            gyro.append((s,math.degrees(v.x),math.degrees(v.y),math.degrees(v.z)))
    return [(s//1000,x,y,z) for s,x,y,z in gyro if s in raw]

def engine():
    lib=ct.CDLL(str(ROOT/"build/bench-flow.so"))
    ptr,dbl=ct.c_void_p,ct.c_double
    lib.create_trial.restype=ptr
    lib.destroy_trial.argtypes=[ptr]
    lib.destroy_trial.restype=None
    lib.select_image.argtypes=[ptr,ct.c_int]
    lib.select_image.restype=None
    lib.measure.argtypes=[ptr,ct.c_char_p,ct.c_int,ct.c_int,ct.POINTER(dbl)]
    lib.rendered.argtypes=[ptr,ct.c_int,dbl,dbl,dbl,ct.POINTER(dbl)]
    return lib

def trial(path,model,*,equal_wait=False,stress=None):
    # In stress tests the fourth lane is the immediately preceding algorithm.
    ab=stress is not None
    mode={None:0,"normal":0,"weak":1,"blur":2,"sparse":3,"burst":4}[stress]
    gyro=gyro_data(path)
    ts=[row[0] for row in gyro]
    if not ts or any(b<=a for a,b in zip(ts,ts[1:])):
        raise ValueError("无配对姿态或时间戳异常")
    lib=engine()
    out=(ct.c_double*4)()
    lib.stress_mode.argtypes=[ct.c_void_p,ct.c_int]
    lib.stress_mode.restype=None
    ctx=lib.create_trial()
    lib.stress_mode(ctx,mode)
    helper,old=AlignedAssist(),Assist()
    rows=[]
    wait=preview_wait(model)
    old_wait=max(45000,50000-model.lag_ms*1000)
    if ab:
        old=AlignedAssist(bridge=False)
        old_wait=wait
        equal_wait=True
    def motion():
        prev=None
        previous_gap=0
        for topic,data,_ in entries(path):
            if topic!=IMAGE:
                continue
            msg=deserialize_message(data,TOPICS[topic])
            jpg=msg.data.tobytes()
            t=stamp(msg)//1000
            dt=t-prev if prev is not None else 0
            if prev is not None and dt<=0:
                raise ValueError("相机时间戳未递增")
            reset=not continuous_gap(dt,previous_gap)
            previous_gap=dt
            if not lib.measure(ctx,jpg,len(jpg),reset,out):
                raise ValueError(f"第 {len(rows)+1} 帧不是可解码的 720p JPEG")
            yield t,dt,reset,*out
            prev=t

    def blend(assist,deadline):
        j=bisect_right(ts,t+deadline)
        usable=gyro[max(0,j-12):j]
        cut=max((b[0] for a,b in zip(usable,usable[1:]) if b[0]-a[0]>90000),default=0)
        return assist.horizontal(model,t,0 if reset else dt,dx,n,usable,cut,t+deadline)

    try:
        seq=motion()
        current=next(seq,None)
        while current is not None:
            t,dt,reset,n,dx,dy,common=current
            lib.select_image(ctx,reset)
            current=next(seq,None)
            # Only admit the next flow if its recorded timestamp plus
            # fixed 5 ms flow allowance falls inside the preview budget.
            def available(deadline):
                if current and not current[2] and current[1]+5000<=deadline:
                    return current[1],*current[3:6]
            if reset:
                vision,fused,baseline=Stabilizer(),Stabilizer(),Baseline()
                vision.previous_us=fused.previous_us=dt
                if ab:
                    baseline=Stabilizer()
                    baseline.previous_us=dt
            start=perf_counter_ns()
            v=vision.update(dt,n,dx,dy,available(wait if equal_wait else preview_wait(None)))
            vc=(perf_counter_ns()-start)/1000
            start=perf_counter_ns()
            pred,used=blend(helper,wait)
            f=fused.update(dt,n,pred,dy,available(wait),inertial=helper.state=="inertial")
            fc=(perf_counter_ns()-start)/1000
            start=perf_counter_ns()
            prior,old_used=blend(old,old_wait)
            b=(baseline.update(dt,n,prior,dy,available(wait)) if ab else
               baseline.update(dt,n,prior,dy))
            bc=(perf_counter_ns()-start)/1000
            if not rows:
                origin=t
            row=dict(t_us=t-origin,dt_us=dt,reset=int(reset),points=int(n),used=int(used),old_used=int(old_used),input_dx=dx*8 if n else None,
                     input_dy=dy*8 if n else None,fast=fused.fast,method=helper.method,
                     imu_weight=helper.weight,assist_state=helper.state,
                     preview=int(fused.previewed),flow_us=common,vision_us=vc,fusion_us=fc,baseline_us=bc)
            for k,(mode,z,offset) in enumerate(zip(MODES,(1.,ZOOM,ZOOM,ZOOM),((0.,0.),v,f,b))):
                if not lib.rendered(ctx,k,z,*offset,out):
                    raise ValueError("离线重采样失败")
                # Normalize all motions back to the same 1280-pixel sensor width.
                row[mode+"_points"]=int(out[0])
                row[mode+"_dx"]=2*out[1]/z if out[0] else None
                row[mode+"_dy"]=2*out[2]/z if out[0] else None
                row[mode+"_x"]=offset[0]*8
                row[mode+"_y"]=offset[1]*8
            rows.append(row)
    finally:
        lib.destroy_trial(ctx)
    return rows,dict(bridged=helper.bridged,assisted=helper.used,rejected=helper.mismatch,skipped=helper.skipped,
                     integrated=helper.integrated,midpoints=helper.midpoints,resumed=helper.resumed,
                     fast_frames=sum(r["fast"]>=.5 for r in rows),
                     gyro_count=len(gyro),gyro_peak=max(abs(g[model.axis]) for g in gyro),
                     vision_wait_ms=(wait if equal_wait else preview_wait(None))/1000,
                     fusion_wait_ms=wait/1000,baseline_wait_ms=old_wait/1000,baseline_used=old.used,
                     previewed=sum(r["preview"] for r in rows),model=asdict(model),
                     **annotate_imu(rows,ts,origin,LIMIT))

def chord(rows):
    # Interpolate cumulative horizontal displacement at ±100ms on each
    # uninterrupted common track. No bridging gaps or mode-specific masks.
    times=[r["t_us"] for r in rows]
    valid=[all(r[m+"_dx"] is not None for m in MODES) for r in rows]
    segments=[0]
    for i in range(1,len(rows)):
        segments.append(segments[-1]+int(not valid[i]))
    for mode in MODES:
        x=[0.]
        for i in range(1,len(rows)):
            x.append(x[-1]+rows[i][mode+"_dx"] if valid[i] else 0.)
        def point(t,i):
            j=bisect_right(times,t)-1
            if j<0 or j>=len(times) or segments[j]!=segments[i]:
                return None
            if times[j]==t:
                return x[j]
            if j+1>=len(times) or segments[j+1]!=segments[i]:
                return None
            return x[j]+(x[j+1]-x[j])*(t-times[j])/(times[j+1]-times[j])
        for i,r in enumerate(rows):
            t=times[i]
            a,b=point(t-WINDOW,i),point(t+WINDOW,i)
            r[mode+"_res"]=None if a is None or b is None else x[i]-(a+b)/2
            r[mode+"_pan"]=None if a is None or b is None else (b-a)*1e6/(2*WINDOW)

def summary(rows,stats):
    chord(rows)
    valid=[r for r in rows if r["raw_res"] is not None]
    if len(valid)<20:
        raise ValueError("四路共同有效的轨迹窗口不足 20 个，无法可靠比较")
    stats.update(quality(rows))
    # Sensitivity check only. This reuses the live flow, so it is not
    # independent evidence and does not replace the rendered-image metric.
    proxy=[]
    for i,row in enumerate(rows):
        vals={"t_us":row["t_us"]}
        for m in MODES:
            vals[m+"_dx"]=(row["input_dx"]+row[m+"_x"]-rows[i-1][m+"_x"]
                         if i and row["input_dx"] is not None else None)
        proxy.append(vals)
    chord(proxy)
    stats["proxy_count"]=sum(p["raw_res"] is not None for p in proxy)
    stats["proxy_rms"]=[math.sqrt(sum(p[m+"_res"]**2 for p in proxy if p[m+"_res"] is not None)
                        /stats["proxy_count"]) if stats["proxy_count"] else None for m in MODES]
    stats.update(duration=rows[-1]["t_us"]/1e6,frames=len(rows),valid=len(valid),
                 flow_p95_us=p95([r["flow_us"] for r in rows[1:]]),zoom=ZOOM)
    for m in MODES:
        errors=[abs(r[m+"_res"]) for r in valid]
        pans=[abs(r[m+"_pan"]) for r in valid]
        stats[m]=dict(rms=math.sqrt(sum(e**2 for e in errors)/len(errors)),
                      p95=p95(errors),pan_p95=p95(pans),
                      near=sum(abs(r[m+"_x"])>=.90*1280*.46*(1-1/ZOOM) for r in rows),
                      limit=sum(abs(r[m+"_x"])>=1280*.46*(1-1/ZOOM)-1e-4 for r in rows),
                      update_us=None if m=="raw" else p95([r[m+"_us"] for r in rows[1:]]))
    return stats

def analyze(path):
    model=Model.load()
    if not model:
        raise SystemExit("需要先在实时窗口按 M 完成水平标定。")
    rows,stats=trial(path,model)
    stats["bag"]=path.name
    summary(rows,stats)
    print(json.dumps(stats,ensure_ascii=False,allow_nan=False),flush=True)
    dest=ROOT/"evidence"/("eis-"+path.name)
    dest.mkdir(exist_ok=True)
    with (dest/"frames.csv").open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    (dest/"summary.json").write_text(json.dumps(stats,indent=2,allow_nan=False)+"\n")
    return dest,stats,rows

def report(results,out):
    data=[dict(s=s,points=[[round(r["t_us"]/1e6,5),
          *[round(r[m+"_res"],5) if r[m+"_res"] is not None else None for m in MODES],
          round(r["vision_x"],4),round(r["fusion_x"],4),round(r["baseline_x"],4),r["used"],r["imu_paired"],r["method"],round(r["imu_weight"],4),round(r["fast"],3)] for r in rows])
          for _,s,rows in results]
    payload=json.dumps(data,allow_nan=False,separators=(",",":")).replace("<","\\u003c")
    page=(ROOT/"src"/"eis.html").read_text().replace("__DATA__",payload)
    out.write_text(page)
    print(out)

def regress(results):
    """Safety rails for the two fixed reference clips, not product specs."""
    dynamic,still=(s for _,s,_ in results)
    a,b=dynamic["fusion"],dynamic["baseline"]
    checks={
        "motion coverage":dynamic["valid"]>=.55*dynamic["frames"] and dynamic["gyro_peak"]>=30,
        "static coverage":still["valid"]>=.90*still["frames"] and still["gyro_peak"]<2,
        "RMS":a["rms"]<=b["rms"],
        "P95":a["p95"]<=b["p95"],
        "pan rate":.90*dynamic["raw"]["pan_p95"]<=a["pan_p95"]<=1.10*dynamic["raw"]["pan_p95"],
        "near edge":a["near"]<b["near"],
        "IMU coverage":dynamic["assisted"]>=max(1,.90*dynamic["baseline_used"]),
        "preview wait":dynamic["fusion_wait_ms"]<dynamic["baseline_wait_ms"],
        "rest":still["fusion"]["rms"]<=max(.05,still["baseline"]["rms"]) and still["assisted"]==0,
    }
    for name,ok in checks.items():
        print("PASS" if ok else "FAIL",name)
    if not all(checks.values()):
        raise SystemExit("回归检查未通过，请查看上方指标。")

if __name__=="__main__":
    regression=sys.argv[1:]==["--regress"]
    if regression:
        sys.argv[1:]=["bags/pair-6be8c8a10e80","bags/pair-5976b6d8f285"]
    if len(sys.argv)>3:
        raise SystemExit("用法 bash run.sh eis-report [包目录] [另一个对照包目录]")
    results=[analyze(choose(a)) for a in (sys.argv[1:] or [None])]
    report(results,results[0][0]/"report.html")
    if regression:
        regress(results)
