"""Deterministic IMU loss with identical captured image motion and no hardware I/O."""
from bisect import bisect_right
import csv
import json
from pathlib import Path
import sys
from eis_report import gyro_data, p95
from pair_bag import ROOT, choose, entries, stamp, deserialize_message, IMAGE, TOPICS
from stabilizer import Stabilizer, preview_wait
from fusion import AlignedAssist, Model


def replay(rows,gyro,origin,model):
    times=[x[0] for x in gyro]
    helper=AlignedAssist()
    wait=preview_wait(model)
    def frame(row):
        return (int(row["dt_us"]),int(row["points"]),float(row["input_dx"] or 0)/8,
                float(row["input_dy"] or 0)/8)
    f=Stabilizer()
    trace=[]
    for i,r in enumerate(rows):
        t=origin+int(r["t_us"])
        dt,n,dx,dy=frame(r)
        if int(r["reset"]):
            f=Stabilizer()
            f.previous_us=dt
        j=bisect_right(times,t+wait)
        g=gyro[max(0,j-12):j]
        cut=max((b[0] for a,b in zip(g,g[1:]) if b[0]-a[0]>90000),default=0)
        dx,used=helper.horizontal(model,t,0 if int(r["reset"]) else dt,dx,n,g,cut,t+wait)
        nxt=None
        if i+1<len(rows) and not int(rows[i+1]["reset"]):
            if int(rows[i+1]["dt_us"])+5000<=wait:
                nxt=frame(rows[i+1])
        x,_=f.update(dt,n,dx,dy,nxt,inertial=helper.state=="inertial")
        # Recovery is the ramp state, independent of which sensor is usable.
        phase=("blend" if helper.ramp<3 else "fusion") if used else helper.state
        trace.append((t-origin,x*8,used,helper.weight,phase))
    return trace


def run(path,start_ms=3000):
    dest=ROOT/"evidence"/("eis-"+path.name)
    if not (dest/"frames.csv").is_file():
        raise SystemExit("请先运行 bash run.sh eis-report 指定包目录")
    with (dest/"frames.csv").open(newline="") as fp:
        rows=list(csv.DictReader(fp))
    if not rows or "input_dy" not in rows[0] or int(rows[-1]["t_us"])<8500000:
        raise SystemExit("需要当前版本重新评分、至少 8.5 秒的运动片段")
    if start_ms<700 or start_ms*1000+4800000>int(rows[-1]["t_us"]):
        raise SystemExit("注入点之前需有 700 ms，之后需有 4800 ms")
    g=gyro_data(path)
    origin=next(stamp(deserialize_message(data,TOPICS[key]))//1000
                for key,data,_ in entries(path) if key==IMAGE)
    model=Model.load()
    if not model or not g:
        raise SystemExit("无标定或姿态数据")
    ref=replay(rows,g,origin,model)
    if any(abs(x-float(row["fusion_x"]))>1e-5 or used!=int(row["used"])
           for (_,x,used,_,_),row in zip(ref,rows)):
        raise SystemExit("正常重放不一致，请重新评分并确认标定与录包")
    results=[]
    for length_ms in (150,650,3000):
        start=start_ms*1000
        end=start+length_ms*1000
        keep=[r for r in g if not start<=r[0]-origin<end]
        dropped=len(g)-len(keep)
        alt=replay(rows,keep,origin,model)
        before=sum(u for t,_,u,_,_ in alt if start-700000<t<start-100000)
        inside=[r for r in alt if start<=r[0]<end]
        active=[i for i,r in enumerate(alt) if end<=r[0]<end+1800000 and r[2]]
        first=active[0] if active else None
        leak=sum(r[2] for r in inside)
        # Compare each compensation step with the same step without injection.
        changes=[abs((alt[i][1]-alt[i-1][1])-(ref[i][1]-ref[i-1][1]))
                 for i in range(1,len(alt)) if start-100000<alt[i][0]<end+1000000]
        ramp=[alt[i][4] for i in active[:3]]
        ok=bool(before and dropped and inside and changes and not leak and
                ramp==["blend","blend","fusion"])
        result=dict(start_ms=start_ms,assisted_before=before,drop_ms=length_ms,removed=dropped,frames=len(inside),imu_inside=leak,
                    first_ms=round((alt[first][0]-end)/1000,2) if first else None,
                    ramp=ramp,step_p95_px=p95(changes),step_peak_px=max(changes,default=None),passed=ok)
        results.append(result)
        print("PASS" if ok else "CHECK",result)
    filename="drop-test.json" if start_ms==3000 else f"drop-test-{start_ms}.json"
    (dest/filename).write_text(json.dumps(results,indent=2)+"\n")
    if not results[0]["assisted_before"]:
        raise SystemExit("注入前没有使用 IMU，无法验证退出融合。可用 --start-ms 指定运动中的注入点")
    if not all(r["passed"] for r in results):
        raise SystemExit("检查运动幅度、原有缺口和渐入时序。未通过不等于 CAN 硬件故障。")


if __name__=="__main__":
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument("bag",nargs="?")
    parser.add_argument("--start-ms",type=int,default=3000)
    args=parser.parse_args()
    run(choose(args.bag),args.start_ms)
