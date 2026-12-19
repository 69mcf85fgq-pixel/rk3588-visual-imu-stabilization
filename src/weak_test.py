"""Score estimator robustness without losing the reference when texture disappears."""
import argparse
import json
import tempfile
from pathlib import Path
from stabilizer import ZOOM
from eis_report import ROOT,Model,trial,summary,choose

def run(path,mode,model,dest):
    rows,s=trial(path,model,stress=mode)
    s["stress_mode"]=mode
    s["lost"]=sum(not r["reset"] and r["points"]<8 for r in rows)
    s["weak"]=sum(8<=r["points"]<16 for r in rows)
    print(mode, "lost",s["lost"],"weak",s["weak"],"inertial",s["bridged"],flush=True)
    try:
        summary(rows,s)
    except ValueError as e:
        if not all("raw_res" in r for r in rows): raise
        s.update(error=str(e),frames=len(rows),zoom=ZOOM,
                 valid=sum(r["raw_res"] is not None for r in rows))
    s["bridge_valid"]=sum(r["assist_state"]=="inertial" and r["raw_res"] is not None for r in rows)
    s["bridge_peak_px"]=max((abs(r["fusion_x"]) for r in rows if r["assist_state"]=="inertial"),default=0.)
    out=dest/mode
    out.mkdir()
    (out/"stats.json").write_text(json.dumps(s,indent=2,ensure_ascii=False,allow_nan=False))
    # Keep only paired trajectories. No additional images or video.
    for version,key in (("previous","baseline"),("current","fusion")):
        folder=out/version
        folder.mkdir()
        stats={k:s[k] for k in ("model","zoom","frames","valid","fusion_wait_ms","vision_wait_ms","stress_mode")}
        if "error" not in s:
            stats.update(raw=s["raw"],vision=s["vision"],fusion=s[key])
        case=dict(bag=path.name,details=stats)
        (folder/"metrics.json").write_text(json.dumps([case],allow_nan=False))
        trace=[]
        for r in rows:
            item={k:r[k] for k in ("t_us","raw_res","vision_res","vision_x","vision_y","points")}
            for suffix in ("x","y","res"):
                item["fusion_"+suffix]=r[key+"_"+suffix]
            item["used"]=r["used"] if key=="fusion" else r["old_used"]
            item["inertial"]=key=="fusion" and r["assist_state"]=="inertial"
            trace.append(item)
        (folder/(path.name+".json")).write_text(json.dumps(trace,allow_nan=False))
    print("接管时可评分",s["bridge_valid"],"/",s["bridged"],"最大水平偏移 px",round(s["bridge_peak_px"],2))
    if 'error' in s:
        print(s["error"])
        return s
    print(mode,s["valid"],s["frames"],"RMS / P95",*[f"{k} {s[k]['rms']:.3f}/{s[k]['p95']:.3f}" for k in ("raw","baseline","fusion","vision")],flush=True)
    return s

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("bag",nargs="?")
    parser.add_argument("--mode",choices=["normal","weak","blur","sparse","burst","all","hard"],default="all")
    args=parser.parse_args()
    model=Model.load()
    if not model:raise SystemExit("需要水平标定")
    p=choose(args.bag)
    out=Path(tempfile.mkdtemp(prefix="weak-",dir=ROOT/"evidence"))
    print(out,p.name,flush=True)
    lines=["# 水平防抖抗干扰对照", "", f"录包 {p.name}。新旧均启用同一标定。仅处理运动估计输入，评分使用同一时刻的原始图像经各自补偿后独立跟踪。模拟退化不能证明真实场景效果。", "",
           "弱纹理模拟为 160×90 图像高斯平滑后保留 16% 对比度，模糊模拟为 9 像素水平盒式滤波。极低对比度保留 8% 对比度并加重平滑，间歇水平模糊核宽在 1 至 23 像素之间周期变化。水平残差单位为原图像素，越低越好。视觉失效不含时间断点。","","| 输入 | 失效帧 | 惯性接管 | 可评分接管帧 | 有效窗口 / 总帧 | 旧 RMS | 新 RMS | 旧 P95 | 新 P95 |",
           "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for m in (["normal","weak","blur","sparse","burst"] if args.mode=="all" else ["sparse","burst"] if args.mode=="hard" else [args.mode]):
        s=run(p,m,model,out)
        label={"normal":"原始","weak":"低纹理模拟","blur":"模糊模拟","sparse":"极低对比度","burst":"间歇水平模糊"}[m]
        line=f"| {label} | {s['lost']} | {s['bridged']} | {s['bridge_valid']} | "
        if "error" in s:
            lines.append(line+"不足 | — | — | — | — |")
        else:
            a,b=s["baseline"],s["fusion"]
            lines.append(line+f"{s['valid']} / {s['frames']} | {a['rms']:.3f} | {b['rms']:.3f} | {a['p95']:.3f} | {b['p95']:.3f} |")
        (out/"report.md").write_text("\n".join(lines)+"\n")
if __name__=="__main__":main()
