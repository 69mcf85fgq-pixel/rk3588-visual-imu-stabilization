"""Compare two completed eis-compare evaluations on paired frames only."""
from pathlib import Path
from math import sqrt,ceil
import json,sys

def measure(rows, key):
    values=sorted(abs(r[key]) for r in rows)
    return dict(rms=sqrt(sum(x*x for x in values)/len(values)),p95=values[ceil(.95*len(values))-1])

def compare(before,after):
    def results(root):
        return {c["bag"]:c["details"] for c in json.loads((root/"metrics.json").read_text()) if "details" in c}
    a,b=results(before),results(after)
    pairs=[]
    for bag in sorted(a.keys() & b.keys()):
        x,y=a[bag],b[bag]
        if any(x[k]!=y[k] for k in ("model","zoom","frames","fusion_wait_ms")):
            raise ValueError(bag+" 标定、裁切、帧数或等待时间不同")
        if x.get("stress_mode")!=y.get("stress_mode"):
            raise ValueError(bag+" 模拟输入不同")
        old,new=[json.loads((folder/(bag+".json")).read_text()) for folder in (before,after)]
        if len(old)!=len(new) or len(new)!=y["frames"] or any(u["t_us"]!=v["t_us"] for u,v in zip(old,new)):
            raise ValueError(bag+" 时间戳不同")
        data=[]
        for u,v in zip(old,new):
            row={k:v[k] for k in ("t_us","fusion_x","fusion_y","used")}
            row.update(inertial=v.get("inertial",False),points=v.get("points"))
            row.update(vision_x=u["fusion_x"],vision_y=u["fusion_y"])
            residuals=(v["raw_res"],u["fusion_res"],v["fusion_res"])
            if None in residuals:
                residuals=(None,)*3
            elif abs(u["raw_res"]-v["raw_res"])>1e-4:
                raise ValueError(bag+" 原始轨迹不同")
            row.update(zip(("raw_res","vision_res","fusion_res"),residuals))
            data.append(row)
        valid=[r for r in data if r["raw_res"] is not None]
        if len(valid)<20 and not y.get("stress_mode"): continue
        stats=dict(zoom=y["zoom"],frames=len(data),valid=len(valid),fusion_wait_ms=y["fusion_wait_ms"],
                   vision_wait_ms=x["fusion_wait_ms"])
        if y.get("stress_mode"):
            stats["stress_mode"]=y["stress_mode"]
            stats["bridged"]=sum(r["inertial"] for r in data)
            stats["bridge_valid"]=sum(r["inertial"] for r in valid)
        if len(valid)<20:
            pairs.append((dict(bag=bag,details=stats,gain_pct=None),data))
            continue
        for k in ("raw","vision","fusion"):
            stats[k]=measure(valid,k+"_res")
        old_rms=stats["vision"]["rms"]
        gain=100*(1-stats["fusion"]["rms"]/old_rms) if old_rms>=.5 else None
        case=dict(bag=bag,details=stats,gain_pct=gain)
        pairs.append((case,data))
    return pairs

def report(before,after,out):
    pairs=compare(before,after)
    if not pairs:raise SystemExit("没有可对比的共同片段")
    lines=["# 水平防抖改版前后对照","","两列均开启 IMU 辅助，按照共同时间戳和共同有效窗口计算。水平残差单位为原图像素，越小越稳。只对有效覆盖至少一半且旧版 RMS ≥ 0.5 px 的片段报告百分比。",
           "",f"旧结果 {before.name}，新结果 {after.name}。帧数和等待预算按录包核对，未测量显示器端到端延迟。",
           "","| 录包 | 共同有效帧 | 等待 ms | 原画 RMS | 旧版 RMS | 新版 RMS | 旧版 P95 | 新版 P95 | RMS 降幅 |",
           "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for c,_ in pairs:
        s=c["details"]
        label="覆盖不足" if s["valid"]*2<s["frames"] else "低残差" if c["gain_pct"] is None else f"{c['gain_pct']:+.2f}%"
        if s["valid"]<20:
            lines.append(f"| {c['bag']} | {s['valid']}/{s['frames']} | {s['fusion_wait_ms']:.0f} | — | — | — | — | — | 不足 |")
            continue
        a,b=s["vision"],s["fusion"]
        lines.append(f"| {c['bag']} | {s['valid']}/{s['frames']} | {s['fusion_wait_ms']:.0f} | {s['raw']['rms']:.3f} | {a['rms']:.3f} | {b['rms']:.3f} | {a['p95']:.3f} | {b['p95']:.3f} | {label} |")
    other=sorted({c["bag"] for p in (before,after) for c in json.loads((p/"metrics.json").read_text())}-{c["bag"] for c,_ in pairs})
    if other:lines.extend(["","未纳入比较（缺少结果或共同窗口不足） "+"、".join(other)])
    out.write_text("\n".join(lines)+"\n")
    print(out.read_text())

if __name__=="__main__":
    if len(sys.argv)!=4:raise SystemExit("python3 src/revision.py 旧结果目录 新结果目录 输出.md")
    report(*map(Path,sys.argv[1:]))
