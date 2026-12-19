"""Evaluate all local camera bags with one profile, without overwriting original results."""
from pathlib import Path
import json,sys,tempfile
from eis_report import ROOT,Model,trial,summary
def main():
    profile=Model.load()
    if not profile: raise SystemExit("需要原 G431 相机标定文件")
    dest=Path(tempfile.mkdtemp(prefix="compare-",dir=ROOT/"evidence"))
    print(dest,flush=True)
    lines=["# 同一标定、相同等待预算下的逐段防抖对照","",
           "比较输出画面的水平轨迹残差，数值越小越好。末列以纯视觉为基准，正值为改善。所有录包来自原 G431 通路。",
           "静止或低运动段只看绝对量。标定和调参用过的记录不能当作独立样本。","",
           "| 录包 | 有效帧 / 总帧 | 原画 RMS | 视觉 RMS | 融合 RMS | 视觉 P95 | 融合 P95 | RMS 改善 |",
           "|---|---:|---:|---:|---:|---:|---:|---:|"]
    results=[]
    for p in sorted((ROOT/'bags').glob('pair-*')):
        try:
            rows,s=trial(p,profile,equal_wait=True)
            summary(rows,s)
            assert s['vision_wait_ms']==s['fusion_wait_ms']
            keys=('t_us','vision_x','vision_y','fusion_x','fusion_y','raw_res','vision_res','fusion_res','used','points','assist_state')
            (dest/(p.name+'.json')).write_text(json.dumps([{k:r[k] for k in keys} for r in rows],allow_nan=False))
            r,v,f=s['raw'],s['vision'],s['fusion']
            gain=100*(1-f['rms']/v['rms']) if v['rms']>=.5 else None
            label=f"{gain:+.2f}%" if gain is not None else "低残差"
            v1=[r['rms'],v['rms'],f['rms'],v['p95'],f['p95']]
            line=f"| {p.name} | {s['valid']} / {s['frames']} | "+" | ".join(f"{x:.3f}" for x in v1)+" | "+label+" |"
            if s['valid']<s['frames']*.5:line=line[:-1]+'（覆盖不足） |'
            results.append(dict(bag=p.name,details=s,gain_pct=gain))
        except (OSError,RuntimeError,ValueError,IndexError,SystemExit) as err:
            line=f"| {p.name} | 无法比较 | — | — | — | — | — | {str(err)[:100]} |"
            results.append(dict(bag=p.name,error=str(err)))
        print(line,flush=True)
        lines.append(line)
    (dest/'metrics.json').write_text(json.dumps(results,ensure_ascii=False,indent=2,allow_nan=False))
    (dest/'report.md').write_text("\n".join(lines)+"\n")
    if not any("details" in x for x in results):return 1
    # Board time can jump after power loss. Publish only complete runs.
    marker=dest/"latest.tmp"
    marker.write_text(dest.name+"\n")
    marker.replace(dest.parent/"compare-latest.txt")
if __name__=="__main__":sys.exit(main())
