"""Score one independently captured bag. Run after closing the GTK preview."""
import sys, json, math, statistics
from pathlib import Path
from acceptance import ROOT

def read(p):
    return json.loads(p.read_text())

def judge(record, replay):
    folder=record.parent
    rules=read(folder/'freeze.json')
    live=read(record)
    name=live['bag']
    limits=rules['limits']
    if not live['frozen'] or name in rules['existing']:
        raise ValueError("录制期间代码变化或使用了已有录包")
    import hashlib
    for n in ('src/fusion.py','src/stabilizer.py','src/flow.hpp','src/bench_flow.cpp',
              'src/frame_luma.hpp','src/eis_report.py','src/weak_test.py','evidence/pan-calibration.json'):
        if hashlib.sha256((ROOT/n).read_bytes()).hexdigest()!=rules['source'][n]:
            raise ValueError("评估输入与冻结版本不一致 "+n)
    stats=read(replay/'stats.json')
    if stats.get('stress_mode')!='normal' or stats.get('error'):
        raise ValueError("仅接受原片且需有足够有效窗口")
    x,y=[read(replay/k/(name+'.json')) for k in ('previous','current')]
    if len(x)!=len(y) or len(x)!=stats['frames'] or any(a['t_us']!=b['t_us'] for a,b in zip(x,y)):
        raise ValueError("回放帧或时间戳不一致")
    rows=[(a,b) for a,b in zip(x,y) if a['fusion_res'] is not None and b['fusion_res'] is not None]
    def segment(part):
        scores=[math.sqrt(statistics.mean(r[i]['fusion_res']**2 for r in part)) if part else None for i in (0,1)]
        return dict(n=len(part),before=scores[0],after=scores[1],
            reduction_pct=round(100*(1-scores[1]/scores[0]),2) if scores[0] else None)
    overall=segment(rows)
    handoff=segment([r for r in rows if r[1]['inertial']])
    if len(rows)!=stats['valid'] or handoff['n']!=stats['bridge_valid']:
        raise ValueError("有效窗口计数不一致")
    r=live['recording']
    enough=(stats['coverage_ok'] and stats['valid']>=limits['min_valid']*stats['frames']
        and stats['gyro_peak']>=limits['min_peak_dps'] and stats['duration']>=11.5
        and stats['imu_paired']>=limits['min_pair_fraction']*stats['frames'])
    net=stats['fusion']['rms']<=stats['baseline']['rms'] and stats['fusion']['p95']<=stats['baseline']['p95']
    smooth=r['draw_fps']>=limits['min_draw_fps'] and bool(r['dq_to_paint_ms']) and r['dq_to_paint_ms']['p95']<=limits['max_age_p95_ms']
    return dict(bag=name,scene_ok=net if enough else None,
        bridge_ok=handoff['after']<=handoff['before'] if enough and handoff['n']>=limits['min_scored_bridge'] else None,
        realtime_ok=smooth if r['seconds']==12 and stats['duration']>=11.5 else None,
        overall=overall,handoff=handoff,by_two_seconds=[segment([r for r in rows if t<=r[1]['t_us']/1e6<t+2]) for t in range(0,12,2)])

if __name__=='__main__':
    if len(sys.argv)!=3:raise SystemExit("python3 -B src/verdict.py <accept目录中的pair-*.json> <weak目录中的normal>")
    print(json.dumps(judge(Path(sys.argv[1]),Path(sys.argv[2])),indent=2,allow_nan=False))
