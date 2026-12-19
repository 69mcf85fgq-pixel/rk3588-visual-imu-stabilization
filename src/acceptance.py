"""Optional on-board measurements. One monotonic clock, no per-frame disk IO."""
from collections import deque
from pathlib import Path
import hashlib, json, math, statistics, tempfile, time

ROOT=Path(__file__).resolve().parents[1]
LIMITS=dict(min_valid=.55,min_scored_bridge=20,min_peak_dps=30,min_draw_fps=25,
            max_age_p95_ms=120,min_pair_fraction=.99)

def snapshot():
    names=['src/'+n for n in ('fusion.py','stabilizer.py','flow.hpp','frame_luma.hpp',
           'robot.py','head.cpp','live.py','eis_report.py','weak_test.py','bench_flow.cpp','frame_clock.cpp',
           'acceptance.py','capture_quality.py','motion_check.py','ros_pair.py')]
    names+=['run.sh','evidence/pan-calibration.json','build/frame-clock','build/head.so']
    return {n:hashlib.sha256((ROOT/n).read_bytes()).hexdigest() for n in names}

def dist(values):
    v=sorted(values)
    if not v:return None
    return dict(p50=round(statistics.median(v),3),p95=round(v[math.ceil(.95*len(v))-1],3),max=round(v[-1],3))

def summarize(events,samples,a,b):
    frames={t:(seq,r) for t,seq,r in events['rx'] if a<=t<b}
    picked={t:(begin,end,paired,bridge) for t,begin,end,paired,bridge in events['gui'] if t in frames}
    drawn={t:x for t,x in events['draw'] if t in picked}
    keys=sorted(drawn)
    decoded=dict(events.get('decode',[]))
    seqs=[v[0] for v in frames.values()]
    d=(b-a)/1e6
    times=[drawn[t] for t in keys]
    result=dict(seconds=d,accepted=len(frames),selected=len(picked),rendered=len(keys),
        seq_gaps=sum(max(0,q-p-1) for p,q in zip(seqs,seqs[1:])),
        paired=sum(p[2] for p in picked.values()),bridge_selected=sum(p[3] for p in picked.values()),
        capture_fps=round(len(frames)/d,3),draw_fps=round(len(keys)/d,3),
        draw_gap_ms=dist([(y-x)/1000 for x,y in zip(times,times[1:])]))
    result['reader_decode_ms']=dist([(decoded[t]-frames[t][1])/1000 for t in keys if t in decoded])
    for name,f in [
        ('dq_to_rx',lambda t:frames[t][1]-t),
        ('rx_to_update',lambda t:picked[t][0]-frames[t][1]),
        ('update',lambda t:picked[t][1]-picked[t][0]),
        ('updated_to_paint',lambda t:drawn[t]-picked[t][1]),
        ('dq_to_paint',lambda t:drawn[t]-t)]:
        result[name+'_ms']=dist([f(t)/1000 for t in keys])
    s=[x for x in samples if a<=x[0]<b]
    if len(s)>1:
        if all(x[1] is not None for x in s):
            result['cpu_cores']=round((s[-1][1]-s[0][1])/(s[-1][0]-s[0][0]),3)
        if all(x[2] is not None for x in s):
            result['peak_anon_MiB']=round(max(x[2] for x in s)/2**20,2)
        result['ros_drops_between_samples']=s[-1][3]-s[0][3]
    return result

class Probe:
    def __init__(self):
        self.out=Path(tempfile.mkdtemp(prefix='accept-',dir=ROOT/'evidence'))
        self.events={k:deque(maxlen=3600) for k in ('rx','gui','draw','decode')}
        self.samples=deque(maxlen=260)
        self.source=snapshot()
        self.write('freeze',dict(source=self.source,limits=LIMITS,
            existing=sorted(p.name for p in (ROOT/'bags').glob('pair-*'))))
        self.group=None
        try:
            c=Path('/sys/fs/cgroup')/Path('/proc/self/cgroup').read_text().strip().split('::')[-1].lstrip('/')
            if c.name.startswith('k8c-eis-') and c.suffix=='.service':self.group=c
        except OSError:pass
        print('独立验收',self.out,flush=True)

    def write(self,key,data):
        p=self.out/(key+'.json')
        tmp=p.with_suffix('.tmp')
        tmp.write_text(json.dumps(data,ensure_ascii=False,allow_nan=False,indent=2))
        tmp.replace(p)

    def sample(self,t,drops):
        if self.samples and t-self.samples[-1][0]<450000:return
        cpu=anon=None
        if self.group:
            try:
                def read(name,key):
                    return int(dict(line.split() for line in (self.group/name).read_text().splitlines())[key])
                cpu=read('cpu.stat','usage_usec')
                pids=(self.group/'cgroup.procs').read_text().split()
                rss=[]
                for pid in pids:
                    try:
                        rss.extend(int(line.split()[1]) for line in Path('/proc',pid,'status').read_text().splitlines()
                                   if line.startswith('RssAnon:'))
                    except OSError:pass
                if rss:anon=sum(rss)*1024
            except (OSError,KeyError,ValueError):cpu=anon=None
        self.samples.append((t,cpu,anon,drops))

    def preview(self):
        if not self.samples or self.samples[-1][0]-self.samples[0][0]<6200000:return
        end=self.samples[-1][0]-200000
        result=summarize(self.events,self.samples,end-6000000,end)
        self.write('last-preview',result)
        print('末段计时',result,flush=True)

    def finish(self,start):
        bag=(ROOT/'bags/latest.txt').read_text().strip()
        a=start//1000
        b=a+12000000
        events={k:[r for r in list(v) if a-8000000<=r[0]<b] for k,v in self.events.items()}
        samples=[x for x in self.samples if a-8000000<=x[0]<b]
        report=dict(bag=bag,frozen=self.source==snapshot(),start_us=a,
            recording=summarize(events,samples,a,b))
        if self.samples and self.samples[0][0]<=a-8000000:
            report['preview']=summarize(events,samples,a-8000000,a-2000000)
        self.write(bag+'-timing',dict(events=events,samples=samples))
        self.write(bag,report)
        print('验收计时',bag,report['recording'],flush=True)
