"""Timing and evidence policy for local camera/IMU recordings."""

def usable_clip(frames, errors):
    # Image timestamps in ns. Do not let a second press hide the last full take.
    return len(errors)>=10 and len(frames)>=2 and frames[-1]-frames[0]>=1_500_000_000


def guide(seconds):
    for end,label in [(2,"静止"),(6,"小幅轻晃"),(10,"慢转往返"),(12,"放稳")]:
        if seconds<end:
            return f"{label} {end-int(seconds)} 秒"
    return "正在保存"


def quality(rows):
    # Only label time ranges. The user might move differently from the guide.
    windows=[]
    for r in rows:
        sec=r["t_us"]//2_000_000*2
        if not windows or sec!=windows[-1]["start"]:
            windows.append(dict(start=sec,frames=0,valid=0))
        w=windows[-1]
        w["frames"]+=1
        w["valid"]+=int(r["raw_res"] is not None)
    valid=sum(w["valid"] for w in windows)
    # Also flag holes in an otherwise well-covered recording.
    hole=any(w["frames"]>=10 and not w["valid"] for w in windows)
    return dict(windows=windows,coverage_ok=valid>=.55*len(rows) and not hole,
                resets=sum(r["reset"] for r in rows[1:]),
                slow_frames=sum(r["dt_us"]>=65000 for r in rows[1:]))


def annotate_imu(rows,times,origin,limit):
    # Nearest-time coverage is independent of the controller's causal IMU gate.
    from bisect import bisect_left
    gaps=[[(a-origin)/1e6,(b-origin)/1e6] for a,b in zip(times,times[1:])
          if b-a>90000 and b>=origin and a<=origin+rows[-1]['t_us']]
    count=0
    for r in rows:
        t=origin+r["t_us"]
        i=bisect_left(times,t)
        near=times[max(0,i-1):i+1]
        r["imu_paired"]=int(any(abs(a-t)<=limit for a in near))
        count+=r["imu_paired"]
    return dict(imu_paired=count,imu_gaps=gaps)
