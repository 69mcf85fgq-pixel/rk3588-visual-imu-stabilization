"""Describe one MPU6050 IIO csv. The timestamps are host interrupt times."""
import argparse
import csv
import json
import math
from pathlib import Path
from statistics import mean, median, pstdev

COLUMNS = ['timestamp_ns'] + [f'in_{kind}_{axis}' for kind in ('accel','anglvel') for axis in 'xyz']


def analyze(rows):
    if len(rows) < 2:
        raise ValueError("at least two rows required")
    if any(len(row) != 7 or any(abs(v+0.5)>32767.5 for v in row[1:]) for row in rows):
        raise ValueError("invalid six-axis scan")
    dt = [(b[0]-a[0])/1e6 for a,b in zip(rows,rows[1:])]
    if min(dt) <= 0:
        raise ValueError("non-increasing IRQ timestamp")
    # Same fixed ranges as in the lab driver, ±2 g and ±1000 degrees/s.
    norm = [math.hypot(*row[1:4])/16384 for row in rows]
    axis = list(zip(*rows))[1:]
    result = dict(count=len(rows), duration_s=sum(dt)/1000, rate_hz=1000/mean(dt),
                  median_ms=median(dt), p95_ms=sorted(dt)[math.ceil(.95*len(dt))-1],
                  max_ms=max(dt), over_15ms=sum(t>15 for t in dt), under_5ms=sum(t<5 for t in dt),
                  norm_mean_g=mean(norm),norm_std_g=pstdev(norm),
                  accel_mean_g=[mean(v)/16384 for v in axis[:3]],
                  gyro_mean_dps=[mean(v)/32.8 for v in axis[3:]],
                  gyro_peak_dps=[max(map(abs,v))/32.8 for v in axis[3:]],
                  endpoint_samples=sum(any(x in (-32768,32767) for x in r[1:]) for r in rows))
    return result


def read_csv(file):
    with file.open(newline="") as f:
        reader=csv.reader(f)
        if next(reader, None) != COLUMNS:
            raise ValueError("expected driver CSV")
        return analyze([list(map(int,row)) for row in reader])


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file", type=Path)
    print(json.dumps(read_csv(parser.parse_args().file),indent=2))
