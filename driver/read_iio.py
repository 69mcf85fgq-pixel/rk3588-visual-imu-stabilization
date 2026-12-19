"""K8C MPU6050 IIO reader. Validate sysfs layout before reading /dev/iio:deviceN."""
import argparse
import csv
import errno
import math
import os
from pathlib import Path
import select
import struct
import time

NAMES = [f"in_{kind}_{axis}" for kind in ("accel", "anglvel") for axis in "xyz"]
SCAN = struct.Struct(">6h4x")
TS = struct.Struct("<q")
STRIDE = SCAN.size + TS.size


def unpack(buf):
    if len(buf) % STRIDE:
        raise ValueError("short IIO scan")
    for off in range(0, len(buf), STRIDE):
        yield (TS.unpack_from(buf, off + SCAN.size)[0], *SCAN.unpack_from(buf, off))


def metrics(rows, scales):
    gaps = [(b[0]-a[0])/1e6 for a, b in zip(rows, rows[1:])]
    if not gaps or min(gaps) <= 0:
        raise ValueError("not enough monotonic timestamps")
    norms = [math.hypot(*r[1:4])*scales[0] for r in rows]
    print("n=%d rate=%.2f Hz max_gap=%.3f ms gaps_over_15ms=%d mean_accel=%.3f m/s^2" %
          (len(rows), 1000*len(gaps)/sum(gaps), max(gaps),
           sum(dt > 15 for dt in gaps), sum(norms)/len(norms)))
    print("last accel (m/s^2), gyro (rad/s)", [round(v*scales[i//3], 5)
                                               for i, v in enumerate(rows[-1][1:])])


def capture(dev, count):
    enable = dev/"buffer/enable"
    scan = dev/"scan_elements"
    if enable.read_text().strip() != "0":
        raise RuntimeError("buffer in use")
    names = NAMES + ["in_timestamp"]
    for i, name in enumerate(names):
        typ = "be:s16/16>>0" if i < 6 else "le:s64/64>>0"
        if int((scan/(name+"_index")).read_text()) != i or (scan/(name+"_type")).read_text().strip() != typ:
            raise ValueError("unexpected scan layout: "+name)
    settings = [dev/"buffer/length"] + [scan/(n+"_en") for n in names]
    old = [p.read_text().strip() for p in settings]
    fd = os.open("/dev/"+dev.name, os.O_NONBLOCK|os.O_RDONLY)
    active = False
    try:
        for p, value in zip(settings, ["256"] + ["1"]*7):
            p.write_text(value)
        enable.write_text("1")
        active = True
        try:
            (dev/"in_accel_x_raw").read_text()
        except OSError as exc:
            if exc.errno != errno.EBUSY:
                raise
        else:
            raise RuntimeError("direct-mode exclusion failed")
        rows = []
        limit = time.monotonic()+3+count/75
        while len(rows) < count:
            if time.monotonic() >= limit or not select.select([fd], [], [], 1.0)[0]:
                raise TimeoutError(f"got {len(rows)} scans, check INT and /proc/interrupts")
            batch = os.read(fd, STRIDE * min(64, count-len(rows)))
            if not batch:
                raise EOFError("IIO read ended")
            rows.extend(unpack(batch))
        return rows
    finally:
        os.close(fd)
        if active:
            enable.write_text("0")
        for p, value in zip(settings, old):
            p.write_text(value)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--count", type=int, default=300)
    parser.add_argument("--csv", type=Path)
    args = parser.parse_args()
    if args.self_test:
        values = (-32768, -1, 0, 1, 123, 32767)
        times = (10000000, 20000000)
        data = b"".join(SCAN.pack(*values)+TS.pack(t) for t in times)
        assert list(unpack(data)) == [(t, *values) for t in times]
        try:
            list(unpack(data[:-1]))
        except ValueError:
            pass
        else:
            raise RuntimeError("truncated scan accepted")
        print("PASS synthetic signed axes, padding, timestamp and truncated scan")
        return
    if not 2 <= args.count <= 6000:
        parser.error("count must be 2..6000")
    devices = [p for p in Path("/sys/bus/iio/devices").glob("iio:device*")
               if (p/"name").read_text().strip() in ("k8c_mpu6050", "k8c_mpu6500")]
    if len(devices) != 1:
        raise RuntimeError("expected exactly one bound K8C MPU device")
    dev = devices[0]
    scales = [float((dev/("in_"+kind+"_scale")).read_text()) for kind in ("accel", "anglvel")]
    print(dev.name, (dev/"name").read_text().strip(), "scale", scales, "direct", [int((dev/(n+"_raw")).read_text()) for n in NAMES])
    if not (dev/"scan_elements").is_dir():
        print("direct mode only, no interrupt configured")
        return
    rows = capture(dev, args.count)
    if args.csv:
        with args.csv.open("x", newline="") as fp:
            out = csv.writer(fp)
            out.writerow(["timestamp_ns"]+NAMES)
            out.writerows(rows)
    metrics(rows, scales)


if __name__ == "__main__":
    main()
