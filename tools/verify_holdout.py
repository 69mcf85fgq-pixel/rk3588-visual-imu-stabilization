"""Audit the frozen 2026-12-18 run, with Python stdlib only, on K8C or Windows."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RUN = ROOT / "evidence/independent-FfpDuH"
PLAN = "6efb1d91198e454202f0e31338d115060ddaa4fe1b778d9f082b78d510b891ec"
MODES = ("raw", "vision", "baseline", "fusion")
BAG = "pair-cea1d90f1dac"
PHASES = (("still", .25, 1.6), ("shake", 2.2, 5.6),
          ("pan", 6.2, 9.6), ("settle", 10.25, 11.9))


def require(ok, detail):
    if not ok:
        raise ValueError(detail)


def digest(path):
    sha = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1048576), b""):
            sha.update(chunk)
    return sha.hexdigest()


def check(file):
    lines = file.read_text(encoding="utf-8").splitlines()
    require(lines, file)
    for line in lines:
        expected, name = line.split("  ", 1)
        path = (ROOT / name).resolve()
        require(path.is_relative_to(ROOT) and digest(path) == expected, name)


def percentile(values):
    return sorted(values)[math.ceil(.95 * len(values)) - 1]


def metrics(rows):
    good = [r for r in rows if r["raw_res"]]
    result = dict(frames=len(rows), valid=len(good), assisted=sum(int(r["used"]) for r in rows),
                  sufficient=len(good) >= max(20, .55 * len(rows)))
    if not good:
        return result
    for m in MODES:
        errors = [abs(float(r[m+"_res"])) for r in good]
        pans = [abs(float(r[m+"_pan"])) for r in good]
        result[m] = dict(p95=percentile(errors), pan_p95=percentile(pans),
                         rms=math.sqrt(math.fsum(v*v for v in errors)/len(good)))
    return result


def validate(rows, summary):
    require(len(rows) == summary["frames"] and rows and int(rows[0]["t_us"]) == 0, "frame count/origin")
    last = 0
    for i, r in enumerate(rows):
        t = int(r["t_us"])
        require((not i or t > last) and int(r["dt_us"]) == t-last, f"time row {i}")
        last = t
        fields = [r[m+k] for m in MODES for k in ("_res", "_pan")]
        require(all(v == "" for v in fields) or all(v and math.isfinite(float(v)) for v in fields),
                f"mask or numeric error at row {i}")
        require(r["imu_paired"] in ("0", "1") and r["used"] in ("0", "1"), f"flag {i}")
    total = metrics(rows)
    paired = sum(int(r["imu_paired"]) for r in rows)
    require(paired == summary["imu_paired"] and paired >= .80*len(rows), "pairing")
    require(last >= 10000000 and last/1e6 == summary["duration"], "duration")
    require(total["sufficient"] and summary["coverage_ok"] and total["valid"] == summary["valid"], "coverage")
    require(total["assisted"] == summary["assisted"], "IMU use")
    for start in range(0, last+1, 2000000):
        bucket = [r for r in rows if start <= int(r["t_us"]) < start+2000000]
        require(len(bucket) < 10 or any(r["raw_res"] for r in bucket), "empty 2s window")
    for m in MODES:
        for k, v in total[m].items():
            require(math.isclose(v, summary[m][k], rel_tol=1e-10, abs_tol=1e-10), f"{m} {k}")
    return total


def audit(board):
    require(digest(RUN/"plan.sha256") == PLAN, "plan changed")
    for path in (RUN/"plan.sha256", RUN/"manifest.sha256", ROOT/"evidence/motion-igQqPS/frozen.sha256",
                 RUN/"report.sha256"):
        check(path)
    require("bags/"+BAG not in (RUN/"excluded.txt").read_text().splitlines(), "development clip")
    if board:
        check(RUN/"bag.sha256")
        check(RUN/"build.sha256")
    path = ROOT / "evidence" / ("eis-"+BAG)
    summary = json.loads((path/"summary.json").read_bytes())
    require(summary["bag"] == BAG and summary["model"] == json.loads(
        (ROOT/"evidence/pan-calibration.json").read_bytes()), "identity or calibration")
    with (path/"frames.csv").open(newline="") as f:
        rows = list(csv.DictReader(f))
    total = validate(rows, summary)
    phases = {key: metrics([r for r in rows if a*1e6 <= int(r["t_us"]) < b*1e6])
              for key, a, b in PHASES}
    return dict(bag=BAG, checked_board_files=board, full=total, planned_intervals=phases)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--board", action="store_true", help="also check local MCAP, metadata and binary hashes")
    print(json.dumps(audit(p.parse_args().board), indent=2, allow_nan=False))
