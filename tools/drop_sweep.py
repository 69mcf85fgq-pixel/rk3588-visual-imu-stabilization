"""Diagnostic extension. Run from the project root after sourcing ros-env.sh."""
import csv
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from drop_test import replay, gyro_data, Model, choose, entries, stamp, deserialize_message, IMAGE, TOPICS, ROOT


def sweep(path):
    with (ROOT / "evidence" / ("eis-" + path.name) / "frames.csv").open(newline="") as src:
        rows = list(csv.DictReader(src))
    gyro = gyro_data(path)
    origin = next(stamp(deserialize_message(data, TOPICS[key])) // 1000
                  for key, data, _ in entries(path) if key == IMAGE)
    model = Model.load()
    if not model or not gyro or not rows:
        raise ValueError("missing calibration, gyro, or score")
    base = replay(rows, gyro, origin, model)
    for (_, x, used, _, _), row in zip(base, rows, strict=True):
        if not abs(x - float(row["fusion_x"])) <= 1e-5 or used != int(row["used"]):
            raise ValueError("unmodified replay diverged")
    results = []
    # Preserve the original test's guards. Report every half-second slot where
    # all three durations fit with the full 1.8 s observation horizon.
    for start in range(1000000, base[-1][0] - 4800000 + 1, 500000):
        for length in (150, 650, 3000):
            end = start + length * 1000
            keep = [r for r in gyro if not start <= r[0] - origin < end]
            trace = replay(rows, keep, origin, model)
            before = sum(u for t, _, u, _, _ in trace if start-700000 < t < start-100000)
            inside = [u for t, _, u, _, _ in trace if start <= t < end]
            recovered = [r for r in trace if end <= r[0] < end+1800000 and r[2]]
            ramp = [r[4] for r in recovered[:3]]
            if sum(inside):
                verdict = "LEAK"
            elif not inside or len(keep) == len(gyro):
                verdict = "NO_DATA"
            elif not before:
                verdict = "NO_PRIOR_ASSIST"
            elif ramp != ["blend", "blend", "fusion"]:
                verdict = "CHECK_RESUME"
            else:
                verdict = "PASS"
            results.append(dict(start_ms=start//1000, drop_ms=length, before=before,
                                removed=len(gyro)-len(keep), frames=len(inside),
                                imu_inside=sum(inside), ramp=ramp, verdict=verdict,
                                first_ms=round((recovered[0][0]-end)/1000, 2) if recovered else None))
    if not results:
        raise ValueError("not enough time for the full sweep")
    print(json.dumps(dict(bag=path.name, cases=results), indent=2, allow_nan=False))
    for length in (150, 650, 3000):
        cases = [r for r in results if r["drop_ms"] == length]
        if not any(r["verdict"] == "PASS" for r in cases) or any(
                r["verdict"] not in ("PASS", "NO_PRIOR_ASSIST") for r in cases):
            return 1
    return 0


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("usage: python3 -B tools/drop_sweep.py bags/pair-...")
    sys.exit(sweep(choose(sys.argv[1])))
