#!/usr/bin/env python3
"""Check an odometry / joint state trace offline, using only the standard library."""
import argparse
import csv
import math
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path, nargs="?",
                        default=Path(__file__).resolve().parents[1] / "demo/telemetry.csv")
    args = parser.parse_args()
    with args.trace.open(newline="") as src:
        rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(src)]
    if len(rows) < 10 or not all(math.isfinite(x) for r in rows for x in r.values()):
        raise SystemExit("FAIL: incomplete or non-finite data")
    axes = [f"j{i}" for i in range(1, 7)]
    travel = simultaneous = duration = yaw = 0.0
    moved = set()
    for a, b in zip(rows, rows[1:]):
        dt = b["sim_s"] - a["sim_s"]
        if dt <= 0:
            raise SystemExit("FAIL: simulation time is not increasing")
        step = math.hypot(b["x_m"] - a["x_m"], b["y_m"] - a["y_m"])
        travel += step
        yaw += math.remainder(b["yaw_deg"] - a["yaw_deg"], 360)
        changing = {k for k in axes if abs(b[k] - a[k]) / dt > .04}
        if dt <= .2 and step / dt > .02 and changing:
            simultaneous += step
            duration += dt
            moved |= changing
    ranges = [max(r[k] for r in rows) - min(r[k] for r in rows) for k in axes]
    tilt = max(abs(r["tilt_deg"]) for r in rows)
    print(f"{len(rows)} samples. Travel {travel:.3f} m. Yaw change {yaw:.2f} deg.")
    print(f"Concurrent motion {duration:.2f} s, {simultaneous:.3f} m. Peak tilt {tilt:.3f} deg.")
    print("Axis excursions (rad):", " ".join(f"{k}={v:.3f}" for k, v in zip(axes, ranges)))
    if (simultaneous <= .10 or moved != set(axes) or min(ranges) <= .06
            or tilt > 15 or abs(rows[-1]["speed_mps"]) > .01
            or any(abs(rows[-1][k]) > .02 for k in axes)):
        raise SystemExit("FAIL: check concurrent motion, tilt, stop and home position")
    print("PASS: all six axes moved during travel. Rover stopped and arm returned home.")


if __name__ == "__main__":
    main()
