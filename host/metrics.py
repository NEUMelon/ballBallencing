"""Recalculate the bench metrics from one exported trajectory (nominal mm)."""
import csv
import json
import sys
from pathlib import Path

import numpy as np


def summarize(rows):
    t = np.array([float(row["time_s"]) for row in rows])
    def xy(prefix):
        return np.array([[float(row[k]) if row[k] not in ("", None) else np.nan
                          for k in (prefix + "_x_mm", prefix + "_y_mm")] for row in rows])
    ball, target = xy("ball"), xy("target")
    distance = np.linalg.norm(ball - target, axis=1)
    speed = np.full(len(t), np.nan)
    for i, stamp in enumerate(t):
        lo, hi = np.searchsorted(t, stamp - .12), np.searchsorted(t, stamp + .12, side="right")
        times, positions = t[lo:hi], ball[lo:hi]
        if len(times) >= 3 and np.ptp(times) >= .1 and np.isfinite(positions).all():
            centered = times - times.mean()
            speed[i] = np.linalg.norm(centered @ positions / (centered @ centered))

    def longest(mask):
        starts = np.flatnonzero(mask & ~np.r_[False, mask[:-1]])
        ends = np.flatnonzero(mask & ~np.r_[mask[1:], False])
        return round(float(max(t[ends] - t[starts], default=0)), 2)

    tail = t >= t[-1] - 5
    def median(values):
        good = values[tail & np.isfinite(values)]
        return round(float(np.median(good)), 2) if len(good) else None

    near = distance <= 5
    fixed = bool(np.allclose(target, target[0], rtol=0, atol=1e-4))
    return dict(duration_s=round(float(t[-1] - t[0]), 3), rows=len(t),
                seen=int(np.isfinite(distance).sum()), fixed_target=fixed,
                last5_distance_mm=median(distance), last5_speed_mm_s=median(speed),
                longest_near_s=longest(near) if fixed else None,
                longest_near_slow_s=longest(near & (speed <= 5)) if fixed else None)


if __name__ == "__main__":
    for name in sys.argv[1:]:
        with Path(name).open(encoding="utf-8-sig", newline="") as stream:
            print(name, json.dumps(summarize(list(csv.DictReader(stream))), ensure_ascii=False))
