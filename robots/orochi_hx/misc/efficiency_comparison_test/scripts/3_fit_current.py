#!/usr/bin/env python3
"""Fit current vs thrust per voltage from motor_test logs -> data/current_fit.json.

motor_test txt columns (no telemetry): PWM fx fy fz f_norm mx my mz currency State
Same procedure as aerial_robot_nerve/motor_test/scripts/analyze_data.py:
  use 'valid' rows, average per PWM step, then fit  I = a*fz^2 + b*fz + c.
Repeated runs at the same voltage are merged.

usage: python3 3_fit_current.py
"""
import glob
import json
import os
import re
from collections import defaultdict

import numpy as np

from common import OROCHI_MOTOR_TEST, DRAGON_MOTOR_TEST, DATA_DIR

DATASETS = {
    # name: (dir, voltage regex, fz sign)
    "orochi_hx": (OROCHI_MOTOR_TEST, r"_(\d\d)(\d)v\.txt$", 1.0),     # AT2814 KV900 / Air40A / 9inch
    "dragon": (DRAGON_MOTOR_TEST, r"_(\d+)p(\d)V_", -1.0),            # T-motor T60A / 12inch duct (dragon vim4)
}


def load_steps(path, sign):
    rows = [l.split() for l in open(path) if l.split() and l.split()[-1] == "valid"]
    d = np.array([[float(x) for x in r[:9]] for r in rows])
    pwm, fz, cur = d[:, 0], sign * d[:, 3], d[:, 8]
    steps = np.unique(pwm)
    return (np.array([fz[pwm == p].mean() for p in steps]),
            np.array([cur[pwm == p].mean() for p in steps]))


def main():
    os.makedirs(DATA_DIR, exist_ok=True)
    out = {}
    for name, (d, pat, sign) in DATASETS.items():
        runs = defaultdict(list)
        for f in sorted(glob.glob(os.path.join(d, "motor_test_*.txt"))):
            m = re.search(pat, os.path.basename(f))
            runs[float(m.group(1) + "." + m.group(2))].append(load_steps(f, sign))
        out[name] = {}
        print(f"== {name}")
        for v in sorted(runs, reverse=True):
            fz = np.concatenate([r[0] for r in runs[v]])
            cur = np.concatenate([r[1] for r in runs[v]])
            a, b, c = np.polyfit(fz, cur, 2)
            out[name][f"{v:.1f}"] = {"a": a, "b": b, "c": c, "runs": len(runs[v]),
                                     "fz_max": float(fz.max()), "I_max": float(cur.max())}
            print(f"  {v:4.1f}V ({len(runs[v])} run) I = {a:.4f} fz^2 + {b:.4f} fz + {c:.4f}"
                  f"   fz_max {fz.max():5.1f} N  I_max {cur.max():5.1f} A")
    with open(os.path.join(DATA_DIR, "current_fit.json"), "w") as f:
        json.dump(out, f, indent=2)


if __name__ == "__main__":
    main()
