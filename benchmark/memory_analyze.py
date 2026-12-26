import argparse
import csv
import json
import math
from pathlib import Path

METRIC_SPECS = {
    "agg_pss_kb": ("KiB", 1024.0, 128.0),
    "pss_anon_kb": ("KiB", 1024.0, 128.0),
    "pss_file_kb": ("KiB", 1024.0, 128.0),
    "pss_shmem_kb": ("KiB", 1024.0, 128.0),
    "agg_uss_kb": ("KiB", 1024.0, 128.0),
    "agg_rss_kb": ("KiB", 1024.0, 128.0),
    "agg_vmhwm_kb": ("KiB", 1024.0, 128.0),
    "swap_pss_kb": ("KiB", 1024.0, 128.0),
    "locked_kb": ("KiB", 1024.0, 128.0),
    "shm_bytes": ("bytes", 1_048_576.0, 131_072.0),
    "open_fds": ("count", 10.0, 2.0),
    "threads": ("count", 4.0, 1.0),
}

CRITICAL_METRICS = (
    "agg_pss_kb",
    "pss_anon_kb",
    "shm_bytes",
    "open_fds",
    "threads",
)

T_CRIT_95 = {
    1: 12.706204736432095,
    2: 4.302652729911275,
    3: 3.182446305284263,
    4: 2.7764451051977987,
    5: 2.5705818366147395,
    6: 2.4469118487916806,
    7: 2.3646242510102993,
    8: 2.3060041350333704,
    9: 2.2621571627409915,
    10: 2.2281388519649385,
    11: 2.200985160082949,
    12: 2.1788128296634177,
    13: 2.1603686564610127,
    14: 2.1447866879169273,
    15: 2.131449545559323,
    16: 2.1199052992210112,
    17: 2.1098155778331806,
    18: 2.10092204024096,
    19: 2.093024054408263,
    20: 2.0859634472658364,
    21: 2.079613844727662,
    22: 2.0738730679040147,
    23: 2.0686576104190406,
    24: 2.0638985616280205,
    25: 2.059538552753294,
    26: 2.055529438642871,
    27: 2.0518305164802833,
    28: 2.048407141795244,
    29: 2.045229642132703,
    30: 2.0422724563012373,
}


def student_t_95(dof):
    if dof < 1:
        raise ValueError(f"degrees of freedom must be >= 1, got {dof}")
    if dof <= 30:
        return T_CRIT_95[dof]
    z = 1.959963984540054
    return (
        z
        + (z**3 + z) / (4.0 * dof)
        + (5.0 * z**5 + 16.0 * z**3 + 3.0 * z) / (96.0 * (dof**2))
    )


def fit(samples, values, warmup, metric):
    unit, slope_limit, delta_floor = METRIC_SPECS[metric]
    points = [(t, v) for t, v in zip(samples, values) if t >= warmup]
    if len(points) < 3:
        return {
            "status": "INCONCLUSIVE",
            "verdict": "INCONCLUSIVE",
            "unit": unit,
            "samples": len(points),
        }

    mean_t = sum(t for t, _ in points) / len(points)
    mean_y = sum(y for _, y in points) / len(points)
    sxx = sum((t - mean_t) ** 2 for t, _ in points)
    if sxx <= 0.0:
        return {
            "status": "INCONCLUSIVE",
            "verdict": "INCONCLUSIVE",
            "unit": unit,
            "samples": len(points),
        }

    slope = sum((t - mean_t) * (y - mean_y) for t, y in points) / sxx
    intercept = mean_y - slope * mean_t
    residual = sum((y - (intercept + slope * t)) ** 2 for t, y in points)
    syy = sum((y - mean_y) ** 2 for _, y in points)
    dof = len(points) - 2
    stderr = math.sqrt(max(0.0, residual / dof / sxx))
    if syy <= 1e-18:
        r_squared = 1.0 if residual <= 1e-18 else 0.0
    else:
        r_squared = max(0.0, min(1.0, 1.0 - residual / syy))

    t_crit = student_t_95(dof)
    slope_h = slope * 3600.0
    stderr_h = stderr * 3600.0
    low = slope_h - t_crit * stderr_h
    high = slope_h + t_crit * stderr_h
    delta = points[-1][1] - points[0][1]

    is_leak = low > 0.0 and slope_h > slope_limit and delta > delta_floor
    return {
        "status": "FIT",
        "verdict": "LEAK_DETECTED" if is_leak else "PASS",
        "unit": unit,
        "samples": len(points),
        "dof": dof,
        "t_crit_95": t_crit,
        "slope_per_hour": slope_h,
        "stderr_per_hour": stderr_h,
        "ci95_per_hour": [low, high],
        "r_squared": r_squared,
        "delta": delta,
    }


def aggregate_verdict(metrics):
    failed = [name for name in CRITICAL_METRICS if metrics[name]["verdict"] == "LEAK_DETECTED"]
    if failed:
        return "LEAK_DETECTED", failed
    if any(metrics[name]["verdict"] == "INCONCLUSIVE" for name in CRITICAL_METRICS):
        return "INCONCLUSIVE", []
    return "PASS", []


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--warmup-sec", type=float, default=15.0)
    args = parser.parse_args()

    required_columns = {"cell", "t_s", "p99_first_ns", "p99_last_ns", *METRIC_SPECS.keys()}
    with Path(args.input).open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if not reader.fieldnames:
            raise ValueError(f"empty CSV header: {args.input}")
        missing = sorted(required_columns - set(reader.fieldnames))
        if missing:
            raise ValueError(f"missing required CSV column(s): {', '.join(missing)}")
        rows = list(reader)

    grouped = {}
    for row in rows:
        cell = row["cell"].strip()
        if not cell:
            raise ValueError("empty cell identifier in timeseries CSV")
        grouped.setdefault(cell, []).append(row)

    result = {"warmup_sec": args.warmup_sec, "cells": {}}
    for cell, data in grouped.items():
        data.sort(key=lambda r: float(r["t_s"]))
        times = [float(r["t_s"]) for r in data]
        metrics = {}
        for name in METRIC_SPECS:
            vals = [float(r[name]) for r in data]
            metrics[name] = fit(times, vals, args.warmup_sec, name)
        first = float(data[0]["p99_first_ns"])
        last = float(data[-1]["p99_last_ns"])
        verdict, failed_metrics = aggregate_verdict(metrics)
        result["cells"][cell] = {
            "metrics": metrics,
            "delta_pss_kb": metrics["agg_pss_kb"].get("delta"),
            "p99_drift_ratio": (last / first) if first > 0.0 else None,
            "verdict": verdict,
            "failed_metrics": failed_metrics,
        }

    output_path = Path(args.output)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(
        json.dumps(result, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )


if __name__ == "__main__":
    main()
