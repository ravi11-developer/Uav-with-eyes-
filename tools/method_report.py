"""Report for one position method from the SUMMARY lines of sitl/run_aruco.py (sitl/verify_*.sh).

    python -m tools.method_report reports/nomocap/summary.jsonl --out reports/nomocap > reports/nomocap/summary.md

Writes a markdown table (stdout), aggregate.json (per-mode means, success rate) and one plot per flight
(clearance vs truth along the course, and the position error) when its CSV log is still in sitl/logs.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

FIELDS = [("clearance_rmse_m", "clearance RMSE", 100, "cm"), ("min_true_clearance_m", "min true clearance", 100, "cm"),
          ("vision_err_rms_m", "vision RMS", 1000, "mm"), ("vision_optimistic_p99_m", "optimistic p99", 1000, "mm"),
          ("pos_err_rms_m", "position RMS", 1000, "mm"), ("pos_err_max_m", "position max", 1000, "mm"),
          ("cross_track_max_m", "cross-track max", 1000, "mm")]


def load(path) -> list[dict]:
    return [json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]


def fmt(v, scale, nd=1):
    return "–" if v is None or (isinstance(v, float) and not math.isfinite(v)) else f"{v * scale:.{nd}f}"


def aggregate(runs: list[dict]) -> dict:
    out = {"flights": len(runs), "done": sum(r.get("result") == "DONE" for r in runs)}
    out["success_rate"] = out["done"] / max(1, out["flights"])
    out["below_floor"] = sum(1 for r in runs if "min_true_clearance_m" in r and r["min_true_clearance_m"] < r["floor_m"])
    out["vision_lost_events"] = sum(r.get("vision_lost_events", 0) for r in runs)
    per_mode = {}
    for mode in sorted({r.get("mode") for r in runs}, key=lambda m: -float(m.rstrip("cm"))):
        rs = [r for r in runs if r.get("mode") == mode and "clearance_rmse_m" in r]
        per_mode[mode] = {k: float(np.mean([r[k] for r in rs])) if rs else math.nan for k, *_ in FIELDS}
        per_mode[mode]["min_true_clearance_m"] = float(min(r["min_true_clearance_m"] for r in rs)) if rs else math.nan
        per_mode[mode]["pos_err_max_m"] = float(max(r["pos_err_max_m"] for r in rs)) if rs else math.nan
        per_mode[mode]["cross_track_max_m"] = float(max(r["cross_track_max_m"] for r in rs)) if rs else math.nan
        per_mode[mode]["done"] = sum(r.get("result") == "DONE" for r in runs if r.get("mode") == mode)
        per_mode[mode]["flights"] = sum(1 for r in runs if r.get("mode") == mode)
    out["per_mode"] = per_mode
    for k in ("tfluna_valid_fraction", "tfluna_err_rms_m"):
        vals = [r[k] for r in runs if k in r and math.isfinite(r[k])]
        if vals:
            out[k] = float(np.mean(vals))
    return out


def plot(run: dict, out_dir: Path):
    log = Path(run.get("log", ""))
    if not log.exists():
        return None
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    rows = [r for r in csv.DictReader(log.open()) if r["state"] in ("CLIMB", "FOLLOW", "END")]
    if not rows:
        return None
    f = lambda k: np.array([float(r[k]) for r in rows])  # noqa: E731
    tx, est, tru = f("true_x"), f("clearance_m"), f("truth_m")
    perr = np.hypot(f("x") - tx, f("y") - f("true_y")) * 1000
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(10, 5.2), sharex=True, gridspec_kw=dict(height_ratios=[2, 1]))
    a1.plot(tx, tru * 100, color="#1f77b4", lw=1.6, label="true clearance")
    a1.plot(tx, est * 100, color="#d1495b", lw=1, label="ArUco clearance (estimate)")
    a1.axhline(run["setpoint_m"] * 100, color="0.4", ls="--", lw=0.8, label="setpoint")
    a1.axhline(run["floor_m"] * 100, color="0.6", ls=":", lw=0.8, label="failsafe floor")
    a1.set_ylabel("clearance (cm)")
    a1.legend(fontsize=8, ncol=4, loc="upper right")
    a1.set_title(f"{run['terrain']} {run['mode']} seed {run['seed']}, position: {run['position']} -> {run['result']}",
                 fontsize=10)
    a2.plot(tx, perr, color="#2a9d8f", lw=1)
    a2.set_ylabel("position error (mm)")
    a2.set_xlabel("true distance along the course (m)")
    fig.tight_layout()
    name = f"{run['mode']}_{run['terrain']}_s{run['seed']}_{run['position']}.png"
    fig.savefig(out_dir / name, dpi=110)
    plt.close(fig)
    return name


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("jsonl")
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    runs = load(a.jsonl)
    out_dir = Path(a.out or Path(a.jsonl).parent)
    agg = aggregate(runs)
    (out_dir / "aggregate.json").write_text(json.dumps(agg, indent=1))
    pos = runs[0].get("position", "?") if runs else "?"
    print(f"# ArduCopter SITL: ArUco clearance, horizontal position from **{pos}**\n")
    print(f"{agg['done']}/{agg['flights']} flights finished and landed (DONE); {agg['below_floor']} went below the "
          f"failsafe floor; {agg['vision_lost_events']} vision-lost hovers in total.\n")
    print("| course | mode | seed | result | " + " | ".join(f"{n} ({u})" for _, n, _, u in FIELDS)
          + " | lost | TF-Luna valid / RMS |")
    print("|" + "---|" * (len(FIELDS) + 6))
    for r in runs:
        cells = [fmt(r.get(k), s, 1) for k, _, s, _ in FIELDS]
        tf = (f"{r['tfluna_valid_fraction'] * 100:.0f} % / {fmt(r.get('tfluna_err_rms_m'), 1000, 0)} mm"
              if "tfluna_valid_fraction" in r else "–")
        print(f"| {r.get('terrain')} | {r.get('mode')} | {r.get('seed')} | {r.get('result')} | " + " | ".join(cells)
              + f" | {r.get('vision_lost_events', '–')} | {tf} |")
        plot(r, out_dir)
    print("\n## Per mode (means; min clearance and max errors are the worst flight)\n")
    print("| mode | done | " + " | ".join(f"{n} ({u})" for _, n, _, u in FIELDS) + " |")
    print("|" + "---|" * (len(FIELDS) + 2))
    for mode, v in agg["per_mode"].items():
        print(f"| {mode} | {v['done']}/{v['flights']} | " + " | ".join(fmt(v[k], s) for k, _, s, _ in FIELDS) + " |")
    if "tfluna_valid_fraction" in agg:
        print(f"\nSimulated TF-Luna (logged only): valid {agg['tfluna_valid_fraction'] * 100:.0f} % of FOLLOW samples, "
              f"error RMS {agg.get('tfluna_err_rms_m', math.nan) * 1000:.0f} mm against the true clearance under it.")


if __name__ == "__main__":
    main()
