"""A6: clearance-tracking analysis for Pi CSV logs (SITL or drone) and ArduPilot DataFlash logs.

    python -m tools.analyze_logs sitl/logs/20cm_course_ap_*.csv [--bin 00000012.BIN] [--out reports/analysis]

Pi CSV (written by flight/main.py and sitl/run_mission.py): columns t, state, phase, x, z,
clearance_m, valid, target_m, vx, vz [, truth_m, terrain].
The tracked clearance is `truth_m` when present (SITL ground truth), otherwise the
measured `clearance_m` (drone; compare with the side-view video / Sharp sensor separately).

Reports (FOLLOW state only):
- RMSE and mean error vs the target, per terrain type
- minimum clearance and where it happened, floor violations
- step recovery time: after each terrain change, time until |error| stays < tol for 1 s
- vision validity ratio
and saves a plot (clearance, target, terrain/state) as PNG next to a JSON summary.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from collections import defaultdict
from pathlib import Path

import numpy as np


def load_csv(path) -> dict[str, np.ndarray]:
    with open(path, newline="") as fh:
        rows = list(csv.DictReader(fh))
    if not rows:
        raise ValueError(f"{path}: empty log")
    cols: dict[str, np.ndarray] = {}
    for k in rows[0]:
        vals = [r[k] for r in rows]
        try:
            cols[k] = np.array([float(v) if v not in ("", "nan") else math.nan for v in vals])
        except ValueError:
            cols[k] = np.array(vals)
    if "valid" in cols and cols["valid"].dtype.kind in "US":
        cols["valid"] = np.array([v == "True" for v in cols["valid"]])
    return cols


def recovery_times(t, err, terrain, tol, hold_s=1.0):
    """Time from each terrain-label change until |err| < tol continuously for hold_s."""
    out = []
    changes = [i for i in range(1, len(terrain)) if terrain[i] != terrain[i - 1]]
    for i in changes:
        good_since = None
        rec = math.nan
        for j in range(i, len(t)):
            if abs(err[j]) < tol:
                good_since = t[j] if good_since is None else good_since
                if t[j] - good_since >= hold_s:
                    rec = good_since - t[i]
                    break
            else:
                good_since = None
        out.append({"t": float(t[i]), "from": str(terrain[i - 1]), "to": str(terrain[i]),
                    "recovery_s": None if math.isnan(rec) else round(float(rec), 3)})
    return out


def analyze(cols: dict, floor_m: float | None = None, tol_m: float | None = None) -> dict:
    follow = cols["state"] == "FOLLOW"
    if not follow.any():
        raise ValueError("no FOLLOW samples in log")
    t = cols["t"][follow] - cols["t"][0]
    c = cols["truth_m"][follow] if "truth_m" in cols else cols["clearance_m"][follow]
    target = cols["target_m"][follow]
    sp = float(np.nanmin(target))                       # base setpoint (targets above it = step holds)
    err = c - target
    terrain = cols["terrain"][follow] if "terrain" in cols else np.array(["all"] * follow.sum())
    tol = tol_m if tol_m is not None else max(0.02, 0.2 * sp)
    ok = ~np.isnan(c)
    per = defaultdict(dict)
    for name in dict.fromkeys(terrain):
        m = (terrain == name) & ok
        if m.any():
            per[str(name)] = {"n": int(m.sum()),
                              "rmse_m": round(float(np.sqrt(np.mean(err[m] ** 2))), 4),
                              "mean_err_m": round(float(np.mean(err[m])), 4),
                              "min_clearance_m": round(float(np.min(c[m])), 4)}
    i_min = int(np.nanargmin(c))
    summary = {
        "setpoint_m": sp,
        "duration_s": round(float(t[-1] - t[0]), 2),
        "source": "truth_m" if "truth_m" in cols else "clearance_m (measured)",
        "rmse_m": round(float(np.sqrt(np.nanmean(err ** 2))), 4),
        "min_clearance_m": round(float(c[i_min]), 4),
        "min_at": {"t": round(float(t[i_min]), 2), "x": round(float(cols["x"][follow][i_min]), 3),
                   "terrain": str(terrain[i_min])},
        "vision_valid_ratio": round(float(np.mean(cols["valid"][follow].astype(bool))), 4)
        if "valid" in cols else None,
        "per_terrain": dict(per),
        "steps": recovery_times(t, err, terrain, tol),
        "recovery_tol_m": tol,
    }
    if floor_m is not None:
        summary["floor_m"] = floor_m
        summary["floor_violations"] = int(np.sum(c[ok] < floor_m))
    return summary


def plot(cols: dict, out_png: Path, title: str):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = cols["t"] - cols["t"][0]
    fig, ax = plt.subplots(2, 1, figsize=(11, 6), sharex=True, gridspec_kw={"height_ratios": [3, 1]})
    if "truth_m" in cols:
        ax[0].plot(t, cols["truth_m"] * 100, label="true clearance", lw=1.4)
    ax[0].plot(t, cols["clearance_m"] * 100, label="measured clearance", lw=0.8, alpha=0.8)
    ax[0].plot(t, cols["target_m"] * 100, "--", label="target", lw=1)
    ax[0].set_ylabel("clearance [cm]")
    ax[0].legend(loc="upper right")
    ax[0].grid(alpha=0.3)
    ax[0].set_title(title)
    ax[1].plot(t, cols["x"], label="x [m]")
    ax[1].plot(t, -cols["z"], label="height [m]")
    ax[1].set_xlabel("time [s]")
    ax[1].legend(loc="upper left")
    ax[1].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out_png, dpi=110)
    plt.close(fig)


ARDUCOPTER_MODES = {0: "STABILIZE", 2: "ALT_HOLD", 4: "GUIDED", 5: "LOITER", 9: "LAND"}


def dataflash_summary(path) -> dict:
    """Range finder, altitude and modes from an ArduPilot DataFlash log (.bin from the SD card or SITL):
    one entry per RFND instance (the Pi's vision range is RNGFND1 = instance 0), CTUN altitudes, MODE changes."""
    from pymavlink import DFReader
    log = DFReader.DFReader_binary(str(path))
    rng, alt, modes = defaultdict(lambda: {"t": [], "d": [], "q": []}), {"t": [], "alt": [], "salt": []}, []
    while True:
        m = log.recv_match(type=["RFND", "CTUN", "MODE"])
        if m is None:
            break
        typ = m.get_type()
        if typ == "RFND":
            r = rng[int(getattr(m, "Instance", 0))]
            r["t"].append(m.TimeUS * 1e-6)
            r["d"].append(float(m.Dist))
            r["q"].append(float(getattr(m, "Quality", -1)))
        elif typ == "CTUN":
            alt["t"].append(m.TimeUS * 1e-6)
            alt["alt"].append(float(m.Alt))
            alt["salt"].append(float(getattr(m, "SAlt", math.nan)))
        else:
            num = int(getattr(m, "ModeNum", getattr(m, "Mode", -1)))
            modes.append({"t_s": round(m.TimeUS * 1e-6, 2), "mode": ARDUCOPTER_MODES.get(num, str(num))})
    out = {"file": str(path), "range_finders": [], "modes": modes}
    for inst, r in sorted(rng.items()):
        d, t = np.array(r["d"]), np.array(r["t"])
        out["range_finders"].append({
            "instance": inst, "n": int(len(d)),
            "rate_hz": round(len(d) / max(1e-6, t[-1] - t[0]), 1) if len(t) > 1 else 0.0,
            "min_m": round(float(np.min(d)), 3), "max_m": round(float(np.max(d)), 3)})
    if alt["alt"]:
        out["max_height_m"] = round(float(np.max(alt["alt"])), 3)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="*")
    ap.add_argument("--bin", action="append", default=[], help="ArduPilot DataFlash log (.bin)")
    ap.add_argument("--floor", type=float, default=None, help="failsafe floor [m] (default: from mode config)")
    ap.add_argument("--out", default="reports/analysis")
    a = ap.parse_args(argv)
    out_dir = Path(a.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    results = {}
    for p in a.csv:
        cols = load_csv(p)
        floor = a.floor
        if floor is None:
            try:
                from clearance_sources import load_config
                sp = float(np.nanmin(cols["target_m"]))
                floor = load_config(f"{round(sp * 100):d}cm")["failsafe_floor_m"]
            except Exception:
                floor = None
        s = analyze(cols, floor)
        stem = Path(p).stem
        plot(cols, out_dir / f"{stem}.png", f"{stem}  RMSE {s['rmse_m'] * 100:.1f} cm, min {s['min_clearance_m'] * 100:.1f} cm")
        results[stem] = s
        print(f"{stem}: RMSE {s['rmse_m'] * 100:.2f} cm, min {s['min_clearance_m'] * 100:.1f} cm "
              f"(floor {floor}), violations {s.get('floor_violations')}")
        for name, v in s["per_terrain"].items():
            print(f"    {name:18s} RMSE {v['rmse_m'] * 100:5.2f} cm  min {v['min_clearance_m'] * 100:5.1f} cm")
    for p in a.bin:
        results[Path(p).stem] = dataflash_summary(p)
        print(json.dumps(results[Path(p).stem], indent=1))
    (out_dir / "summary.json").write_text(json.dumps(results, indent=1))
    print(f"wrote {out_dir}/summary.json")


if __name__ == "__main__":
    main()
