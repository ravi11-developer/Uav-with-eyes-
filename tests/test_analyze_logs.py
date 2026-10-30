import csv
import dataclasses
import json

import numpy as np
import pytest

from tools import analyze_logs as al


def write_log(path, rows, extra=True):
    cols = ["t", "state", "phase", "x", "z", "clearance_m", "valid", "target_m", "vx", "vz"]
    if extra:
        cols += ["truth_m", "terrain"]
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(cols)
        for r in rows:
            w.writerow([r[c] for c in cols])


def synthetic(n=400, sp=0.10, step_at=200, settle=20):
    rows = []
    for i in range(n):
        t = i * 0.05
        err = 0.0 if i < step_at or i >= step_at + settle else 0.05 * (1 - (i - step_at) / settle)
        c = sp + err + (0.002 if i % 2 else -0.002)
        rows.append(dict(t=t, state="FOLLOW", phase="FOLLOW", x=0.01 * i, z=-c, clearance_m=c, valid=True,
                         target_m=sp, vx=0.2, vz=0.0, truth_m=c, terrain="flat" if i < step_at else "box 10 cm"))
    return rows


def test_metrics(tmp_path):
    p = tmp_path / "log.csv"
    write_log(p, synthetic())
    s = al.analyze(al.load_csv(p), floor_m=0.05)
    assert s["per_terrain"]["flat"]["rmse_m"] == pytest.approx(0.002, abs=1e-4)
    assert s["min_clearance_m"] == pytest.approx(0.098, abs=1e-4)
    assert s["floor_violations"] == 0
    assert s["vision_valid_ratio"] == 1.0
    (step,) = s["steps"]
    assert step["from"] == "flat" and step["to"] == "box 10 cm"
    # error falls below tol (0.02) after 60 % of the 1 s settle -> 0.6 s
    assert step["recovery_s"] == pytest.approx(0.6, abs=0.06)


def test_floor_violation_and_measured_only(tmp_path):
    rows = synthetic()
    rows[50]["truth_m"] = rows[50]["clearance_m"] = 0.03
    p = tmp_path / "log.csv"
    write_log(p, rows, extra=False)
    s = al.analyze(al.load_csv(p), floor_m=0.05)
    assert s["source"].startswith("clearance_m")
    assert s["floor_violations"] == 1 and s["min_clearance_m"] == pytest.approx(0.03)


def test_cli_writes_plot_and_summary(tmp_path):
    p = tmp_path / "10cm_run.csv"
    write_log(p, synthetic())
    al.main([str(p), "--out", str(tmp_path / "out")])
    assert (tmp_path / "out" / "10cm_run.png").stat().st_size > 10_000
    summary = json.loads((tmp_path / "out" / "summary.json").read_text())
    assert summary["10cm_run"]["floor_m"] == 0.05      # floor looked up from the 10cm mode config


def test_real_sim_log(tmp_path):
    from sitl.run_mission import main as run
    import sitl.run_mission as rm
    rm.LOG_DIR = tmp_path
    assert run(["--sim", "--mode", "20cm", "--terrain", "box10"]) == 0
    (log,) = tmp_path.glob("*.csv")
    s = al.analyze(al.load_csv(log), floor_m=0.10)
    assert s["floor_violations"] == 0 and "box 10 cm" in s["per_terrain"]
