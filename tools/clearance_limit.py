"""How low can the drone fly? Setpoint sweep over every terrain, seeds and disturbance levels.

    python -m tools.clearance_limit --out reports/clearance_limit.md       (~10 min on 12 cores)
    python -m tools.clearance_limit --setpoints 0.06 0.05 --terrains sudden obstacles --quick

Fake-source closed loop (Python vehicle model with an autopilot-like vz bias). A lower mode is the 10 cm mode with the
setpoint changed and the failsafe floor at half the setpoint. Per flight:
- touch: TRUE clearance <= 0 (gear on a box or the floor) anywhere after lift-off (CLIMB, FOLLOW, END),
- min: lowest TRUE clearance once at the setpoint (FOLLOW, END), below_floor: share of FOLLOW ticks under the failsafe floor,
- RMSE / mean error / mean |error| of the TRUE clearance vs the setpoint (FOLLOW).
"""
from __future__ import annotations

import argparse
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from clearance_sources import load_config
from clearance_sources.fake_terrain import COURSE_END_X, COURSES, FakeTerrainSource
from flight.mission import Mission
from sitl.sim_vehicle import SimVehicle

CONDITIONS = {
    "nominal": dict(latency=0.05, noise=0.003, bias=0.04, wobble=0.003),
    "harsh": dict(latency=0.10, noise=0.006, bias=0.08, wobble=0.005),
}


def mode_cfg(setpoint: float) -> dict:
    """Config for any setpoint: the named mode if it exists, else 10 cm mode values with this setpoint."""
    name = f"{setpoint * 100:g}cm"
    try:
        return load_config(name)
    except ValueError:
        cfg = load_config("10cm")
        cfg.update(mode=name, setpoint_m=setpoint, failsafe_floor_m=setpoint / 2)
        return cfg


def fly(job):
    setpoint, terrain, seed, cond = job
    c = CONDITIONS[cond]
    cfg = mode_cfg(setpoint)
    v = SimVehicle(dt=1 / cfg["rate_hz"], seed=seed, vz_bias_std=c["bias"], wobble_m=c["wobble"])
    src = FakeTerrainSource(cfg, terrain=terrain, clock=v.time, seed=seed, latency_s=c["latency"], noise_m=c["noise"])
    m = Mission(cfg, v, src, course_end_x=COURSE_END_X[terrain])
    result = m.run()
    air = [r for r in m.log if r.state in ("CLIMB", "FOLLOW", "END")]
    tr_air = np.array([-r.z - src.terrain.max_under(r.x, src.half) for r in air])
    f = [r for r in m.log if r.state == "FOLLOW"]
    tr = np.array([-r.z - src.terrain.max_under(r.x, src.half) for r in f])
    err = tr - cfg["setpoint_m"]
    terr = tr - np.array([r.target_m for r in f])       # vs the controller's own target (its deliberate pre-climbs)
    fe = [r for r in m.log if r.state in ("FOLLOW", "END")]            # after reaching the setpoint
    tr_fe = np.array([-r.z - src.terrain.max_under(r.x, src.half) for r in fe])
    i = int(np.argmin(tr_fe))
    return dict(setpoint=setpoint, terrain=terrain, seed=seed, cond=cond, result=result,
                touch=bool(tr_air.min() <= 0.0), min=float(tr_fe.min()), where=src.terrain.label(fe[i].x),
                below_floor=float(np.mean(tr < cfg["failsafe_floor_m"])), floor=cfg["failsafe_floor_m"],
                rmse=float(np.sqrt(np.mean(err ** 2))), mean_err=float(np.mean(err)), mae=float(np.mean(np.abs(err))),
                track_rmse=float(np.sqrt(np.mean(terr ** 2))), track_mean=float(np.mean(terr)),
                time=m.log[-1].t)


def run_all(setpoints, terrains, seeds, conds, workers=None):
    jobs = [(s, t, k, c) for s in setpoints for c in conds for t in terrains for k in seeds]
    with ProcessPoolExecutor(workers) as ex:
        return list(ex.map(fly, jobs, chunksize=2))


def summary(rows, setpoints, conds):
    """One line per (setpoint, condition)."""
    md = ["| setpoint | conditions | flights | completed | touches | worst min | under floor (worst run) "
          "| RMSE | mean error | mean abs error | tracking RMSE (vs target) | worst place |",
          "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for s in setpoints:
        for c in conds:
            rs = [r for r in rows if r["setpoint"] == s and r["cond"] == c]
            w = min(rs, key=lambda r: r["min"])
            md.append(f"| {s * 100:g} cm | {c} | {len(rs)} | {sum(r['result'] == 'DONE' for r in rs)} "
                      f"| {sum(r['touch'] for r in rs)} | {w['min'] * 100:.1f} cm | "
                      f"{max(r['below_floor'] for r in rs) * 100:.1f} % | {np.mean([r['rmse'] for r in rs]) * 100:.2f} cm | "
                      f"{np.mean([r['mean_err'] for r in rs]) * 100:+.2f} cm | {np.mean([r['mae'] for r in rs]) * 100:.2f} cm "
                      f"| {np.mean([r['track_rmse'] for r in rs]) * 100:.2f} cm | {w['terrain']}: {w['where']} |")
    return md


def per_terrain(rows, setpoint, cond):
    md = [f"\n**{setpoint * 100:g} cm, {cond}: per terrain (worst seed)**\n",
          "| terrain | worst min | touches | RMSE | mean error |", "|---|---|---|---|---|"]
    for t in dict.fromkeys(r["terrain"] for r in rows):
        rs = [r for r in rows if r["setpoint"] == setpoint and r["cond"] == cond and r["terrain"] == t]
        if rs:
            md.append(f"| {t} | {min(r['min'] for r in rs) * 100:.1f} cm | {sum(r['touch'] for r in rs)} | "
                      f"{np.mean([r['rmse'] for r in rs]) * 100:.2f} cm | {np.mean([r['mean_err'] for r in rs]) * 100:+.2f} cm |")
    return md


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--setpoints", type=float, nargs="+", default=[0.10, 0.08, 0.06, 0.05, 0.04, 0.03])
    ap.add_argument("--terrains", nargs="+", default=[t for t in COURSES if t != "flat"])
    ap.add_argument("--conditions", nargs="+", default=list(CONDITIONS))
    ap.add_argument("--quick", action="store_true", help="2 seeds instead of 4")
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    seeds = [1, 2] if a.quick else [1, 2, 3, 4]
    t0 = time.time()
    rows = run_all(a.setpoints, a.terrains, seeds, a.conditions)
    md = summary(rows, a.setpoints, a.conditions)
    print("\n".join(md))
    if a.out:
        head = [f"# Clearance limit sweep\n\nGenerated by `python -m tools.clearance_limit`: {len(a.terrains)} terrains x "
                f"seeds {seeds} x conditions ({', '.join(f'{k}: {v}' for k, v in CONDITIONS.items() if k in a.conditions)})."
                f" Error = TRUE clearance - setpoint in FOLLOW. Touch = TRUE clearance <= 0. Run time {time.time() - t0:.0f} s.\n"]
        extra = [line for s in a.setpoints for line in per_terrain(rows, s, a.conditions[-1])]
        Path(a.out).write_text("\n".join(head + md + extra) + "\n")
        print(f"wrote {a.out}")
    return rows


if __name__ == "__main__":
    main()
