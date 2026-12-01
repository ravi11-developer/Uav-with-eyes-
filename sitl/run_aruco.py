"""Fly the ArUco clearance mission in the loop, with a chosen horizontal position source.

    python -m sitl.run_aruco --mode 10cm --sim                          # Python vehicle model, sim time (fast)
    python -m sitl.run_aruco --mode 10cm --position aruco               # ArduCopter SITL, real time
    python -m sitl.run_aruco --mode 10cm --position mocap               # (mocap_exp branch)

Each control tick: vehicle TRUE pose -> sim/marker_camera (what the OV9281 would detect, with latency, pixel
noise, misses, occlusion) -> clearance_sources/aruco (marker planes -> terrain map -> filter) -> mission.
--position gps: SITL GPS, the mission uses the true position (like sitl/run_sil.py).
--position aruco|mocap: GPS off (load ardupilot/params_sitl_extnav.parm), the companion sends the position as
VISION_POSITION_ESTIMATE and the mission flies on the EKF estimate like the real drone; the truth is only used
by the simulated camera and for scoring.

Writes sitl/logs/<mode>_<terrain>_<position>_<seed>_<time>.csv and prints one JSON summary line
(SUMMARY {...}) that sitl/verify_*.sh collect.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import time
from pathlib import Path

import numpy as np

from clearance_sources import load_config
from clearance_sources.aruco import ArucoSource
from clearance_sources.fake_terrain import COURSE_END_X, FakeTerrainSource
from flight.mission import Mission
from flight.position_sources import make_position_source
from sim.marker_camera import SimMarkerCamera, layout_markers

LOG_DIR = Path(__file__).resolve().parent / "logs"


class TruthRecorder:
    """Wraps the vehicle: records (t, true pose, control pose) every control tick for scoring."""

    def __init__(self, veh, true_pose):
        self._veh, self._true_pose = veh, true_pose
        self.rows: list[tuple] = []

    def __getattr__(self, name):
        return getattr(self._veh, name)

    def step(self):
        try:
            tp = self._true_pose()
        except RuntimeError:
            tp = None
        self.rows.append((self._veh.time(), tp, self._veh.position_ned()))
        self._veh.step()

    def lookup(self, t: float, max_dt: float = 0.1):
        """(true pose, control pose) recorded closest to t (the end of the same control tick)."""
        if not self.rows:
            return None, None
        if not hasattr(self, "_ts") or len(self._ts) != len(self.rows):
            self._ts = np.array([r[0] for r in self.rows])
        i = int(np.searchsorted(self._ts, t))
        best = min((j for j in (i - 1, i) if 0 <= j < len(self.rows)), key=lambda j: abs(self._ts[j] - t))
        if abs(self._ts[best] - t) > max_dt:
            return None, None
        return self.rows[best][1], self.rows[best][2]


def summarise(m: Mission, rec: TruthRecorder, truth: FakeTerrainSource, cfg: dict, extra: dict) -> dict:
    """Metrics for the method comparison (FOLLOW = on the course, after the climb)."""
    fol = []
    for r in m.log:
        tp, _ = rec.lookup(r.t)
        if r.state == "FOLLOW" and tp is not None:
            fol.append((tp, (r.x, r.y, r.z), r.clearance_m, r.phase))
    out = dict(extra, result=m.state, mode=cfg["mode"], setpoint_m=cfg["setpoint_m"],
               floor_m=cfg["failsafe_floor_m"], n_follow=len(fol))
    if fol:
        tc = np.array([truth.truth((tp[0], 0, tp[2])) for tp, _, _, _ in fol])
        est = np.array([e for _, _, e, _ in fol])
        perr = np.array([math.hypot(tp[0] - cp[0], tp[1] - cp[1]) for tp, cp, _, _ in fol])
        out.update(
            clearance_rmse_m=float(np.sqrt(np.mean((tc - cfg["setpoint_m"]) ** 2))),
            min_true_clearance_m=float(tc.min()),
            vision_err_rms_m=float(np.sqrt(np.nanmean((est - tc) ** 2))),
            vision_max_optimistic_m=float(np.nanmax(est - tc)),
            vision_optimistic_p99_m=float(np.nanpercentile(est - tc, 99)),
            vision_optimistic_gt3cm_frac=float(np.nanmean((est - tc) > 0.03)),
            pos_err_rms_m=float(np.sqrt(np.mean(perr ** 2))), pos_err_max_m=float(perr.max()),
            cross_track_max_m=float(max(abs(tp[1]) for tp, _, _, _ in fol)),
            x_reached_m=float(max(tp[0] for tp, _, _, _ in fol)))
    # Blind phase (vision lost -> hover -> land): how far the drone moved and how wrong its position estimate got.
    i0 = next((i for i, r in enumerate(m.log) if r.phase == "VISION_LOST_HOVER"), None)
    if i0 is not None:
        seg = []
        for r in m.log[i0:]:
            tp, _ = rec.lookup(r.t)
            if tp is not None and r.state != "DONE" and not (r.x == 0.0 and r.y == 0.0):   # origin resets at disarm
                seg.append((tp[0], tp[1], r.x, r.y))
        if seg:
            a0 = np.array(seg)
            out["lost_drift_max_m"] = float(np.hypot(a0[:, 0] - a0[0, 0], a0[:, 1] - a0[0, 1]).max())
            out["lost_pos_err_max_m"] = float(np.hypot(a0[:, 2] - a0[:, 0], a0[:, 3] - a0[:, 1]).max())
    phases = [r.phase for r in m.log]
    out["vision_lost_events"] = sum(1 for a, b in zip(phases, phases[1:]) if b == "VISION_LOST_HOVER" and a != b)
    out["vision_lost_s"] = phases.count("VISION_LOST_HOVER") / cfg["rate_hz"]
    out["landed_vision_lost"] = any("vision lost" in e for e in m.events)
    out["touched_down"] = any("touched down" in e for e in m.events)
    return out


def tfluna_stats(m: Mission, rec: TruthRecorder, truth: FakeTerrainSource, seed: int) -> dict:
    """Simulated TF-Luna over FOLLOW: how often it reads, and its error against the true clearance under the
    drone centre (what it points at)."""
    from flight.tfluna import SimTFLuna
    tf = SimTFLuna(truth.terrain, seed=seed)
    errs, n = [], 0
    for r in m.log:
        tp, _ = rec.lookup(r.t)
        if r.state != "FOLLOW" or tp is None:
            continue
        n += 1
        d = tf.read(tp)
        if math.isfinite(d):
            errs.append(tf.clearance(d) - (-tp[2] - truth.terrain.height(tp[0])))
    e = np.array(errs)
    return {"tfluna_valid_fraction": len(e) / n if n else 0.0,
            "tfluna_err_rms_m": float(np.sqrt(np.mean(e ** 2))) if len(e) else math.nan,
            "tfluna_err_max_m": float(np.abs(e).max()) if len(e) else math.nan}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", default=None)
    ap.add_argument("--terrain", default="course")
    ap.add_argument("--position", default="gps", help="gps | aruco | mocap")
    ap.add_argument("--sim", action="store_true", help="Python vehicle model instead of ArduCopter SITL")
    ap.add_argument("--url", default="tcp:127.0.0.1:5760")
    ap.add_argument("--rate", type=float, default=None)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--latency", type=float, default=0.05, help="camera latency (s)")
    ap.add_argument("--pixel-noise", type=float, default=0.3)
    ap.add_argument("--miss-rate", type=float, default=0.02)
    ap.add_argument("--end-x", type=float, default=None)
    ap.add_argument("--tfluna", action="store_true", help="score a simulated TF-Luna (logged only, never control)")
    ap.add_argument("--label", default="", help="scenario name stored in the SUMMARY line")
    ap.add_argument("--drop-markers", action="append", default=[], metavar="X0:X1",
                    help="stress test: the camera never sees the markers between X0 and X1 m (torn off, glare); "
                         "the position map still lists them. Repeatable.")
    a = ap.parse_args(argv)

    cfg = load_config(a.mode)
    if a.rate:
        cfg["rate_hz"] = a.rate
    if a.sim:
        if a.position != "gps":
            raise SystemExit("--sim has no EKF: use --position gps (position sources need ArduCopter SITL)")
        from sitl.sim_vehicle import SimVehicle
        veh = SimVehicle(dt=1 / cfg["rate_hz"], seed=a.seed)
        true_pose = lambda: (*veh.position_ned(), 0.0, 0.0, 0.0)  # noqa: E731
    else:
        from flight.bridge import MavlinkBridge
        veh = MavlinkBridge(a.url, rate_hz=cfg["rate_hz"], ground_truth=True,
                            truth_for_control=a.position == "gps")
        true_pose = veh.true_pose
    ar = cfg["drone"]["aruco"]
    from clearance_sources.fake_terrain import Terrain
    layout = layout_markers(Terrain.named(a.terrain), pitch=ar["pitch_m"], tile=ar["tile_size_m"])
    drops = [tuple(float(v) for v in d.split(":")) for d in a.drop_markers]
    seen = [mk for mk in layout if not any(x0 <= mk.x <= x1 for x0, x1 in drops)]
    cam = SimMarkerCamera(cfg, a.terrain, markers=seen, pose_fn=None if a.sim else true_pose, latency_s=a.latency,
                          pixel_noise_px=a.pixel_noise, miss_rate=a.miss_rate, seed=a.seed, clock=veh.time)
    src = ArucoSource(cfg, camera=cam, clock=veh.time)
    pos_src = make_position_source(a.position, cfg, veh, src, markers=layout, seed=a.seed)
    if pos_src is not None:
        pos_src.start()
    truth = FakeTerrainSource(cfg, terrain=a.terrain, clock=veh.time)
    rec = TruthRecorder(veh, true_pose)
    end_x = a.end_x if a.end_x is not None else COURSE_END_X.get(a.terrain, 2.5)
    m = Mission(cfg, rec, src, course_end_x=end_x)
    t0 = time.time()
    try:
        result = m.run()
    finally:
        if pos_src is not None:
            pos_src.stop()
    wall = time.time() - t0
    for e in m.events:
        print(e)

    LOG_DIR.mkdir(exist_ok=True)
    out = LOG_DIR / f"{cfg['mode']}_{a.terrain}_{a.position}{'-sim' if a.sim else ''}_s{a.seed}_{time.strftime('%H%M%S')}.csv"
    with out.open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["t", "state", "phase", "x", "y", "z", "clearance_m", "valid", "target_m", "vx", "vy", "vz",
                    "true_x", "true_y", "true_z", "truth_m", "terrain"])
        for r in m.log:
            tp, _ = rec.lookup(r.t)
            tx, ty, tz = (tp[0], tp[1], tp[2]) if tp else (math.nan,) * 3
            w.writerow([f"{r.t:.3f}", r.state, r.phase, f"{r.x:.4f}", f"{r.y:.4f}", f"{r.z:.4f}",
                        f"{r.clearance_m:.4f}", int(r.valid), f"{r.target_m:.3f}", f"{r.vx:.3f}", f"{r.vy:.3f}",
                        f"{r.vz:.3f}", f"{tx:.4f}", f"{ty:.4f}", f"{tz:.4f}",
                        f"{truth.truth((tx, 0, tz)) if tp else math.nan:.4f}", truth.terrain.label(tx) if tp else ""])
    extra = dict(terrain=a.terrain, position=a.position, seed=a.seed, sim=a.sim, log=str(out),
                 latency_s=a.latency, pixel_noise_px=a.pixel_noise, miss_rate=a.miss_rate, drop_markers=a.drop_markers,
                 label=a.label,
                 ms_per_tick=wall / max(1, len(m.log)) * 1000, markers=len(cam.markers),
                 aruco_empty_frames=src.empty_frames, aruco_frames=src.frames)
    if pos_src is not None and hasattr(pos_src, "stats"):
        extra.update(pos_src.stats())
    if not a.sim:
        extra["ekf_messages"] = [s for s in veh.statustexts if "EKF" in s or "failsafe" in s.lower()][:20]
    s = summarise(m, rec, truth, cfg, extra)
    if a.tfluna:
        s.update(tfluna_stats(m, rec, truth, a.seed))
    print(f"result={result} log={out}")
    if "min_true_clearance_m" in s:
        print(f"FOLLOW: min TRUE clearance {s['min_true_clearance_m']:.3f} m (floor {cfg['failsafe_floor_m']}), "
              f"clearance RMSE {s['clearance_rmse_m']:.3f} m, vision RMS {s['vision_err_rms_m']:.4f} m, "
              f"max optimistic {s['vision_max_optimistic_m']:+.4f} m, position error RMS {s['pos_err_rms_m']:.3f} m")
    print("SUMMARY " + json.dumps(s))
    if not a.sim:
        veh.close()
    return 0 if result == "DONE" else 1


if __name__ == "__main__":
    raise SystemExit(main())
