"""Tuning helper: clearance step response in hover (backlog; for hardware week day 5).

    python -m flight.tune_step --url /dev/ttyAMA0,921600 --mode 20cm --step 0.05      (drone)
    python -m flight.tune_step --sim --mode 10cm                                        (Python model)

Same takeoff and failsafes as the mission (it is a Mission with forward speed 0). Profile:
hold the setpoint 8 s -> setpoint + step for 8 s -> back for 8 s -> land. Prints 10-90 % rise
time, overshoot, steady-state error for both steps and a suggested kp change.
Pilot: arm + GUIDED to start (as in flight.main); flip the mode switch to Loiter to take over.
"""
from __future__ import annotations

import argparse
import math

import numpy as np

from clearance_sources import load_config, make_source

from .mission import Mission


class StepTest(Mission):
    hold_s = 8.0
    step_m = 0.05

    def __post_init__(self):
        super().__post_init__()
        self.course_end_x = math.inf
        self.ctrl.v = 0.0                       # hover in place: forward speed 0
        self._t_follow = None
        self.base_sp = self.ctrl.sp

    def tick(self):
        t = self.vehicle.time()
        if self.state == "FOLLOW":
            if self._t_follow is None:
                self._t_follow = t
            k = (t - self._t_follow) / self.hold_s
            self.ctrl.sp = self.base_sp + (self.step_m if 1 <= k < 2 else 0.0)
            if k >= 3:
                self._event(t, "step profile done -> LAND")
                self.state = "LAND"
        super().tick()


def analyse(log, base_sp, step, hold_s):
    f = [r for r in log if r.state == "FOLLOW"]
    if not f:
        return None
    t0 = f[0].t
    t = np.array([r.t - t0 for r in f])
    c = np.array([r.clearance_m for r in f])
    out = {}
    for name, (a, b, lo, hi) in {"up": (hold_s, 2 * hold_s, base_sp, base_sp + step),
                                 "down": (2 * hold_s, 3 * hold_s, base_sp + step, base_sp)}.items():
        m = (t >= a) & (t < b)
        tt, cc = t[m] - a, c[m]
        frac = (cc - lo) / (hi - lo)
        try:
            t10 = tt[np.argmax(frac >= 0.1)]
            t90 = tt[np.argmax(frac >= 0.9)]
            rise = float(t90 - t10) if (frac >= 0.9).any() else math.nan
        except ValueError:
            rise = math.nan
        overshoot = float(np.nanmax(frac) - 1) * 100
        steady = float(np.nanmean(cc[tt > hold_s - 2]) - hi)
        out[name] = {"rise_s": round(rise, 2), "overshoot_pct": round(overshoot, 1), "steady_err_cm": round(steady * 100, 2)}
    worst_os = max(v["overshoot_pct"] for v in out.values())
    worst_rise = max(v["rise_s"] for v in out.values() if not math.isnan(v["rise_s"])) if any(
        not math.isnan(v["rise_s"]) for v in out.values()) else math.inf
    if worst_os > 25:
        out["suggest"] = "overshoot > 25 %: lower kp by 25 % (or raise kd)"
    elif worst_rise > 1.5:
        out["suggest"] = "slow (> 1.5 s rise): raise kp by 25 %"
    else:
        out["suggest"] = "keep the gains"
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", default=None)
    ap.add_argument("--step", type=float, default=0.05)
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--url", default="/dev/ttyAMA0,921600")
    a = ap.parse_args(argv)
    cfg = load_config(a.mode)
    if a.sim:
        from clearance_sources.fake_terrain import FakeTerrainSource
        from sitl.sim_vehicle import SimVehicle
        veh = SimVehicle(dt=1 / cfg["rate_hz"])
        src = FakeTerrainSource(cfg, terrain="flat", clock=veh.time)
    else:
        from .bridge import MavlinkBridge
        veh = MavlinkBridge(a.url, rate_hz=cfg["rate_hz"])
        src = make_source(cfg)
    StepTest.step_m = a.step
    m = StepTest(cfg, veh, src, pilot_starts=not a.sim)
    print("result:", m.run())
    for e in m.events:
        print(e)
    res = analyse(m.log, m.base_sp, a.step, StepTest.hold_s)
    print(res)
    return res


if __name__ == "__main__":
    main()
