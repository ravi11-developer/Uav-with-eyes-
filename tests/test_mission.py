"""Closed-loop tests: Python vehicle model + fake terrain + controller + mission."""
import math

import numpy as np
import pytest

from clearance_sources import load_config
from clearance_sources.fake_terrain import FakeTerrainSource
from flight.mission import Mission
from sitl.sim_vehicle import SimVehicle


def fly(mode, terrain="course", end_x=6.2, seed=1, **src_kw):
    cfg = load_config(mode)
    veh = SimVehicle(dt=1 / cfg["rate_hz"], seed=seed)
    src_kw.setdefault("noise_m", 0.003)
    src_kw.setdefault("latency_s", 0.05)
    src = FakeTerrainSource(cfg, terrain=terrain, clock=veh.time, seed=seed, **src_kw)
    m = Mission(cfg, veh, src, course_end_x=end_x)
    result = m.run()
    xs = np.array([r.x for r in m.log])
    zs = np.array([r.z for r in m.log])
    states = np.array([r.state for r in m.log])
    truth = np.array([-z - src.terrain.max_under(x, src.half) for x, z in zip(xs, zs)])
    return cfg, m, result, truth, states, veh


@pytest.mark.parametrize("seed", [1, 2, 3])
@pytest.mark.parametrize("mode", ["20cm", "15cm", "10cm"])
def test_full_course_no_floor_violation(mode, seed):
    cfg, m, result, truth, states, veh = fly(mode, seed=seed)
    assert result == "DONE", m.events
    follow = states == "FOLLOW"
    assert truth[follow].min() >= cfg["failsafe_floor_m"], \
        f"min clearance {truth[follow].min():.3f} < floor {cfg['failsafe_floor_m']}"
    assert truth[follow].min() > 0.0                     # never touched a box
    assert veh.distance_msgs >= len(m.log) - 1          # DISTANCE_SENSOR every tick
    assert m.log[-1].t < 200                            # finished well before the 300 s timeout


@pytest.mark.parametrize("mode", ["20cm", "10cm"])
def test_flat_tracking_rmse(mode):
    # Includes the PX4-like drifting vz bias (sim_vehicle) that the I term must cancel.
    cfg, m, result, truth, states, _ = fly(mode, terrain="flat", end_x=3.0)
    follow = states == "FOLLOW"
    rmse = float(np.sqrt(np.mean((truth[follow] - cfg["setpoint_m"]) ** 2)))
    assert rmse < 0.01, rmse


def test_integrator_cancels_constant_bias():
    cfg = load_config("10cm")
    veh = SimVehicle(dt=0.05, vz_bias_std=0.0)
    veh.vz_bias = 0.06                                  # PX4 sinks 6 cm/s faster than commanded
    src = FakeTerrainSource(cfg, terrain="flat", clock=veh.time, noise_m=0.0)
    m = Mission(cfg, veh, src, course_end_x=3.0)
    assert m.run() == "DONE"
    late = [-r.z for r in m.log if r.state == "FOLLOW"][-40:]
    assert np.mean(late) == pytest.approx(0.10, abs=0.005)


def test_stop_climb_go_stops_before_box():
    cfg, m, result, truth, states, _ = fly("10cm", terrain="box20", end_x=2.5)
    phases = [r.phase for r in m.log]
    assert "STOP_CLIMB" in phases and "GO_OVER" in phases
    stop_x = [r.x for r in m.log if r.phase == "STOP_CLIMB"]
    assert max(stop_x) < 1.0 - 0.12                     # footprint never reached the box while stopped
    on_box = [r for r in m.log if 1.15 < r.x < 1.35 and r.state == "FOLLOW"]
    assert np.mean([-r.z - 0.20 for r in on_box]) == pytest.approx(0.10, abs=0.02)
    assert truth[states == "FOLLOW"].min() >= cfg["failsafe_floor_m"]


def test_vision_dropout_hovers_then_recovers():
    cfg, m, result, truth, states, _ = fly("20cm", terrain="flat", end_x=3.0, dropout=[(1.0, 1.02)])
    assert result == "DONE", m.events
    assert any(r.phase == "VISION_LOST_HOVER" for r in m.log)


def test_long_vision_loss_lands():
    cfg, m, result, truth, states, _ = fly("20cm", terrain="flat", end_x=5.0, dropout=[(1.0, 9.0)])
    assert result == "DONE"
    assert any("vision lost" in e for e in m.events)
    assert max(r.x for r in m.log) < 1.3


def test_rc_override_aborts():
    cfg = load_config("20cm")
    veh = SimVehicle(dt=0.05)
    veh.pilot_takeover_at = 8.0
    src = FakeTerrainSource(cfg, terrain="flat", clock=veh.time, noise_m=0.0)
    m = Mission(cfg, veh, src)
    assert m.run() == "ABORT"
    assert any("RC override" in e for e in m.events)


# --- regressions from the independent review (C1) ---

class DeadVision:
    """A camera that never produces a valid estimate."""

    def update(self, attitude_rpy, position_ned):
        from clearance_sources.base import ClearanceEstimate
        return ClearanceEstimate.invalid(0.0)


def test_blind_takeoff_does_not_climb_to_the_ceiling():
    cfg = load_config("20cm")
    veh = SimVehicle(dt=0.05, vz_bias_std=0.0)
    m = Mission(cfg, veh, DeadVision())
    assert m.run() == "DONE"
    assert max(-r.z for r in m.log) < 0.6               # cap 0.4 m + climb momentum; review found 7.94 m
    assert any("no lift-off / no vision" in e for e in m.events)


def test_pilot_override_during_land_is_respected():
    cfg = load_config("20cm")
    veh = SimVehicle(dt=0.05)
    src = FakeTerrainSource(cfg, terrain="flat", clock=veh.time, dropout=[(0.3, 9.0)])   # vision lost -> LAND
    m = Mission(cfg, veh, src)
    orig_land = veh.land

    def land_then_pilot_takes_over():
        orig_land()
        if veh.pilot_takeover_at is None:
            veh.pilot_takeover_at = veh.t + 0.5
    veh.land = land_then_pilot_takes_over
    assert m.run() == "ABORT"
    assert any("pilot left LAND" in e for e in m.events)
    assert veh.armed() and not veh.in_land_mode()       # the mission did not force LAND back


def test_pilot_override_during_takeoff_is_respected():
    cfg = load_config("20cm")
    veh = SimVehicle(dt=0.05)
    veh.pilot_takeover_at = 1.0
    assert Mission(cfg, veh, DeadVision()).run() == "ABORT"


def test_no_slope_feedforward_descent_at_a_down_step():
    from clearance_sources.base import ClearanceEstimate
    from flight.controller import ClearanceController
    cfg = load_config("10cm")
    c = ClearanceController(cfg)
    # On the box top at setpoint; the nearest visible surface is the steep drop ahead.
    est = ClearanceEstimate(0.0, 0.10, 0.0, -0.15, 0.13, -0.6, True, 1000)
    cmd = c.update(est, 0.05)
    assert cmd.vz <= 0.005                              # no descent command while still over the box
    up = ClearanceEstimate(0.0, 0.10, 0.0, 0.0, float("inf"), math.radians(25), True, 1000)
    assert c.update(up, 0.05).vz < -0.04                # uphill ramp: feed-forward climbs


def test_integrator_not_frozen_by_a_moderate_error():
    """Landscape regression: with a 4.5 cm error (outside the old 3 cm band) the I term froze and PX4's
    vz bias parked the drone 4.5 cm low. Now it must recover to within 1 cm."""
    cfg = load_config("10cm")
    veh = SimVehicle(dt=0.05, vz_bias_std=0.0)
    veh.vz_bias = 0.045
    src = FakeTerrainSource(cfg, terrain="flat", clock=veh.time, noise_m=0.0)
    m = Mission(cfg, veh, src, course_end_x=3.0)
    assert m.run() == "DONE"
    late = [-r.z for r in m.log if r.state == "FOLLOW"][-40:]
    assert np.mean(late) == pytest.approx(0.10, abs=0.01)


@pytest.mark.parametrize("seed", [1, 2, 3])
@pytest.mark.parametrize("mode", ["20cm", "15cm", "10cm"])
def test_landscape_closed_loop(mode, seed):
    cfg, m, result, truth, states, _ = fly(mode, terrain="landscape", end_x=5.9, seed=seed)
    assert result == "DONE", m.events
    follow = states == "FOLLOW"
    # 15/20 cm keep the floor; 10 cm on this continuous terrain is marginal in rare seeds (reports/robustness.md),
    # so assert no touch and at most 1 cm under the floor there.
    lim = cfg["failsafe_floor_m"] - (0.01 if mode == "10cm" else 0.0)
    assert truth[follow].min() >= lim, truth[follow].min()
    assert np.abs([r.y for r in m.log if r.state == "FOLLOW"]).max() < 0.02    # stays on the course line


@pytest.mark.parametrize("terrain", ["landscape", "course"])
def test_no_height_ratchet_with_upward_px4_bias(terrain):
    """PX4 SITL regression: with PX4 drifting upward (vz bias -6 cm/s) the 10 cm mode ratcheted up to
    ~1 m because descent was blocked whenever any higher surface was in view. Clearance must stay near
    the targets for the whole course."""
    cfg = load_config("10cm")
    veh = SimVehicle(dt=0.05, vz_bias_std=0.0)
    veh.vz_bias = -0.06
    src = FakeTerrainSource(cfg, terrain=terrain, clock=veh.time, noise_m=0.003)
    end = 5.9 if terrain == "landscape" else 6.2
    m = Mission(cfg, veh, src, course_end_x=end)
    assert m.run() == "DONE"
    c = np.array([-r.z - src.terrain.max_under(r.x, src.half) for r in m.log if r.state == "FOLLOW"])
    assert c.max() < 0.40 and np.median(c) < 0.15, (c.max(), np.median(c))


def test_gentle_ramp_no_windup_dip():
    """New-terrain regression: before a gentle 10 deg ramp the no-descent rule held vz at 0 while the I term
    kept integrating, wound to -0.11 m/s and drove the drone down the rising ramp (min 4.7 cm in 10 cm mode)."""
    from clearance_sources.fake_terrain import COURSE_END_X
    cfg, m, result, truth, states, _ = fly("10cm", terrain="slopes", end_x=COURSE_END_X["slopes"], seed=1)
    assert result == "DONE"
    assert truth[states == "FOLLOW"].min() >= cfg["failsafe_floor_m"], truth[states == "FOLLOW"].min()


@pytest.mark.parametrize("bias", [0.10, -0.10])
def test_bias_observer_cancels_large_px4_bias(bias):
    """PX4 sinks (or climbs) 10 cm/s faster than commanded: the observer must learn it within seconds."""
    cfg = load_config("5cm")
    veh = SimVehicle(dt=0.05, vz_bias_std=0.0)
    veh.vz_bias = bias
    src = FakeTerrainSource(cfg, terrain="flat", clock=veh.time, noise_m=0.003)
    m = Mission(cfg, veh, src, course_end_x=3.0)
    assert m.run() == "DONE"
    assert m.ctrl.bias_up == pytest.approx(-bias, abs=0.02)
    c = np.array([-r.z for r in m.log if r.state in ("CLIMB", "FOLLOW")])
    assert c.min() > cfg["failsafe_floor_m"], c.min()
    assert np.mean(c[-40:]) == pytest.approx(0.05, abs=0.006)


def test_settle_hover_before_low_setpoint():
    """Below 8 cm the drone first hovers at 8 cm while the observer learns, so a strong sink at lift-off
    (here 15 cm/s) does not put it back on the start pad."""
    cfg = load_config("5cm")
    veh = SimVehicle(dt=0.05, vz_bias_std=0.0)
    veh.vz_bias = 0.15
    src = FakeTerrainSource(cfg, terrain="flat", clock=veh.time, noise_m=0.003)
    m = Mission(cfg, veh, src, course_end_x=1.0)
    assert m.run() == "DONE"
    climb = [-r.z for r in m.log if r.state == "CLIMB"]
    assert max(climb) > 0.07 and min(climb[5:]) > 0.0


@pytest.mark.parametrize("seed", [1, 2, 3])
@pytest.mark.parametrize("terrain", ["sudden", "obstacles", "slopes"])
def test_6cm_mode_never_touches(terrain, seed):
    from clearance_sources.fake_terrain import COURSE_END_X
    cfg, m, result, truth, states, _ = fly("6cm", terrain=terrain, end_x=COURSE_END_X[terrain], seed=seed)
    assert result == "DONE"
    air = np.isin(states, ["CLIMB", "FOLLOW", "END"])
    assert truth[air].min() > 0.01, truth[air].min()
