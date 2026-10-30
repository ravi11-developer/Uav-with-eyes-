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
