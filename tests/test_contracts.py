import math

import pytest

from clearance_sources import ClearanceEstimate, ClearanceSource, load_config


@pytest.mark.parametrize("mode", ["20cm", "15cm", "10cm"])
def test_modes_load(mode):
    cfg = load_config(mode)
    assert cfg["mode"] == mode
    assert 0 < cfg["failsafe_floor_m"] < cfg["setpoint_m"]
    assert cfg["step_strategy"] in ("climb_while_moving", "stop_climb_go")
    assert {"kp", "ki", "kd"} <= set(cfg["gains"])
    assert cfg["clearance_source"] in ("fake", "vision")
    assert cfg["rate_hz"] >= 10


def test_mode_values_match_plan():
    assert load_config("20cm")["setpoint_m"] == 0.20
    assert load_config("10cm")["setpoint_m"] == 0.10
    assert load_config("10cm")["step_strategy"] == "stop_climb_go"
    assert load_config("20cm")["step_strategy"] == "climb_while_moving"


def test_unknown_mode():
    with pytest.raises(ValueError):
        load_config("5cm")


def test_drone_geometry():
    d = load_config()["drone"]
    assert d["camera"]["tilt_deg"] == 60.0
    assert d["stereo"]["baseline_m"] == 0.060
    assert (d["stereo"]["image_width"], d["stereo"]["image_height"]) == (1280, 800)
    assert d["stereo"]["hfov_deg"] == 75.0


def test_min_range_from_disparities():
    # f at working width, min range = f*B/numDisparities: 0.13 m with 96 (64 gave 0.195 m, too far for
    # box edges in 10 cm mode, see perception/terrain.py tests)
    s = load_config()["drone"]["stereo"]
    f = (s["working_width"] / 2) / math.tan(math.radians(s["hfov_deg"] / 2))
    zmin = f * s["baseline_m"] / s["num_disparities"]
    assert 0.12 < zmin < 0.14


def test_protocol_and_invalid():
    class Dummy:
        def update(self, attitude_rpy, position_ned):
            return ClearanceEstimate.invalid(0.0)

    assert isinstance(Dummy(), ClearanceSource)
    e = Dummy().update((0, 0, 0), (0, 0, 0))
    assert not e.valid and math.isinf(e.step_distance_m) and e.n_points == 0
