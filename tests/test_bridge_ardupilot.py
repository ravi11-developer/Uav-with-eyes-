"""ArduPilot specifics of the MAVLink bridge, without a connection (FakeMav records what is sent)."""
import math
import threading

import pytest
from pymavlink import mavutil

from flight import bridge as br
from flight.bridge import MavlinkBridge

L = mavutil.mavlink


class FakeMav:
    def __init__(self):
        self.cmds = []

    def command_long_send(self, sysid, compid, cmd, conf, *params):
        self.cmds.append((cmd, params))


class Msg:
    def __init__(self, typ, **kw):
        self._typ = typ
        self.__dict__.update(kw)

    def get_type(self):
        return self._typ

    def get_srcSystem(self):
        return 1

    def get_srcComponent(self):
        return L.MAV_COMP_ID_AUTOPILOT1


def bare():
    b = MavlinkBridge.__new__(MavlinkBridge)
    b._lock = threading.Lock()
    b.ground_truth = False
    b._armed, b._custom_mode, b._origin = False, 0, None
    b._att, b._pos, b._pos_t = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0
    b._truth = b._truth_t = b._truth_yaw = None
    b.m = type("M", (), {"mav": FakeMav(), "target_system": 1, "target_component": 1})()
    return b


def heartbeat(mode, armed):
    return Msg("HEARTBEAT", autopilot=L.MAV_AUTOPILOT_ARDUPILOTMEGA, custom_mode=mode,
               base_mode=L.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (L.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0))


def test_modes_are_plain_arducopter_numbers():
    b = bare()
    b._handle(heartbeat(br.MODE_GUIDED, True))
    assert b.in_guided() and b.armed() and not b.in_land_mode()
    assert b._origin is not None                      # armed by the pilot: course origin set
    b._handle(heartbeat(br.MODE_LAND, True))
    assert b.in_land_mode() and not b.in_guided()
    b._handle(heartbeat(br.MODE_LOITER, True))       # pilot takes over with the mode switch
    assert not b.in_guided() and not b.in_land_mode()


def test_takeoff_sends_nav_takeoff_with_altitude():
    b = bare()
    b.takeoff(0.25)
    cmd, p = b.m.mav.cmds[-1]
    assert cmd == L.MAV_CMD_NAV_TAKEOFF and p[6] == pytest.approx(0.25)


def test_land_switches_to_land_mode_once_per_second():
    b = bare()
    b.land()
    b.land()
    assert len(b.m.mav.cmds) == 1
    cmd, p = b.m.mav.cmds[0]
    assert cmd == L.MAV_CMD_DO_SET_MODE and p[:2] == (L.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, br.MODE_LAND)


def test_start_guided_sets_mode_4(monkeypatch):
    b = bare()
    orig = b._set_mode

    def set_mode(mode):
        orig(mode)
        b._custom_mode = mode                      # autopilot accepts immediately
    b._set_mode = set_mode
    b.start_guided()
    cmd, p = b.m.mav.cmds[-1]
    assert cmd == L.MAV_CMD_DO_SET_MODE and p[1] == br.MODE_GUIDED


def test_sim_state_truth_fuses_exact_velocity_with_quantised_position():
    """SIM_STATE lat/lon/alt are quantised to 1 cm; integrating its exact velocities gives mm resolution."""
    b = bare()
    lat0 = 17.4457
    t, alt_true = 0.0, 500.0
    for _ in range(200):                              # climb at 2 cm/s for 4 s, 50 Hz
        t += 0.02
        alt_true += 0.02 * 0.02
        msg = Msg("SIM_STATE", lat_int=int(lat0 * 1e7), lon_int=783486000, alt=round(alt_true, 2),
                  vn=0.0, ve=0.0, vd=-0.02, yaw=0.3)
        b._fuse_truth(msg, t)
    assert b._truth[2] == pytest.approx(alt_true, abs=0.002)
    assert b._truth[0] == pytest.approx(lat0, abs=1e-7)


def test_distance_sensor_skips_invalid():
    from clearance_sources.base import ClearanceEstimate
    b = bare()
    sent = []
    b.m.mav.distance_sensor_send = lambda *a, **k: sent.append(a)
    b._t_start = 0.0
    b.send_distance_sensor(ClearanceEstimate.invalid(0.0))
    assert sent == []
    est = ClearanceEstimate.invalid(0.0)
    est.valid, est.clearance_m, est.n_points = True, 0.1234, 500
    b.send_distance_sensor(est)
    assert sent[0][3] == 12 and sent[0][6] == L.MAV_SENSOR_ROTATION_PITCH_270
    assert math.isfinite(sent[0][3])
