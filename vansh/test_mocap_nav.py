"""Checks of vansh/mocap_nav.py's path and frame maths (no Pixhawk needed):  python3 -m pytest vansh -q"""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from mocap_nav import (Leg, MocapFeed, check_points, hold, move, parse_point, plan_ab,  # noqa: E402
                       room_R_to_ned_rpy, room_to_ned)
from mocap_relative import GlobalFrame, motive_to_zup  # noqa: E402
from mocap_room import Room  # noqa: E402
from sim_mocap import truth_to_motive  # noqa: E402


def test_leg_is_smooth_and_respects_top_speed():
    leg = move("x", (0, 0, 0.5), (2.0, 1.0, 0.5), 0.15)
    p, v = leg.at(0.0)
    assert p == pytest.approx([0, 0, 0.5]) and v == pytest.approx([0, 0, 0])
    p, v = leg.at(leg.T)
    assert p == pytest.approx([2.0, 1.0, 0.5]) and v == pytest.approx([0, 0, 0], abs=1e-12)
    speeds = [np.linalg.norm(leg.at(t)[1]) for t in np.linspace(0, leg.T, 401)]
    assert max(speeds) == pytest.approx(0.15, rel=1e-3)                   # peak exactly at the cap
    # the setpoint never leaves the straight line
    for t in np.linspace(0, leg.T, 21):
        p, _ = leg.at(t)
        assert np.cross(p - leg.p0, leg.p1 - leg.p0) == pytest.approx([0, 0, 0], abs=1e-9)
    assert leg.at(leg.T + 5)[0] == pytest.approx(leg.p1)                  # stays at the end


def test_hold_and_plan():
    h = hold("h", (1, 1, 0.6), 3.0)
    assert h.hold and h.at(1.0)[0] == pytest.approx([1, 1, 0.6]) and h.at(1.0)[1] == pytest.approx([0, 0, 0])
    a, b = np.array([1.0, 0.8, 0.6]), np.array([2.5, 1.5, 0.6])
    legs = plan_ab(np.array([0.2, 0.2, 0.55]), a, b, 0.15, 3.0)
    assert [L.name for L in legs] == ["to A", "hold A", "A -> B", "hold B"]
    assert legs[2].p0 == pytest.approx(a) and legs[2].p1 == pytest.approx(b)
    legs = plan_ab(a.copy(), a, b, 0.15, 3.0)                              # already at A: no "to A"
    assert legs[0].name == "hold A"


def test_check_points():
    room = Room((0, 0, 0), 0.0, (0, 0, 0), (4.0, 3.0, 2.5))
    assert check_points(room, {"A": np.array([1, 0.8, 0.6]), "B": np.array([3.0, 2.0, 1.0])}, 0.3, 0.3, 0.3) == []
    bad = check_points(room, {"A": np.array([0.1, 0.8, 0.6]), "B": np.array([1, 1, 0.1])}, 0.3, 0.3, 0.3)
    assert len(bad) == 2 and "A" in bad[0] and "B" in bad[1]
    assert check_points(room, {"B": np.array([1, 1, 2.4])}, 0.3, 0.3, 0.3)    # under the ceiling margin


def test_room_to_ned():
    assert room_to_ned((1.0, 2.0, 0.5)) == pytest.approx([1.0, -2.0, -0.5])   # left = west of north = -east
    # turned 30 deg left in the room = yaw -30 deg in NED; nose 10 deg up; right side 5 deg down
    from mocap_relative import rot_z
    th, ph = math.radians(10), math.radians(5)
    Ry = np.array([[math.cos(-th), 0, math.sin(-th)], [0, 1, 0], [-math.sin(-th), 0, math.cos(-th)]])  # nose up
    Rx = np.array([[1, 0, 0], [0, math.cos(ph), -math.sin(ph)], [0, math.sin(ph), math.cos(ph)]])  # right down (left up)
    roll, pitch, yaw = room_R_to_ned_rpy(rot_z(math.radians(30)) @ Ry @ Rx)
    assert math.degrees(yaw) == pytest.approx(-30) and math.degrees(pitch) == pytest.approx(10)
    assert math.degrees(roll) == pytest.approx(5)


def test_sim_mocap_roundtrip_gives_room_frame():
    """Simulator truth -> fake Motive packet -> room frame -> NED: equals the truth relative to the start."""
    yaw0 = math.radians(70)
    start = motive_to_zup(*truth_to_motive(1.0, 2.0, 0.0, 0.0, 0.0, yaw0))
    room = Room(GlobalFrame.from_samples([start]).origin, GlobalFrame.from_samples([start]).yaw,
                (-5, -5, 0), (5, 5, 3))
    n, e, d, r, p, y = 1.0 + 0.3, 2.0 + 0.4, -0.6, math.radians(3), math.radians(-4), yaw0 + math.radians(20)
    q, R = room.to_room(*motive_to_zup(*truth_to_motive(n, e, d, r, p, y)))
    c, s = math.cos(yaw0), math.sin(yaw0)                                   # NED offset turned into the start heading
    assert room_to_ned(q) == pytest.approx([c * 0.3 + s * 0.4, -s * 0.3 + c * 0.4, -0.6], abs=1e-9)
    roll, pitch, yaw = room_R_to_ned_rpy(R)
    assert (math.degrees(roll), math.degrees(pitch), math.degrees(yaw)) == pytest.approx((3, -4, 20), abs=1e-6)


def test_feed_rate_limits_vision():
    sent = []
    room = Room((0, 0, 0), 0.0, (-1, -1, 0), (1, 1, 1))
    feed = MocapFeed(7, room, lambda t, q, R: sent.append(q), vision_hz=50)
    for _ in range(20):                                                    # 20 samples in a burst
        feed.on_rigid_body(7, (0.1, 0.2, 0.3), (0, 0, 0, 1))
    feed.on_rigid_body(8, (0.1, 0.2, 0.3), (0, 0, 0, 1))                   # other body: ignored
    assert feed.count == 20 and len(sent) == 1                             # at most one per 20 ms
    assert sent[0] == pytest.approx([0.1, -0.3, 0.2])                       # Motive (X, Y up, Z) -> room


def test_points_are_motive_global_cm():
    assert parse_point("100,60,-50") == pytest.approx([1.0, 0.5, 0.6])    # X, Y up, Z -> z-up metres
    room = Room((0, 0, 0), 0.0, (0, 0, 0.1), (4.0, 3.0, 2.5))              # floor at Y = 10 cm
    bad = check_points(room, {"A": parse_point("100,30,-50")}, 0.3, 0.3, 0.3)
    assert len(bad) == 1 and "above the floor" in bad[0]                   # only 20 cm above the floor
