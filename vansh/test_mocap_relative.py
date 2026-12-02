"""Checks of vansh/mocap_relative.py's frame maths (no Motive needed):  python3 -m pytest vansh -q"""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from mocap_relative import GlobalFrame, Tracker, euler_zyx, motive_to_zup  # noqa: E402

I = (0.0, 0.0, 0.0, 1.0)


def q_about_motive_y(deg):
    """Quaternion of a turn about Motive's up axis (+Y)."""
    h = math.radians(deg) / 2
    return 0.0, math.sin(h), 0.0, math.cos(h)


def rel(frame, pos, q=I):
    p, R = motive_to_zup(pos, q)
    pr, Rr = frame.relative(p, R)
    return pr * 100.0, [math.degrees(a) for a in euler_zyx(Rr)]


def test_axes_motive_to_zup():
    f = GlobalFrame()
    assert rel(f, (0.1, 0, 0))[0] == pytest.approx([10, 0, 0])      # Motive +X -> x (forward)
    assert rel(f, (0, 0, 0.1))[0] == pytest.approx([0, -10, 0])     # Motive +Z -> -y
    assert rel(f, (0, 0.1, 0))[0] == pytest.approx([0, 0, 10])      # Motive +Y (up) -> z (up)


def test_turn_left_is_positive_yaw():
    # +90 deg about Motive +Y takes the body's +X to Motive -Z, which is global +y (left): a left turn
    _, (yaw, pitch, roll) = rel(GlobalFrame(), (0, 0, 0), q_about_motive_y(90))
    assert (yaw, pitch, roll) == pytest.approx((90, 0, 0), abs=1e-9)


def test_origin_at_object_and_its_heading():
    # object zeroed 1 m along Motive X, turned 90 deg left: its nose (global +x) is Motive -Z
    f = GlobalFrame.from_samples([motive_to_zup((1.0, 0.0, 0.0), q_about_motive_y(90))] * 5)
    assert rel(f, (1.0, 0.0, 0.0), q_about_motive_y(90))[0] == pytest.approx([0, 0, 0], abs=1e-9)
    # moved 10 cm toward Motive -Z = straight ahead of where its nose pointed at zeroing
    xyz, ypr = rel(f, (1.0, 0.0, -0.1), q_about_motive_y(90))
    assert xyz == pytest.approx([10, 0, 0], abs=1e-9)
    assert ypr == pytest.approx([0, 0, 0], abs=1e-9)
    # moved 10 cm toward Motive +X = to its right = global -y; lifted 5 cm = +z
    assert rel(f, (1.1, 0.05, 0.0), q_about_motive_y(90))[0] == pytest.approx([0, -10, 5], abs=1e-9)


def test_tilted_zero_does_not_tilt_global_frame():
    # object 10 deg nose-down at zeroing: "up" must still be Motive's up
    h = math.radians(-10) / 2                                       # about Motive +Z (= global -y)
    f = GlobalFrame.from_samples([motive_to_zup((0, 0, 0), (0.0, 0.0, math.sin(h), math.cos(h)))])
    assert rel(f, (0, 0.2, 0))[0] == pytest.approx([0, 0, 20], abs=1e-9)


def test_tracker_zeroes_then_reports_cm():
    got = []
    tr = Tracker(1, "start", zero_samples=3, sink=lambda t, xyz, ypr: got.append(xyz))
    assert tr.current() is None
    for _ in range(3):
        tr.on_rigid_body(1, (0.5, 0.0, 0.5), I)
    tr.on_rigid_body(1, (0.6, 0.0, 0.5), I)                         # 10 cm along Motive X
    age, xyz, _ = tr.current()
    assert xyz == pytest.approx([10, 0, 0])
    assert got[-1] == pytest.approx([10, 0, 0])
    tr.on_rigid_body(1, (0.0, 0.0, 0.0), I)                         # untracked: ignored
    tr.on_rigid_body(1, (0.9, 0.0, 0.5), I, False)                  # tracking_valid False: ignored
    assert tr.current()[1] == pytest.approx([10, 0, 0])
    tr.request_zero()                                               # Enter: new 0,0,0 here
    for _ in range(3):
        tr.on_rigid_body(1, (0.6, 0.0, 0.5), I)
    assert tr.current()[1] == pytest.approx([0, 0, 0], abs=1e-9)


def test_tracker_ref_body_defines_origin():
    tr = Tracker(1, "ref", ref_id=2, zero_samples=2)
    for _ in range(2):
        tr.on_rigid_body(2, (1.0, 0.0, 1.0), I)
    tr.on_rigid_body(1, (1.25, 0.1, 1.0), I)
    assert tr.current()[1] == pytest.approx([25, 0, 10])


def test_relay_packet_roundtrip():
    import socket
    import time
    from mocap_relative import PACKET, PACKET_MAGIC, start_listen
    got = []
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    start_listen(port, lambda *a: got.append(a))
    out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    out.sendto(PACKET.pack(PACKET_MAGIC, 3, 0.5, 0.25, -1.0, 0.0, 0.0, 0.0, 1.0, 0), ("127.0.0.1", port))
    out.sendto(b"junk", ("127.0.0.1", port))
    t0 = time.time()
    while not got and time.time() - t0 < 2:
        time.sleep(0.01)
    assert len(got) == 1
    body_id, pos, rot, valid = got[0]
    assert body_id == 3 and pos == pytest.approx([0.5, 0.25, -1.0]) and rot == pytest.approx([0, 0, 0, 1])
    assert valid is False
