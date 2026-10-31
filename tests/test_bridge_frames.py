"""Course frame in the MAVLink bridge: x along the heading at arming (review C1 finding)."""
import math

import pytest

from flight.bridge import MavlinkBridge


class FakeMav:
    def __init__(self):
        self.sent = []

    def set_position_target_local_ned_send(self, *a):
        self.sent.append(a)


def bridge_at(yaw0, origin, pos):
    b = MavlinkBridge.__new__(MavlinkBridge)          # no connection needed for frame maths
    import threading
    b._lock = threading.Lock()
    b.ground_truth = False
    b._origin, b._pos, b._yaw0, b._yaw0_pos, b._t_start = origin, pos, yaw0, yaw0, 0.0
    b.m = type("M", (), {"mav": FakeMav(), "target_system": 1, "target_component": 1})()
    return b


def test_position_rotated_into_course_frame():
    b = bridge_at(math.radians(90), (0, 0, 0), (0.0, 2.0, -0.3))   # facing east, moved 2 m east
    x, y, z = b.position_ned()
    assert (x, y, z) == pytest.approx((2.0, 0.0, -0.3), abs=1e-9)


def test_velocity_rotated_and_heading_held():
    b = bridge_at(math.radians(90), (0, 0, 0), (0, 0, 0))
    b.send_velocity_ned(0.2, 0.0, -0.1)
    a = b.m.mav.sent[-1]
    vn, ve, vd, yaw = a[8], a[9], a[10], a[14]   # (time, sys, comp, frame, mask, x, y, z, vx, vy, vz, ...)
    assert (vn, ve, vd) == pytest.approx((0.0, 0.2, -0.1), abs=1e-9)
    assert yaw == pytest.approx(math.radians(90))
