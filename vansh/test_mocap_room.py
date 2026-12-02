"""Checks of vansh/mocap_room.py (no Motive needed):  python3 -m pytest vansh -q"""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from mocap_relative import motive_to_zup, rot_z  # noqa: E402
from mocap_room import Room, from_motive, load_room, room_from_steps, save_room, to_motive  # noqa: E402

CORNER = np.array([1.0, -0.5, 0.08])          # z-up metres


def zero_samples(yaw=0.7):
    return [(CORNER, rot_z(yaw))] * 5          # the drone's heading must not matter


def test_motive_axes_round_trip():
    v = np.array([1.2, 0.6, -0.4])             # Motive X, Y (up), Z
    assert from_motive(v) == pytest.approx([1.2, 0.4, 0.6])
    assert to_motive(from_motive(v)) == pytest.approx(v)
    # the same relabelling the live data uses
    assert motive_to_zup(v, (0, 0, 0, 1))[0] == pytest.approx(from_motive(v))


def test_room_is_global_box_around_the_points():
    room, pts = room_from_steps(zero_samples(), CORNER + [3.5, 0.05, 0.02], CORNER + [3.45, 2.5, 0.0],
                                CORNER + [3.5, 2.5, 2.0])
    assert room.lo == pytest.approx(CORNER)                         # floor = the corner's height
    assert room.hi == pytest.approx(CORNER + [3.5, 2.5, 2.0])
    assert room.frame.yaw == 0.0 and room.frame.origin == pytest.approx([0, 0, 0])
    p = np.array([2.0, 1.0, 0.5])
    assert room.to_room(p) == pytest.approx(p)                       # global in, global out
    assert pts["corner_motive_m"] == pytest.approx(to_motive(CORNER))


def test_room_any_direction():
    room, _ = room_from_steps(zero_samples(), CORNER + [-2.0, 0, 0], CORNER + [-2.0, -1.5, 0],
                              CORNER + [-2.0, -1.5, 1.8])
    assert room.lo == pytest.approx(CORNER + [-2.0, -1.5, 0])
    assert room.hi == pytest.approx(CORNER + [0, 0, 1.8])


def test_contains_and_margins():
    room = Room((0, 0, 0), 0.0, (0, 0, 0), (3.5, 2.5, 2.0))
    assert room.contains((1.0, 1.0, 0.5), margin=0.3)
    assert room.contains((1.0, 1.0, 0.0), margin=0.3)                # the floor is never shrunk
    assert not room.contains((0.2, 1.0, 0.5), margin=0.3)            # inside, but within the side margin
    assert not room.contains((1.0, 1.0, 1.8), margin=0.3)            # too close to the ceiling
    assert room.contains((1.0, 1.0, 1.8), margin=0.3, top_margin=0.1)
    assert not room.contains((3.6, 1.0, 0.5))


def test_save_and_load(tmp_path):
    room, pts = room_from_steps(zero_samples(), CORNER + [3, 0, 0], CORNER + [3, 2, 0], CORNER + [3, 2, 2])
    f = tmp_path / "room.json"
    save_room(f, room, pts, 15)
    back = load_room(f)
    assert back.lo == pytest.approx(room.lo) and back.hi == pytest.approx(room.hi)
    assert back.to_room(np.array([1, 1, 1])) == pytest.approx([1, 1, 1])
