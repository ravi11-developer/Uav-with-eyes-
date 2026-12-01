"""No-mocap position source: drone x, y, yaw from the ArUco markers; TF-Luna frame parser and simulator."""
import math

import numpy as np
import pytest

from clearance_sources import load_config
from clearance_sources.aruco import ArucoSource
from clearance_sources.fake_terrain import Terrain
from flight.marker_position import MarkerPositionSource, drone_pose_from_frame, load_marker_map
from flight.tfluna import MIN_RANGE_M, SimTFLuna, parse_frames
from sim.marker_camera import SimMarkerCamera


class Clock:
    t = 0.0

    def __call__(self):
        return self.t


class FakeVehicle:
    def __init__(self):
        self.sent = []

    def send_vision_position(self, x, y, z, yaw, t, **_):
        self.sent.append((x, y, yaw, t))


def _source(cfg, terrain, pose):
    clk = Clock()
    cam = SimMarkerCamera(cfg, terrain, pose_fn=lambda: pose, latency_s=0.0, pixel_noise_px=0.3, miss_rate=0.0,
                          seed=4, clock=clk)
    return ArucoSource(cfg, camera=cam, clock=clk), cam, clk


@pytest.mark.parametrize("pose", [
    (0.40, 0.00, -0.10, 0.0, 0.0, 0.0),                                   # 10 cm over the floor, on the line
    (1.23, 0.06, -0.22, 0.0, 0.0, math.radians(8)),                       # off the line, yawed right
    (2.05, -0.05, -0.30, math.radians(3), math.radians(-4), math.radians(-5)),   # tilted (moving)
])
def test_marker_position_matches_the_true_pose(pose):
    cfg = load_config("10cm")
    src, cam, _ = _source(cfg, "course", pose)
    veh = FakeVehicle()
    pos = MarkerPositionSource(cfg, veh, src, markers=cam.markers)
    pos.start()
    for _ in range(3):
        src.update(pose[3:5] + (0.0,), pose[:3])
    x, y, yaw, _ = veh.sent[-1]
    assert abs(x - pose[0]) < 0.02 and abs(y - pose[1]) < 0.02
    assert abs(math.degrees(yaw - pose[5])) < 1.5
    assert pos.stats()["pos_markers_used_mean"] >= 3


def test_no_marker_no_message():
    cfg = load_config("10cm")
    src, cam, _ = _source(cfg, "flat", (0.4, 0.0, -0.1, 0, 0, 0))
    veh = FakeVehicle()
    pos = MarkerPositionSource(cfg, veh, src, markers=[])          # empty map: nothing known
    pos.start()
    src.update((0, 0, 0), (0.4, 0.0, -0.1))
    assert veh.sent == [] and pos.no_marker_frames == 1


def test_outlier_marker_is_ignored():
    """One marker glued 15 cm away from where the map says: the median of the others wins."""
    cfg = load_config("10cm")
    pose = (0.8, 0.0, -0.20, 0, 0, 0)
    src, cam, _ = _source(cfg, "flat", pose)
    src.update((0, 0, 0), pose[:3])
    frame = src.last_frame
    good = {m.id: (m.x, -m.y) for m in cam.markers}
    bad = dict(good)
    seen = [p.id for p in frame.poses]
    bad[seen[0]] = (good[seen[0]][0] + 0.15, good[seen[0]][1])
    x, y, _, n = drone_pose_from_frame(frame, bad, frame.cam_offset)
    assert abs(x - pose[0]) < 0.02 and n == len(seen) - 1


def test_real_course_map_template_loads():
    m = load_marker_map()
    assert len(m) == 30 and m[0][0] > 0.1 and all(abs(y) < 1e-9 for _, y in m.values())


def test_tfluna_frame_parser():
    def frame(dist_cm, amp):
        f = bytes([0x59, 0x59, dist_cm & 0xFF, dist_cm >> 8, amp & 0xFF, amp >> 8, 0x10, 0x09])
        return f + bytes([sum(f) & 0xFF])
    buf = bytearray(b"\x00\x13" + frame(35, 500) + frame(36, 50) + frame(12, 900) + frame(40, 400)[:5])
    out = parse_frames(buf)
    assert out[0] == (0.35, 500)
    assert math.isnan(out[1][0]) and math.isnan(out[2][0])      # weak signal; below the 0.2 m minimum
    assert len(out) == 3 and len(buf) == 5                       # the partial frame waits for more bytes


def test_sim_tfluna_is_blind_below_its_minimum_range():
    tf = SimTFLuna(Terrain.named("flat"), seed=1)
    assert math.isnan(tf.read((0.0, 0.0, -0.05)))                # 15 cm from the lens: below 0.2 m
    d = [tf.read((0.0, 0.0, -0.30)) for _ in range(200)]
    assert all(v >= MIN_RANGE_M for v in d) and abs(np.mean(d) - 0.40) < 0.05
