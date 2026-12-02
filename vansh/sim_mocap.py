"""Fake Motive for ArduCopter SITL: the simulator's true pose, sent as Motive rigid-body packets (Y-up, metres,
quaternion), so vansh/mocap_nav.py runs exactly the same code path as with the real lab.

Motive's world is placed at an arbitrary spot and angle relative to the simulator's north (MOTIVE_TURN_DEG,
MOTIVE_OFFSET_M), like a real lab, where Motive's axes have nothing to do with north. 1 mm noise, 15 ms delay.
"""
from __future__ import annotations

import math
import threading
import time
from collections import deque

import numpy as np

from mocap_relative import C, rot_z

MOTIVE_TURN_DEG = 35.0                       # Motive's z-up x axis, measured from north towards west
MOTIVE_OFFSET_M = np.array([0.8, -1.2, 0.0])
M_PER_DEG = 111_320.0


def R_to_quat(R: np.ndarray) -> tuple[float, float, float, float]:
    """Rotation matrix -> quaternion (qx, qy, qz, qw)."""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s
    i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return q[0], q[1], q[2], q[3]


def R_ned_from_euler(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw),
                              math.sin(yaw))
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx


T_FLIP = np.diag([1.0, -1.0, -1.0])           # NED <-> north-west-up, and FRD <-> FLU body axes


def truth_to_motive(n: float, e: float, d: float, roll: float, pitch: float, yaw: float):
    """Simulator truth (NED position, FRD attitude) -> Motive packet (position X, Y up, Z; quaternion)."""
    turn = rot_z(math.radians(MOTIVE_TURN_DEG))
    p_w = turn @ np.array([n, -e, -d]) + MOTIVE_OFFSET_M             # Motive world, z-up
    R_w = turn @ (T_FLIP @ R_ned_from_euler(roll, pitch, yaw) @ T_FLIP)
    R_m = C.T @ R_w @ C                                               # z-up -> Motive's Y-up axes
    return (float(p_w[0]), float(p_w[2]), float(-p_w[1])), R_to_quat(R_m)


def start_sim_mocap(bridge, listener, body_id: int = 1, rate_hz: float = 100.0, latency_s: float = 0.015,
                    noise_m: float = 0.001, seed: int = 0):
    """Read the bridge's SIM_STATE truth and feed it to `listener` like the NatNet / relay input does."""
    from flight.bridge import ORIGIN_ALT_MM, ORIGIN_LAT_E7, ORIGIN_LON_E7
    lat0, lon0, alt0 = ORIGIN_LAT_E7 * 1e-7, ORIGIN_LON_E7 * 1e-7, ORIGIN_ALT_MM * 1e-3
    rng = np.random.default_rng(seed)
    q: deque = deque()
    stop = threading.Event()

    def run():
        period = 1.0 / rate_hz
        nxt = time.monotonic()
        while not stop.is_set():
            with bridge._lock:
                tr, yaw, rp = bridge._truth, bridge._truth_yaw, bridge._truth_rp
            now = time.monotonic()
            if tr is not None and yaw is not None:
                n = (tr[0] - lat0) * M_PER_DEG + rng.normal(0, noise_m)
                e = (tr[1] - lon0) * M_PER_DEG * math.cos(math.radians(lat0)) + rng.normal(0, noise_m)
                d = -(tr[2] - alt0) + rng.normal(0, noise_m)
                q.append((now, *truth_to_motive(n, e, d, rp[0], rp[1], yaw)))
            while q and q[0][0] <= now - latency_s:
                _, pos, quat = q.popleft()
                listener(body_id, pos, quat, True)
            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))
    threading.Thread(target=run, daemon=True).start()
    return stop
