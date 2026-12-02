#!/usr/bin/env python3
"""Measure the flying room with the drone itself (runs on the Pi or the laptop, wherever the mocap arrives).

    1. CORNER   put the drone on the floor in one corner of the flying area
    2. FORWARD  carry it along one side to the next corner
    3. LEFT     carry it across to the far corner
    4. UP       lift it to the highest point it may fly

ALL coordinates are in Motive's GLOBAL frame, exactly the axes Motive shows: X, Y (up), Z, in cm, from Motive's
origin (the ground-plane calibration square). Nothing is relative to the drone. The room is the box, aligned with
Motive's X and Z axes, around the four points: X and Z from their min to their max, Y (height) from the floor
(step 1) to step 4. It is saved to vansh/room.json, then the live position is shown in global coordinates.
It stays valid as long as Motive's ground plane is not re-calibrated. vansh/mocap_nav.py flies inside it.

    python3 vansh/mocap_room.py --listen --id 15            # data from the laptop relay (lab set-up)
    python3 vansh/mocap_room.py --listen --id 15 --show     # only show the position in the saved room
    python3 vansh/mocap_room.py --demo                      # fake drone, to try the steps
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from mocap_relative import (RELAY_PORT, GlobalFrame, euler_zyx, local_ip_towards, motive_to_zup,  # noqa: E402
                            rot_z, start_listen, start_natnet)

ROOM_FILE = Path(__file__).resolve().parent / "room.json"
STEPS = [("CORNER", "put the drone on the floor in one corner of the flying area"),
         ("FORWARD", "carry it along one side to the next corner"),
         ("LEFT", "carry it across to the far corner"),
         ("UP", "lift it UP to the highest point it may fly")]


# Internally positions are z-up metres (x = Motive X, y = -Motive Z, z = Motive Y), a pure relabelling of
# Motive's global axes (no offset, no turn). Everything shown to / typed by the user is Motive's X, Y, Z in cm.
def to_motive(q) -> np.ndarray:
    """z-up metres -> Motive global (X, Y up, Z) metres."""
    return np.array([q[0], q[2], -q[1]], float)


def from_motive(v) -> np.ndarray:
    """Motive global (X, Y up, Z) metres -> z-up metres."""
    return np.array([v[0], -v[2], v[1]], float)


# ---------------------------------------------------------------- the room (pure maths, no I/O)
class Room:
    """Frame (origin + heading in Motive's z-up frame; the GLOBAL frame = origin 0, heading 0) and the box it may
    fly in (that frame, z-up metres)."""

    def __init__(self, origin, yaw: float, lo, hi):
        self.frame = GlobalFrame(origin, yaw)
        self.lo = np.asarray(lo, float)
        self.hi = np.asarray(hi, float)

    @property
    def size(self) -> np.ndarray:
        return self.hi - self.lo

    def to_room(self, p, R=None):
        """Motive z-up pose -> room frame: position (m), or (position, rotation) when R is given."""
        if R is None:
            return rot_z(self.frame.yaw).T @ (np.asarray(p, float) - self.frame.origin)
        return self.frame.relative(np.asarray(p, float), R)

    def from_room(self, q) -> np.ndarray:
        return self.frame.origin + rot_z(self.frame.yaw) @ np.asarray(q, float)

    def contains(self, q, margin: float = 0.0, top_margin: float | None = None) -> bool:
        """Inside the box shrunk by `margin` at the sides and `top_margin` (default: margin) under the ceiling.
        The floor side is never shrunk (the drone takes off and lands there)."""
        top = margin if top_margin is None else top_margin
        q = np.asarray(q, float)
        return bool(np.all(q[:2] >= self.lo[:2] + margin) and np.all(q[:2] <= self.hi[:2] - margin)
                    and q[2] >= self.lo[2] - 1e-9 and q[2] <= self.hi[2] - top)

    def to_dict(self) -> dict:
        return {"origin_m": self.frame.origin.tolist(), "yaw_rad": self.frame.yaw,
                "lo_m": self.lo.tolist(), "hi_m": self.hi.tolist()}

    @classmethod
    def from_dict(cls, d: dict) -> "Room":
        return cls(d["origin_m"], d["yaw_rad"], d["lo_m"], d["hi_m"])


def room_from_steps(zero_samples, forward_p, left_p, up_p) -> tuple[Room, dict]:
    """zero_samples: (p, R) of the drone held still in the first corner (Motive z-up). The other three: Motive
    z-up positions (m) of the other steps. Returns the room in the GLOBAL frame (no offset, no turn) and the four
    measured points (Motive X, Y, Z metres)."""
    c = np.mean([np.asarray(s[0], float) for s in zero_samples], axis=0)
    P = np.array([c, forward_p, left_p, up_p], float)
    lo = np.array([P[:, 0].min(), P[:, 1].min(), c[2]])
    hi = np.array([P[:, 0].max(), P[:, 1].max(), max(c[2], float(P[3, 2]))])
    names = ("corner", "forward", "left", "up")
    return Room((0, 0, 0), 0.0, lo, hi), {f"{n}_motive_m": to_motive(p).tolist() for n, p in zip(names, P)}


# Shown / typed coordinates are Motive's axes measured from this point (Motive metres). Zero unless the room file
# has a marked 0,0,0 ("zero_motive_m"), which load_room() sets.
DISPLAY_ZERO = np.zeros(3)


def disp(q) -> np.ndarray:
    """z-up global metres -> shown Motive (X, Y up, Z) metres from DISPLAY_ZERO."""
    return to_motive(q) - DISPLAY_ZERO


def user_point(v_m) -> np.ndarray:
    """Typed Motive (X, Y up, Z) metres from DISPLAY_ZERO -> z-up global metres."""
    return from_motive(np.asarray(v_m, float) + DISPLAY_ZERO)


def room_str(room: Room) -> str:
    """The box in Motive's axes, cm."""
    a, b = disp(room.lo), disp(room.hi)
    return (f"X {100 * a[0]:.0f} .. {100 * b[0]:.0f}, Y (height) {100 * a[1]:.0f} .. {100 * b[1]:.0f}, "
            f"Z {100 * b[2]:.0f} .. {100 * a[2]:.0f} cm")


def save_room(path: Path, room: Room, points: dict, body_id: int):
    data = {"room": room.to_dict(), "measured_in_room_m": points, "rigid_body_id": body_id,
            "frame": "global (Motive's origin and axes); room lo/hi stored z-up: x=X, y=-Z, z=Y (m)",
            "created": time.strftime("%Y-%m-%d %H:%M:%S")}
    path.write_text(json.dumps(data, indent=2) + "\n")


def load_room(path: Path = ROOM_FILE) -> Room:
    d = json.loads(Path(path).read_text())
    if "zero_motive_m" in d:
        DISPLAY_ZERO[:] = d["zero_motive_m"]
    return Room.from_dict(d["room"])


# ---------------------------------------------------------------- live data
class Poses:
    """Latest pose of one rigid body (Motive z-up), plus on-demand averaging."""

    def __init__(self, body_id: int):
        self.body_id = body_id
        self.lock = threading.Lock()
        self.latest = None                                 # (t, p, R)
        self._buf = None

    def on_rigid_body(self, body_id, position, rotation, valid: bool = True):
        if body_id != self.body_id or not valid or not any(position):
            return
        p, R = motive_to_zup(position, rotation)
        with self.lock:
            self.latest = (time.monotonic(), p, R)
            if self._buf is not None:
                self._buf.append((p, R))

    def collect(self, n: int, timeout: float = 5.0):
        """The next n samples [(p, R)], or None if they don't arrive in time (drone hidden)."""
        with self.lock:
            self._buf = []
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            with self.lock:
                if len(self._buf) >= n:
                    out, self._buf = self._buf[:n], None
                    return out
            time.sleep(0.01)
        with self.lock:
            self._buf = None
        return None

    def current(self):
        with self.lock:
            return None if self.latest is None else (time.monotonic() - self.latest[0], *self.latest[1:])


def start_demo_room(listener, body_id: int, state: dict):
    """Fake drone (Motive Y-up): starts 1 m from Motive's origin, nose turned 30 deg; after each step it sits at
    the next point of a 3.5 x 2.5 x 2.0 m room. 2 mm noise."""
    yaw = math.radians(30)
    start = np.array([1.0, -0.5, 0.08])
    pts = [np.zeros(3), np.array([3.5, 0.05, 0.02]), np.array([3.45, 2.5, 0.0]), np.array([3.5, 2.5, 2.0])]
    rng = np.random.default_rng(0)
    q = (0.0, math.sin(yaw / 2), 0.0, math.cos(yaw / 2))   # turn about Motive +Y (up)

    def run():
        while True:
            p = start + rot_z(yaw) @ pts[min(state["k"], 3)] + rng.normal(0, 0.002, 3)
            listener(body_id, (p[0], p[2], -p[1]), q)       # z-up -> Motive (X, Y up, Z)
            time.sleep(0.01)
    threading.Thread(target=run, daemon=True).start()


def fmt_cm(q) -> str:
    """z-up metres -> 'X .. Y .. Z .. cm' in Motive's global axes."""
    return "  ".join(f"{n} {100 * x:7.1f}" for n, x in zip("XYZ", disp(q))) + " cm"


def start_source(a, listener, demo_state=None):
    """Start the mocap input chosen on the command line; returns the NatNet client (or None)."""
    if getattr(a, "demo", False):
        start_demo_room(listener, a.id, demo_state if demo_state is not None else {"k": 0})
        print("DEMO: fake drone in a 3.5 x 2.5 x 2.0 m room (it moves to the next point after each step).")
    elif a.listen is not None:
        start_listen(a.listen, listener)
        print(f"Listening for the laptop relay on UDP port {a.listen}, rigid body ID {a.id}")
    else:
        return start_natnet(a.server, a.client or local_ip_towards(a.server), a.multicast, listener)
    return None


def add_source_args(ap):
    ap.add_argument("--server", help="Motive PC's IP (receive NatNet directly, e.g. on the laptop: 10.42.0.81)")
    ap.add_argument("--client", help="this machine's IP towards the Motive PC (default: found automatically)")
    ap.add_argument("--multicast", action="store_true", help="Motive Transmission Type = Multicast")
    ap.add_argument("--listen", type=int, nargs="?", const=RELAY_PORT, metavar="PORT",
                    help=f"receive from the laptop relay on this UDP port (default {RELAY_PORT})")
    ap.add_argument("--id", type=int, default=1, help="Streaming ID of the drone's rigid body")


# ---------------------------------------------------------------- command line
def main():
    ap = argparse.ArgumentParser(description="Measure the flying room with the drone: zero, forward, left, up.")
    add_source_args(ap)
    ap.add_argument("--demo", action="store_true", help="no Motive: fake drone")
    ap.add_argument("--file", default=str(ROOM_FILE), help=f"where to save the room (default {ROOM_FILE.name})")
    ap.add_argument("--samples", type=int, default=120, help="samples averaged per step (default 120, ~1 s)")
    ap.add_argument("--margin", type=float, default=30.0, help="side/ceiling margin shown live, cm (default 30)")
    ap.add_argument("--show", action="store_true", help="don't measure: show the position in the saved room")
    a = ap.parse_args()
    if sum([bool(a.server), a.demo, a.listen is not None]) != 1:
        ap.error("give exactly one of --server <Motive PC IP>, --listen (laptop relay) or --demo")
    path = Path(a.file)

    poses = Poses(a.id)
    demo_state = {"k": 0}
    natnet = start_source(a, poses.on_rigid_body, demo_state)

    def leave(code=0):
        sys.stdout.flush()
        if natnet is not None:
            natnet.stop_threads = True
            os._exit(code)                                 # the NatNet SDK's threads would keep Python alive
        sys.exit(code)

    t0 = time.monotonic()
    while poses.current() is None:
        if time.monotonic() - t0 > 10:
            print(f"No data for rigid body {a.id} after 10 s: check the relay, the Streaming ID and that Motive "
                  f"sees the markers.")
            leave(1)
        time.sleep(0.1)

    if a.show:
        if not path.exists():
            print(f"{path} not found: measure the room first (run without --show).")
            leave(1)
        room = load_room(path)
    else:
        room = measure(poses, a, path, demo_state)
        if room is None:
            leave(1)

    m = a.margin / 100.0
    s = room.size
    print(f"\nRoom {room_str(room)}.")
    print("Live position, Motive global X, Y (up), Z (Ctrl+C to stop):")
    try:
        while True:
            cur = poses.current()
            if cur is None or cur[0] > 0.5:
                print(f"rigid body {a.id} not seen (hidden from the cameras?)")
            else:
                q, Rr = room.to_room(cur[1], cur[2])
                yaw = math.degrees(euler_zyx(Rr)[0])          # about Motive's Y (up); 0 = nose to +X
                where = ("inside" if room.contains(q, m) else "NEAR EDGE" if room.contains(q) else "OUTSIDE")
                print(f"{fmt_cm(q)} | yaw {yaw:6.1f} deg | {where}")
            time.sleep(0.5)
    except KeyboardInterrupt:
        leave(0)


def measure(poses: Poses, a, path: Path, demo_state: dict):
    print("\nFour steps. At each one hold the drone still and press Enter (it averages ~1 s of mocap).")
    print("Type r + Enter to redo the previous step, q + Enter to quit.\n")
    got: list = []
    while len(got) < 4:
        name, what = STEPS[len(got)]
        try:
            line = input(f"Step {len(got) + 1} {name}: {what}, then press Enter ... ").strip().lower()
        except EOFError:
            return None
        if line == "q":
            return None
        if line == "r":
            if got:
                got.pop()
                demo_state["k"] = len(got)
                print(f"   step {len(got) + 1} deleted, do it again")
            continue
        samples = poses.collect(a.samples)
        if samples is None:
            print("   not enough data (is the drone hidden from the cameras?): try again")
            continue
        P = np.array([s[0] for s in samples])
        spread = float(np.linalg.norm(P.std(axis=0)))
        if spread > 0.005:
            print(f"   !! it moved during the measurement ({100 * spread:.1f} cm): hold it still and press Enter "
                  f"again")
            continue
        got.append(samples)
        demo_state["k"] = len(got)
        print(f"   at {fmt_cm(P.mean(axis=0))}")

    room, pts = room_from_steps(got[0], *(np.array([s[0] for s in g]).mean(axis=0) for g in got[1:]))
    s = room.size
    print(f"\nRoom (Motive global): {room_str(room)}")
    print(f"   = {100 * s[0]:.0f} cm along X, {100 * s[1]:.0f} cm along Z, {100 * s[2]:.0f} cm high")
    c, f = np.array(pts["corner_motive_m"]), np.array(pts["forward_motive_m"])
    d = np.abs(f - c)
    if min(d[0], d[2]) > 0.3:
        print("Note: the side you walked along is not parallel to Motive's X or Z axis, so the box (always "
              "along X and Z) is bigger than the area you walked. Check the numbers above.")
    if min(s) < 0.5:
        print("!! One side is shorter than 50 cm: redo the steps (run again).")
    save_room(path, room, pts, a.id)
    print(f"Saved to {path}")
    return room


if __name__ == "__main__":
    main()
