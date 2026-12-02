#!/usr/bin/env python3
"""Live position of an OptiTrack rigid body relative to a global 0,0,0 that you choose, in cm. Runs on the Pi.

    Motive PC (Motive Tracker 2.3, NatNet streaming) --Wi-Fi "Random"--> Raspberry Pi (this script)

Frames
  Motive world : Y up, X and Z flat on the floor, metres. Fixed by the lab's ground-plane calibration.
  global (ours): right-handed, z UP:  x = Motive X,  y = -Motive Z,  z = Motive Y.
                 Then shifted and turned so that 0,0,0 is the origin you choose and +x points where you choose.
                 Units: cm and degrees.
  body         : the rigid body's own axes. Motive fixes them when the rigid body is created: origin at the
                 centre of its markers, axes parallel to Motive's world axes at that moment.

Choosing the global 0,0,0 (--origin)
  start  : (default) the object itself. Its pose when the script starts, or when you press Enter, becomes
           0,0,0 and its nose (body +x) becomes global +x.
  ref    : a second rigid body (--ref-id) left lying on the floor marks 0,0,0 and +x, like a fixed origin marker.
  motive : Motive's own origin and axes (the grid centre), only converted to cm and z-up.
  here   : 0,0,0 = where the object is now (Enter = again), axes = Motive's GLOBAL axes (not turned to the
           object). Printed as Motive shows them: X, Y (up), Z in cm.
Only the HEADING of the origin is used. "Up" always comes from Motive's ground plane, so a slightly tilted
object at zeroing does not tilt the global axes.

Needs OptiTrack's NatNet SDK Python client (NatNetClient.py, DataDescriptions.py, MoCapData.py from the SDK's
samples/PythonClient/) copied into vansh/natnet/. See vansh/README.md.
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import socket
import struct
import sys
import threading
import time
from pathlib import Path

import numpy as np

NATNET_DIR = Path(__file__).resolve().parent / "natnet"

# Motive (X, Y up, Z)  ->  z-up (x, y, z) = (X, -Z, Y). A proper rotation (det +1), so handedness is kept.
C = np.array([[1.0, 0.0, 0.0],
              [0.0, 0.0, -1.0],
              [0.0, 1.0, 0.0]])


# ---------------------------------------------------------------- maths (tested in vansh/test_mocap_relative.py)
def quat_to_R(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) or 1.0
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def motive_to_zup(position, quat_xyzw) -> tuple[np.ndarray, np.ndarray]:
    """Motive position (m) + rigid-body quaternion -> z-up position (m) and body->world rotation matrix."""
    return C @ np.asarray(position, float), C @ quat_to_R(*quat_xyzw) @ C.T


def heading(R: np.ndarray) -> float:
    """Direction of the body's +x axis on the floor (rad, counter-clockwise from global +x seen from above)."""
    return math.atan2(R[1, 0], R[0, 0])


def rot_z(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def euler_zyx(R: np.ndarray) -> tuple[float, float, float]:
    """(yaw, pitch, roll) in rad. Yaw: turn left is +. Pitch: nose down is +. Roll: right side down is -."""
    yaw = math.atan2(R[1, 0], R[0, 0])
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    roll = math.atan2(R[2, 1], R[2, 2])
    return yaw, pitch, roll


class GlobalFrame:
    """Global 0,0,0 and +x direction, expressed in the z-up Motive frame (metres, rad)."""

    def __init__(self, origin=(0.0, 0.0, 0.0), yaw: float = 0.0):
        self.origin = np.asarray(origin, float)
        self.yaw = float(yaw)

    @classmethod
    def from_samples(cls, samples) -> "GlobalFrame":
        """Average of a list of (p, R) samples of the object held still: less noise than one sample."""
        p = np.mean([s[0] for s in samples], axis=0)
        yaws = [heading(s[1]) for s in samples]
        return cls(p, math.atan2(float(np.mean(np.sin(yaws))), float(np.mean(np.cos(yaws)))))

    def relative(self, p: np.ndarray, R: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """z-up Motive pose -> pose in the global frame (position in m)."""
        Rt = rot_z(self.yaw).T
        return Rt @ (p - self.origin), Rt @ R


# ---------------------------------------------------------------- live tracking
class Tracker:
    """Receives rigid bodies from NatNet (its own thread) and keeps the latest pose in the global frame."""

    def __init__(self, body_id: int, origin: str = "start", ref_id: int | None = None, zero_samples: int = 50,
                 sink=None):
        self.body_id = body_id
        self.mode = origin
        self.zero_id = ref_id if origin == "ref" else body_id
        self.zero_samples = zero_samples
        self.sink = sink                                   # called with (t, xyz_cm, ypr_deg) for every sample
        self.lock = threading.Lock()
        self.latest: dict[int, tuple[float, np.ndarray, np.ndarray]] = {}
        self.count = 0
        self.frame = GlobalFrame() if origin == "motive" else None
        self._zero_buf: list = []
        self._zeroing = origin != "motive"

    def request_zero(self) -> bool:
        if self.mode == "motive":
            return False
        with self.lock:
            self._zero_buf, self._zeroing = [], True
        return True

    def zero_progress(self) -> tuple[bool, int]:
        with self.lock:
            return self._zeroing, len(self._zero_buf)

    def on_rigid_body(self, body_id, position, rotation, valid: bool = True):
        if not valid or not any(position):                 # Motive cannot see the body (flag, or all zeros)
            return
        t = time.monotonic()
        p, R = motive_to_zup(position, rotation)
        with self.lock:
            self.latest[body_id] = (t, p, R)
            if self._zeroing and body_id == self.zero_id:
                self._zero_buf.append((p, R))
                if len(self._zero_buf) >= self.zero_samples:
                    self.frame = GlobalFrame.from_samples(self._zero_buf)
                    if self.mode == "here":                   # shift only: keep Motive's axes
                        self.frame = GlobalFrame(self.frame.origin, 0.0)
                    self._zero_buf, self._zeroing = [], False
            if body_id != self.body_id:
                return
            self.count += 1
            frame = self.frame
        if frame is not None and self.sink is not None:
            pr, Rr = frame.relative(p, R)
            self.sink(t, pr * 100.0, [math.degrees(a) for a in euler_zyx(Rr)])

    def current(self):
        """(age_s, xyz_cm, (yaw, pitch, roll)_deg), or None before the first sample / before zeroing."""
        with self.lock:
            s, frame = self.latest.get(self.body_id), self.frame
        if s is None or frame is None:
            return None
        t, p, R = s
        pr, Rr = frame.relative(p, R)
        return time.monotonic() - t, pr * 100.0, tuple(math.degrees(a) for a in euler_zyx(Rr))


# ---------------------------------------------------------------- relay link (laptop vansh/mocap_relay.py -> Pi)
# One UDP packet per rigid body per Motive frame: magic, Streaming ID, position (m, Motive axes),
# quaternion (qx, qy, qz, qw), tracking valid.
PACKET = struct.Struct("<4si7fB")
PACKET_MAGIC = b"MCR1"
RELAY_PORT = 5005


def start_listen(port: int, listener):
    """Receive the relay's packets (the Motive PC is not reachable from the Pi; the laptop forwards for it)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("", port))

    def run():
        while True:
            data, _ = s.recvfrom(256)
            if len(data) != PACKET.size or data[:4] != PACKET_MAGIC:
                continue
            _, body_id, *v, valid = PACKET.unpack(data)
            listener(body_id, v[0:3], v[3:7], bool(valid))
    threading.Thread(target=run, daemon=True).start()


# ---------------------------------------------------------------- NatNet
def local_ip_towards(server: str) -> str:
    """The Pi's own address on the network that reaches the Motive PC (no packet is sent)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((server, 1510))
        return s.getsockname()[0]
    finally:
        s.close()


def start_natnet(server: str, client: str, multicast: bool, listener):
    sys.path.insert(0, str(NATNET_DIR))
    try:
        import NatNetClient as natnet_module
        from NatNetClient import NatNetClient              # OptiTrack NatNet SDK, samples/PythonClient
    except ImportError:
        sys.exit(f"NatNetClient.py not found in {NATNET_DIR}. Copy it from the NatNet SDK (see vansh/README.md).")

    # SDK 4.1 prints "MoCap Frame: N" for every frame whatever the print level; drop just those lines.
    def quiet_print(*args, **kwargs):
        if not (args and isinstance(args[0], str) and args[0].startswith("MoCap Frame")):
            print(*args, **kwargs)
    natnet_module.print = quiet_print
    c = NatNetClient()
    if hasattr(c, "set_client_address"):                  # NatNet SDK 4.x
        c.set_client_address(client)
        c.set_server_address(server)
        c.set_use_multicast(multicast)
        if hasattr(c, "set_print_level"):
            c.set_print_level(0)                           # do not print every frame
        # The SDK's rigid_body_listener fires BEFORE the "tracking valid" flag is read, so it also passes on bodies
        # Motive has lost. Wrap the unpack step instead to get the flag (NatNet 2.6+, so Motive 2.3 sends it).
        if multicast and hasattr(NatNetClient, "_NatNetClient__create_data_socket"):
            # The SDK binds the multicast data socket to the client's own IP. That works on Windows, but on Linux
            # a socket bound to a unicast address never receives multicast datagrams. Bind to all addresses and
            # join the group on the cable's interface instead.
            def create_data_socket(self, port):
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
                s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                s.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                             socket.inet_aton(self.multicast_address) + socket.inet_aton(self.local_ip_address))
                s.bind(("", port))
                return s
            NatNetClient._NatNetClient__create_data_socket = create_data_socket
        unpack = getattr(NatNetClient, "_NatNetClient__unpack_rigid_body", None)
        if unpack is not None:
            def unpack_with_flag(self, data, major, minor, rb_num):
                offset, rb = unpack(self, data, major, minor, rb_num)
                if major != 0:                             # 0 = Motive's version not known yet: frame misparsed
                    listener(rb.id_num, rb.pos, rb.rot, rb.tracking_valid)
                return offset, rb
            NatNetClient._NatNetClient__unpack_rigid_body = unpack_with_flag
        else:
            c.rigid_body_listener = listener
        try:
            ok = c.run("d")                                # SDK 4.1+: thread option
        except TypeError:
            ok = c.run()                                   # SDK 4.0
    else:                                                  # NatNet SDK 3.x (multicast only)
        c.serverIPAddress = server
        c.localIPAddress = client
        c.rigidBodyListener = listener
        ok = c.run()
    if ok is False:
        sys.exit("NatNet client could not start: check --server, the network and Motive's Data Streaming pane.")
    return c


def start_demo(listener, body_id: int):
    """Fake Motive: the object drives a 20 cm circle 1 m from Motive's origin, nose along the path, at 100 Hz."""
    def run():
        t0 = time.monotonic()
        while True:
            a = 0.3 * (time.monotonic() - t0)
            X, Z = 1.0 + 0.2 * math.cos(a), 0.2 * math.sin(a)
            th = math.atan2(-math.cos(a), -math.sin(a))   # z-up heading of the velocity = turn about Motive +Y
            q = (0.0, math.sin(th / 2), 0.0, math.cos(th / 2))
            listener(body_id, (X, 0.05, Z), q)
            time.sleep(0.01)
    threading.Thread(target=run, daemon=True).start()


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description="Rigid-body position relative to your own 0,0,0, in cm.")
    ap.add_argument("--server", help="Motive PC's IP address (Data Streaming pane -> Local Interface)")
    ap.add_argument("--client", help="this Pi's IP address (default: found automatically)")
    ap.add_argument("--multicast", action="store_true", help="Motive Transmission Type = Multicast (default unicast)")
    ap.add_argument("--id", type=int, default=1, help="Streaming ID of the object's rigid body (default 1)")
    ap.add_argument("--origin", choices=["start", "ref", "motive", "here"], default="start",
                    help="what defines the global 0,0,0 and +x (default: the object at start / on Enter)")
    ap.add_argument("--ref-id", type=int, help="Streaming ID of the origin rigid body (with --origin ref)")
    ap.add_argument("--room", help="with --origin here: room.json from the box mapping; uses its saved 0,0,0 "
                    "(no zeroing) and shows inside / NEAR EDGE / OUTSIDE")
    ap.add_argument("--zero-samples", type=int, default=50, help="samples averaged when zeroing (default 50)")
    ap.add_argument("--hz", type=float, default=5.0, help="screen updates per second (default 5)")
    ap.add_argument("--csv", help="also save every sample to this CSV file")
    ap.add_argument("--listen", type=int, nargs="?", const=RELAY_PORT, metavar="PORT",
                    help=f"receive from the laptop relay (vansh/mocap_relay.py) on this UDP port "
                         f"(default {RELAY_PORT}) instead of from Motive directly")
    ap.add_argument("--demo", action="store_true", help="no Motive: fake moving object, to try the script")
    a = ap.parse_args()
    if a.origin == "ref" and a.ref_id is None:
        ap.error("--origin ref needs --ref-id")
    if sum([bool(a.server), a.demo, a.listen is not None]) != 1:
        ap.error("give exactly one of --server <Motive PC IP>, --listen (laptop relay) or --demo")

    sink, f = None, None
    if a.csv:
        f = open(a.csv, "w", newline="")
        w = csv.writer(f)
        w.writerow(["t_s", "x_cm", "y_cm", "z_cm", "yaw_deg", "pitch_deg", "roll_deg"])
        t_start = time.monotonic()

        def sink(t, xyz, ypr):
            w.writerow([f"{t - t_start:.4f}", *(f"{v:.2f}" for v in xyz), *(f"{v:.2f}" for v in ypr)])

    tr = Tracker(a.id, a.origin, a.ref_id, a.zero_samples, sink)
    box = None
    if a.room:
        import json
        d = json.loads(open(a.room).read())
        X, Y, Z = d["zero_motive_m"]
        tr.frame, tr._zeroing, tr.mode = GlobalFrame((X, -Z, Y), 0.0), False, "fixed"   # z-up, Motive axes
        a.origin = "here"
        box = d["box_rel_motive_cm"]                     # {"X": [lo, hi], "Y": [...], "Z": [...]}
        print(f"0,0,0 from {a.room}: Motive X {100 * X:.1f} Y {100 * Y:.1f} Z {100 * Z:.1f} cm. Box: "
              + ", ".join(f"{k} {v[0]:.0f}..{v[1]:.0f}" for k, v in box.items()) + " cm")
    natnet = None
    if a.demo:
        start_demo(tr.on_rigid_body, a.id)
        print("DEMO mode: fake object, no Motive.")
    elif a.listen is not None:
        start_listen(a.listen, tr.on_rigid_body)
        print(f"Listening for the laptop relay on UDP port {a.listen}, rigid body ID {a.id}")
    else:
        client = a.client or local_ip_towards(a.server)
        print(f"Motive PC {a.server} -> this Pi {client}, {'multicast' if a.multicast else 'unicast'}, "
              f"rigid body ID {a.id}")
        natnet = start_natnet(a.server, client, a.multicast, tr.on_rigid_body)

    if a.origin == "here":
        print("Axes = Motive's global X, Y (up), Z (cm), from the spot where the object was zeroed.")
    else:
        print("Global axes: x = forward, y = left, z = up (cm); yaw + = turned left.")
    if a.origin == "motive":
        print("0,0,0 = Motive's grid centre.")
    else:
        who = "the object" if a.origin in ("start", "here") else f"origin rigid body {a.ref_id}"
        print(f"0,0,0 = {who} now. Keep it still. Press Enter any time to set a new 0,0,0, q + Enter to quit.")

    quit_ev = threading.Event()

    def keys():
        for line in sys.stdin:
            if line.strip().lower() == "q":
                break
            if tr.mode != "fixed" and tr.request_zero():
                print(">> zeroing: hold still ...")
        quit_ev.set()
    threading.Thread(target=keys, daemon=True).start()

    last_n, last_t = 0, time.monotonic()
    try:
        while not quit_ev.wait(1.0 / a.hz):
            now = time.monotonic()
            n = tr.count
            rate, last_n, last_t = (n - last_n) / (now - last_t), n, now
            zeroing, k = tr.zero_progress()
            cur = tr.current()
            if not tr.latest:
                print(f"waiting for data from Motive ... (nothing received yet: check the network and "
                      f"Motive's Data Streaming pane)")
            elif zeroing:
                print(f"zeroing ... {k}/{a.zero_samples} samples   ({rate:.0f} Hz from Motive)")
            elif cur is None:
                print(f"waiting for rigid body {a.id} ... ({rate:.0f} Hz)")
            elif cur[0] > 0.5:
                print(f"rigid body {a.id} not seen for {cur[0]:.1f} s (hidden from the cameras?)")
            else:
                (x, y, z), (yaw, pitch, roll) = cur[1], cur[2]
                if a.origin == "here":
                    where = ""
                    if box:
                        gap = min(min(v - box[k][0], box[k][1] - v) for k, v in zip("XYZ", (x, z, -y)))
                        where = (" | OUTSIDE the box" if gap < 0 else f" | NEAR EDGE ({gap:.0f} cm)" if gap < 30
                                 else f" | inside ({gap:.0f} cm to the nearest side)")
                    print(f"X {x:8.2f}  Y(up) {z:8.2f}  Z {-y:8.2f} cm | yaw {yaw:7.1f} deg | {rate:4.0f} Hz{where}")
                    continue
                print(f"x {x:8.2f}  y {y:8.2f}  z {z:8.2f} cm | yaw {yaw:7.1f}  pitch {pitch:6.1f}  "
                      f"roll {roll:6.1f} deg | {rate:4.0f} Hz")
    except KeyboardInterrupt:
        pass
    finally:
        if f:
            f.close()
        if natnet is not None:
            # The SDK's receive threads are not daemons and its shutdown() can block forever in join() on Linux
            # (closing a socket does not wake a blocked recvfrom). Everything is saved, so leave directly.
            natnet.stop_threads = True
            sys.stdout.flush()
            os._exit(0)


if __name__ == "__main__":
    main()
