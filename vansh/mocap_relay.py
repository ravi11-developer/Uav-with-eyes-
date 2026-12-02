#!/usr/bin/env python3
"""Runs on the LAPTOP: passes Motive's rigid bodies on to the Raspberry Pi.

    Motive PC --LAN cable, NatNet--> laptop (this script) --Wi-Fi "Random", UDP--> Pi: mocap_relative.py --listen

Needed because the Motive PC has no Wi-Fi and the phone does not pass traffic between its USB-tethering side and its
hotspot side. The laptop is on both networks (cable to the Motive PC, Wi-Fi to the Pi).

Forwards every rigid body of every frame unchanged (Motive axes, metres, quaternion, tracking-valid flag); all frame
and cm conversion stays on the Pi.

    python3 vansh/mocap_relay.py --server 192.168.50.1 --multicast         # real Motive over the cable
    python3 vansh/mocap_relay.py --demo                                     # fake object, to test the Wi-Fi link
"""
from __future__ import annotations

import argparse
import os
import socket
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from mocap_relative import PACKET, PACKET_MAGIC, RELAY_PORT, local_ip_towards, start_demo, start_natnet  # noqa: E402

PI_FALLBACK_IP = "10.247.81.19"           # the Pi on Wi-Fi "Random" (2026-12-02)


def main():
    ap = argparse.ArgumentParser(description="Forward Motive rigid bodies from the laptop to the Pi over Wi-Fi.")
    ap.add_argument("--server", help="Motive PC's IP on the LAN cable (e.g. 192.168.50.1)")
    ap.add_argument("--client", help="this laptop's IP on the cable (default: found automatically)")
    ap.add_argument("--multicast", action="store_true", help="Motive Transmission Type = Multicast (default unicast)")
    ap.add_argument("--pi", default="raspberrypi.local", help="the Pi's address (default raspberrypi.local)")
    ap.add_argument("--port", type=int, default=RELAY_PORT, help=f"UDP port on the Pi (default {RELAY_PORT})")
    ap.add_argument("--copy-port", type=int, metavar="PORT",
                    help="also send every packet to this UDP port on the laptop itself (e.g. 5006)")
    ap.add_argument("--demo", action="store_true", help="no Motive: send a fake moving object (rigid body 1)")
    a = ap.parse_args()
    if bool(a.server) == a.demo:
        ap.error("give --server <Motive PC IP> or --demo")

    try:
        pi_ip = socket.gethostbyname(a.pi)
    except socket.gaierror:
        # raspberrypi.local (mDNS) is unreliable on the phone hotspot; fall back to the Pi's address on "Random"
        if a.pi != "raspberrypi.local":
            sys.exit(f"cannot find {a.pi}: give the Pi's IP with --pi")
        pi_ip = PI_FALLBACK_IP
        print(f"raspberrypi.local not found, using {pi_ip} (pass --pi <IP> if the Pi's address changed)")
    dest = (pi_ip, a.port)
    out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    lock = threading.Lock()
    stats = {"sent": 0, "lost": 0, "errors": 0}
    ids: set[int] = set()

    def forward(body_id, position, rotation, valid=True):
        try:
            pkt = PACKET.pack(PACKET_MAGIC, body_id, *position, *rotation, 1 if valid else 0)
            out.sendto(pkt, dest)
            if a.copy_port:
                out.sendto(pkt, ("127.0.0.1", a.copy_port))
            with lock:
                stats["sent"] += 1
                stats["lost"] += 0 if valid else 1
                ids.add(body_id)
        except OSError:
            with lock:
                stats["errors"] += 1

    natnet = None
    if a.demo:
        start_demo(forward, 1)
        print(f"DEMO: fake rigid body 1 -> Pi {pi_ip}:{a.port}")
    else:
        client = a.client or local_ip_towards(a.server)
        print(f"Motive PC {a.server} -> this laptop {client} ({'multicast' if a.multicast else 'unicast'}) "
              f"-> Pi {pi_ip}:{a.port}")
        natnet = start_natnet(a.server, client, a.multicast, forward)
    print("On the Pi run:  python3 vansh/mocap_relative.py --listen --id <Streaming ID>      (Ctrl+C here to stop)")

    try:
        prev, t_prev = 0, time.monotonic()
        while True:
            time.sleep(1.0)
            with lock:
                sent, lost, err, seen = stats["sent"], stats["lost"], stats["errors"], sorted(ids)
            now = time.monotonic()
            rate, prev, t_prev = (sent - prev) / (now - t_prev), sent, now
            if sent == 0:
                print("nothing from Motive yet: check the cable, the IPs and Motive's Data Streaming pane")
            else:
                print(f"forwarding {rate:5.0f} packets/s | rigid body IDs {seen} | not tracked {lost} | "
                      f"send errors {err}")
    except KeyboardInterrupt:
        pass
    finally:
        if natnet is not None:
            natnet.stop_threads = True
            sys.stdout.flush()
            os._exit(0)


if __name__ == "__main__":
    main()
