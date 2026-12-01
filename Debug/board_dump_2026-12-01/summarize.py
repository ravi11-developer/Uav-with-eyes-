"""One-screen summary of every ArduCopter DataFlash log in a folder: duration, arming, modes,
messages/errors/events, throttle and motor range, altitude reached, battery, vibration, attitude.
Usage: python summarize.py logs/   (needs pymavlink)"""
import glob
import os
import re
import sys
from collections import defaultdict

from pymavlink import DFReader

MODES = {0: "Stabilize", 1: "Acro", 2: "AltHold", 3: "Auto", 4: "Guided", 5: "Loiter", 6: "RTL", 9: "Land", 16: "PosHold"}
WANT = {"MSG", "ERR", "EV", "ARM", "MODE", "RCIN", "RCOU", "CTUN", "BAT", "VIBE", "ATT", "GPS", "MAG", "POWR", "PM", "XKF4", "LAND"}


def summarize(path):
    log = DFReader.DFReader_binary(path, zero_time_base=True)
    r = defaultdict(list)
    t_end = 0
    while True:
        m = log.recv_msg()
        if m is None:
            break
        t_end = m._timestamp
        if m.get_type() in WANT:
            r[m.get_type()].append(m)
    print(f"\n################ {os.path.basename(path)}  ({os.path.getsize(path) / 1e6:.1f} MB, {t_end:.0f} s logged)")
    for t in ("MSG", "ERR", "EV", "ARM", "MODE"):
        for m in r[t]:
            d = m.to_dict()
            d.pop("mavpackettype", None)
            d.pop("TimeUS", None)
            if t == "MODE":
                d = f"{MODES.get(d['Mode'], d['Mode'])} (reason {d['Rsn']})"
            if t == "MSG":
                d = d["Message"]
            print(f"  {m._timestamp:7.1f} {t:4} {d}")
    arm = [m for m in r["ARM"] if m.ArmState]
    segs, start = [], None
    for m in r["ARM"]:
        if m.ArmState and start is None:
            start = m._timestamp
        elif not m.ArmState and start is not None:
            segs.append((start, m._timestamp))
            start = None
    if start is not None:
        segs.append((start, t_end))
    print(f"  armed segments: {[(round(a, 1), round(b, 1), round(b - a, 1)) for a, b in segs]}")

    def inseg(lst):
        return [m for m in lst if any(a <= m._timestamp <= b for a, b in segs)]

    ri, ro, ct, at = inseg(r["RCIN"]), inseg(r["RCOU"]), inseg(r["CTUN"]), inseg(r["ATT"])
    if ri:
        print(f"  RCIN armed: thr C3 {min(m.C3 for m in ri)}..{max(m.C3 for m in ri)}  "
              f"C5(kill) {sorted({m.C5 // 100 * 100 for m in ri})}  C6(mode) {sorted({m.C6 // 100 * 100 for m in ri})}")
    if ro:
        mins = [min(getattr(m, f"C{i}") for m in ro) for i in range(1, 5)]
        maxs = [max(getattr(m, f"C{i}") for m in ro) for i in range(1, 5)]
        print(f"  RCOU armed: min {mins} max {maxs}")
        at_min = sum(1 for m in ro if min(m.C1, m.C2, m.C3, m.C4) <= 1180 and max(m.C1, m.C2, m.C3, m.C4) > 1300)
        sat = sum(1 for m in ro if max(m.C1, m.C2, m.C3, m.C4) >= 1940)
        print(f"  RCOU samples with one motor at min while another >1300: {at_min}; with a motor >=1940: {sat}")
    if ct:
        print(f"  CTUN armed: ThO max {max(m.ThO for m in ct):.2f}  ThH {ct[-1].ThH:.2f}  "
              f"BAlt {min(m.BAlt for m in ct):.2f}..{max(m.BAlt for m in ct):.2f} m  "
              f"Alt(EKF) {min(m.Alt for m in ct):.2f}..{max(m.Alt for m in ct):.2f} m  "
              f"DAlt max {max(m.DAlt for m in ct):.2f}  CRt max {max(m.CRt for m in ct):.2f}")
    if at:
        print(f"  ATT armed: roll {min(m.Roll for m in at):.1f}..{max(m.Roll for m in at):.1f}  "
              f"pitch {min(m.Pitch for m in at):.1f}..{max(m.Pitch for m in at):.1f}  "
              f"yaw {at[0].Yaw:.0f}->{at[-1].Yaw:.0f}  |err| max roll {max(abs(m.Roll - m.DesRoll) for m in at):.1f} "
              f"pitch {max(abs(m.Pitch - m.DesPitch) for m in at):.1f}")
    b = r["BAT"]
    if b:
        print(f"  BAT: V {min(m.Volt for m in b):.2f}..{max(m.Volt for m in b):.2f}  "
              f"VoltR min {min(getattr(m, 'VoltR', 0) for m in b):.2f}  I max {max(m.Curr for m in b):.1f} A  "
              f"used {b[-1].CurrTot:.0f} mAh")
    v = inseg(r["VIBE"]) or r["VIBE"]
    if v:
        print(f"  VIBE max X {max(m.VibeX for m in v):.1f} Y {max(m.VibeY for m in v):.1f} Z {max(m.VibeZ for m in v):.1f}  "
              f"clip {v[-1].Clip:.0f}" if hasattr(v[-1], "Clip") else "")
    if r["POWR"]:
        p = r["POWR"]
        print(f"  POWR Vcc {min(m.Vcc for m in p):.2f}..{max(m.Vcc for m in p):.2f}")
    return r, segs


if __name__ == "__main__":
    files = sorted(glob.glob(os.path.join(sys.argv[1], "log_*.bin")), key=lambda p: int(re.findall(r"\d+", os.path.basename(p))[0]))
    if len(sys.argv) > 2:
        files = [f for f in files if int(re.findall(r"\d+", os.path.basename(f))[0]) in map(int, sys.argv[2:])]
    for f in files:
        try:
            summarize(f)
        except Exception as e:  # keep going on a damaged log
            print(f"{f}: ERROR {e}")
