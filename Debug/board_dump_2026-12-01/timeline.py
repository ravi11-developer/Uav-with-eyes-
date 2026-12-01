"""Per-armed-segment table for AltHold take-off attempts: sticks, kill switch, throttle in/out, altitude target vs
EKF vs baro, climb rate, motors, attitude, vibration/clipping, battery.  Usage: python timeline.py log.bin [step_s]"""
import sys
from collections import defaultdict

from pymavlink import DFReader

path = sys.argv[1]
step = float(sys.argv[2]) if len(sys.argv) > 2 else 0.5
log = DFReader.DFReader_binary(path, zero_time_base=True)
want = {"RCIN", "RCOU", "ATT", "CTUN", "VIBE", "BAT", "ARM", "EV", "MODE", "RATE", "MSG"}
r = defaultdict(list)
t_end = 0
while True:
    m = log.recv_msg()
    if m is None:
        break
    t_end = m._timestamp
    if m.get_type() in want:
        r[m.get_type()].append(m)

segs, start = [], None
for m in r["ARM"]:
    if m.ArmState and start is None:
        start = m._timestamp
    elif not m.ArmState and start is not None:
        segs.append((start, m._timestamp))
        start = None
if start is not None:
    segs.append((start, t_end))

EVN = {10: "ARMED", 11: "DISARMED", 15: "AUTO_ARMED", 17: "LAND_MAYBE", 18: "LAND_COMPLETE", 28: "NOT_LANDED(takeoff)",
       54: "E-STOP", 55: "E-STOP_CLEARED", 56: "INTERLOCK_OFF", 57: "INTERLOCK_ON", 60: "EKF_ALT_RESET"}
idx = {k: 0 for k in r}


def at(k, t):
    lst = r[k]
    i = idx.get(k, 0)
    while i + 1 < len(lst) and lst[i + 1]._timestamp <= t:
        i += 1
    idx[k] = i
    return lst[i] if lst and lst[i]._timestamp <= t + step else None


for n, (a, b) in enumerate(segs, 1):
    for k in idx:
        idx[k] = 0
    print(f"\n=== attempt {n}: armed {a:.1f} -> {b:.1f} s ({b - a:.1f} s)")
    for m in r["EV"] + r["ARM"] + r["MSG"]:
        if a - 0.5 <= m._timestamp <= b + 0.5:
            d = EVN.get(m.Id, m.Id) if m.get_type() == "EV" else (
                f"ARM state {m.ArmState} method {m.Method}" if m.get_type() == "ARM" else m.Message)
            print(f"   {m._timestamp - a:6.2f}  {d}")
    print("    t  | thr  kill | ThI  ThO | DAlt  Alt  BAlt  CRt | m1   m2   m3   m4  | Roll  Pit | VibZ clip | Volt  Amp")
    t = a
    while t <= b + 0.01:
        ri, ro, at_, ct, vb, bt = (at(k, t) for k in ("RCIN", "RCOU", "ATT", "CTUN", "VIBE", "BAT"))
        s = f"{t - a:6.1f} |"
        s += f" {ri.C3:4} {ri.C5:4} |" if ri else "   -    - |"
        s += f" {ct.ThI:4.2f} {ct.ThO:4.2f} | {ct.DAlt:5.2f} {ct.Alt:5.2f} {ct.BAlt:5.2f} {ct.CRt:5.2f} |" if ct else " - |"
        s += f" {ro.C1:4} {ro.C2:4} {ro.C3:4} {ro.C4:4} |" if ro else " - |"
        s += f" {at_.Roll:5.1f} {at_.Pitch:5.1f} |" if at_ else " - |"
        s += f" {vb.VibeZ:4.1f} {vb.Clip:4d} |" if vb else " - |"
        s += f" {bt.Volt:5.2f} {bt.Curr:5.1f}" if bt else " -"
        print(s)
        t += step
