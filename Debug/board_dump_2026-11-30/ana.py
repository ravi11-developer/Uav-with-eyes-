"""Summarise ArduCopter take-off attempts in a .bin: per armed segment, a table every 0.25 s of
sticks (RCIN), motor outputs (RCOU), attitude vs desired (ATT), throttle (CTUN), vibration."""
import sys
from collections import defaultdict

from pymavlink import DFReader

path = sys.argv[1]
step = float(sys.argv[2]) if len(sys.argv) > 2 else 0.25
log = DFReader.DFReader_binary(path, zero_time_base=True)
want = {"RCIN", "RCOU", "ATT", "CTUN", "VIBE", "MODE", "MSG", "ERR", "EV", "ARM", "BAT", "POWR", "IMU", "PM"}
rows = defaultdict(list)
types = defaultdict(int)
while True:
    m = log.recv_msg()
    if m is None:
        break
    t = m.get_type()
    types[t] += 1
    if t in want:
        rows[t].append(m)

print("msgs:", {k: types[k] for k in sorted(types) if k in want})
for t in ("MSG", "ERR", "EV", "ARM", "MODE"):
    for m in rows[t]:
        d = m.to_dict()
        d.pop("mavpackettype", None)
        print(f"{m._timestamp:8.2f} {t} {d}")

# armed segments from ARM messages
segs, start = [], None
if rows["ARM"] and not rows["ARM"][0].ArmState and rows["ATT"]:
    start = rows["ATT"][0]._timestamp   # logging starts at arming (LOG_DISARMED 0): log begins armed
for m in rows["ARM"]:
    if m.ArmState and start is None:
        start = m._timestamp
    elif not m.ArmState and start is not None:
        segs.append((start, m._timestamp))
        start = None
if start is not None:
    segs.append((start, rows["ATT"][-1]._timestamp if rows["ATT"] else start + 60))
print("armed segments:", [(round(a, 1), round(b, 1)) for a, b in segs])


def at(lst, t):
    best = None
    for m in lst:
        if m._timestamp > t:
            break
        best = m
    return best


for a, b in segs:
    print(f"\n=== armed {a:.1f} -> {b:.1f} s ({b - a:.1f} s) ===")
    print("   t   | RCIN r   p   thr  y  | RCOU m1  m2  m3  m4 | mixR mixP mixY | Roll DesR | Pit DesP | Yaw  | ThI  ThO  | VibZ")
    t = a
    while t <= b + 0.01:
        ri, ro, at_, ct, vb = (at(rows[k], t) for k in ("RCIN", "RCOU", "ATT", "CTUN", "VIBE"))
        s = f"{t - a:6.2f} |"
        s += f" {ri.C1:4} {ri.C2:4} {ri.C3:4} {ri.C4:4} |" if ri else " - |"
        s += f" {ro.C1:4} {ro.C2:4} {ro.C3:4} {ro.C4:4} | {(ro.C2+ro.C3)-(ro.C1+ro.C4):4} {(ro.C1+ro.C3)-(ro.C2+ro.C4):4} {(ro.C1+ro.C2)-(ro.C3+ro.C4):4} |" if ro else " - |"
        s += f" {at_.Roll:5.1f} {at_.DesRoll:5.1f} | {at_.Pitch:5.1f} {at_.DesPitch:5.1f} | {at_.Yaw:4.0f} |" if at_ else " - |"
        s += f" {ct.ThI:4.2f} {ct.ThO:4.2f} |" if ct else " - |"
        s += f" {vb.VibeZ:4.1f}" if vb else " -"
        print(s)
        t += step
