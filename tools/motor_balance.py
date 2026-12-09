"""Per-flight motor balance analysis for a quad-X ArduPilot DataFlash log."""
import sys, numpy as np
from pymavlink import mavutil
path = sys.argv[1]
mlog = mavutil.mavlink_connection(path)
D = {k: [] for k in ['RCOU','ATT','VIBE','BAT','ERR','MSG','MODE','EV','RATE','CTUN','MOTB','POWR','BARO']}
while True:
    m = mlog.recv_match(type=list(D))
    if m is None: break
    D[m.get_type()].append(m)
for k in ['MSG','ERR','EV','MODE']:
    for m in D[k]:
        d = m.to_dict(); d.pop('mavpackettype',None)
        print(k, round(m.TimeUS/1e6,1), {a:b for a,b in d.items() if a!='TimeUS'})
r = D['RCOU']
if not r: print("no RCOU"); sys.exit()
t = np.array([m.TimeUS for m in r])/1e6
C = np.array([[m.C1,m.C2,m.C3,m.C4] for m in r], float)
fly = (C.min(1) > 1250)   # all motors clearly spinning above idle -> airborne-ish
print(f"\nRCOU samples {len(t)}, flying(all>1250) {fly.sum()}  span {t[0]:.0f}-{t[-1]:.0f}s")
if fly.sum() < 20: sys.exit()
# segments
idx = np.where(fly)[0]; segs=[]; s=idx[0]; p=idx[0]
for i in idx[1:]:
    if t[i]-t[p] > 2: segs.append((s,p)); s=i
    p=i
segs.append((s,p))
names = ['M1 FR(ccw)','M2 RL(ccw)','M3 FL(cw)','M4 RR(cw)']
for a,b in segs:
    if t[b]-t[a] < 3: continue
    c = C[a:b+1]; c = c[(c.min(1)>1250)]
    mean = c.mean(0); avg = mean.mean()
    print(f"\n== flight {t[a]:.0f}-{t[b]:.0f}s ({t[b]-t[a]:.0f}s)  mean PWM {avg:.0f}")
    for n,v,mx in zip(names, mean, c.max(0)):
        print(f"  {n:12s} mean {v:6.0f}  ({v-avg:+5.0f})  max {mx:.0f}  %time at >=1880: {(c[:,names.index(n)]>=1880).mean()*100:4.1f}")
    print(f"  front(M1+M3)-rear(M2+M4): {mean[0]+mean[2]-mean[1]-mean[3]:+.0f}   right(M1+M4)-left(M2+M3): {mean[0]+mean[3]-mean[1]-mean[2]:+.0f}   ccw(M1+M2)-cw(M3+M4): {mean[0]+mean[1]-mean[2]-mean[3]:+.0f}")
    ta = np.array([m.TimeUS for m in D['ATT']])/1e6; sel=(ta>=t[a])&(ta<=t[b])
    if sel.any():
        A = np.array([[m.DesRoll,m.Roll,m.DesPitch,m.Pitch,m.DesYaw,m.Yaw] for m in D['ATT']])[sel]
        er = A[:,0]-A[:,1]; ep=A[:,2]-A[:,3]
        print(f"  roll  des mean {A[:,0].mean():+.1f}  act {A[:,1].mean():+.1f}  err rms {np.sqrt((er**2).mean()):.1f} max {abs(er).max():.1f} deg")
        print(f"  pitch des mean {A[:,2].mean():+.1f}  act {A[:,3].mean():+.1f}  err rms {np.sqrt((ep**2).mean()):.1f} max {abs(ep).max():.1f} deg")
    tv = np.array([m.TimeUS for m in D['VIBE']])/1e6; sel=(tv>=t[a])&(tv<=t[b])
    if sel.any():
        V = np.array([[m.VibeX,m.VibeY,m.VibeZ,m.Clip] for m in D['VIBE'] ])[sel]
        print(f"  vibe X/Y/Z mean {V[:,0].mean():.1f}/{V[:,1].mean():.1f}/{V[:,2].mean():.1f}  max {V[:,:3].max(0).round(1)}  clips +{V[-1,3]-V[0,3]:.0f}")
    tb = np.array([m.TimeUS for m in D['BAT']])/1e6; sel=(tb>=t[a])&(tb<=t[b])
    if sel.any():
        B = np.array([[m.Volt,m.Curr] for m in D['BAT']])[sel]
        print(f"  batt V {B[0,0]:.2f}->{B[-1,0]:.2f} min {B[:,0].min():.2f}   curr mean {B[:,1].mean():.1f} max {B[:,1].max():.1f} A")
    tm = np.array([m.TimeUS for m in D['MOTB']])/1e6 if D['MOTB'] else np.array([]); 
    if len(tm):
        sel=(tm>=t[a])&(tm<=t[b])
        M=np.array([[m.ThLimit,m.ThrAvMx,m.ThrOut] for m in D['MOTB']])[sel]
        if len(M): print(f"  MOTB ThLimit mean {M[:,0].mean():.2f} ThrOut mean {M[:,2].mean():.2f}")
