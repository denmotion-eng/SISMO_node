"""Holdover drift from a wire run: node UTC minus receiver UTC of each edge
against the time since the last beacon, line and quadratic fit.

usage: hold_fit.py RX_LOG NODE_LOG T0 T1   (holdover PHASE span, PC UTC us)
"""
import re,sys,numpy as np
A=re.compile(rb"\x1b\[[0-9;]*[A-Za-z]")
def L(p): return A.sub(b"",open(p,"rb").read()).decode("ascii","replace")
rx=sorted(int(m[1])+int(m[0])/1000 for m in re.findall(r"frac (\d+) ns utc (-?\d+) on 1",L(sys.argv[1])))
nd=[(int(a),int(b)) for a,b in re.findall(r"utc (-?\d+) synced 1 state \d since (\d+)",L(sys.argv[2]))]
t0,t1=int(sys.argv[3]),int(sys.argv[4]); rx=np.array(rx)
pts=[]
for u,s in nd:
    j=np.argmin(abs(rx-u))
    if t0<=rx[j]<t1 and abs(rx[j]-u)<4e5: pts.append((s/1000,u-rx[j]))
x,e=map(np.array,zip(*pts))
b,a=np.polyfit(x,e,1); r=e-(a+b*x); q=np.polyfit(x,e,2)
print(f"n {len(x)}, linear: {b*1e3:.1f} ns/s = {b:.4f} ppm, start {a:.1f} us, residual rms {r.std():.2f} us; quadratic rate change {2*q[0]*(x[-1]-x[0]):.4f} ppm over {x[-1]-x[0]:.0f} s")
for T in (60,300,600): print(f"  error at {T} s: fit {a+b*T:.1f} us")
