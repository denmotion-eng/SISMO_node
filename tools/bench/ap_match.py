import re, sys, numpy as np
nl, rl = sys.argv[1], sys.argv[2]
node = {int(m[0]): (int(m[1]), int(m[2])) for m in re.findall(r"AP ev (\d+) anchor (\d+) mirror (\d+)", open(nl, errors="ignore").read())}
rx = {int(m[0]): int(m[1]) for m in re.findall(r"AP conn \d+ ev (\d+) anchor (\d+) local", open(rl, errors="ignore").read())}
ev = sorted(set(node) & set(rx))
print(f"node {len(node)}, receiver {len(rx)}, matched {len(ev)}, events {ev[0]}..{ev[-1]}")
t = np.array([rx[e] for e in ev], float); n = np.array([node[e][0] for e in ev], float)
off = t - n; x = (t - t[0]) / 1e6
a, b = np.polyfit(x, off, 1); r = off - (a * x + b)
print(f"span {x[-1]:.1f} s, slope {a:.3f} us/s = {a*1000:.1f} ppb... i.e. {a:.3f} ppm")
print(f"residual: rms {r.std():.2f} us, min {r.min():.2f}, max {r.max():.2f}, p99 |r| {np.percentile(abs(r),99):.2f}")
d = np.diff(off) / np.diff(x)
print(f"per-step rate: median {np.median(d):.3f} ppm, min {d.min():.3f}, max {d.max():.3f}")
# step between consecutive anchors on each side (event spacing 32 x interval)
print("rx anchor steps (us):", sorted(set(np.diff(t).astype(int)))[:6])
print("node anchor steps (us):", sorted(set(np.diff(n).astype(int)))[:6])
mm = np.array([node[e][1] - node[e][0] for e in node], float)
print(f"node mirror - anchor: min {mm.min():.0f} us, median {np.median(mm):.0f}, max {mm.max():.0f}")
# 2nd order check: quadratic fit improvement
q = np.polyfit(x, off, 2); rq = off - np.polyval(q, x)
print(f"quadratic term {q[0]*1e3:.4f} us/ks^2, rms {rq.std():.2f} us")
# rolling 30 s fit
w = 31
loc = [np.polyfit(x[i:i+w], off[i:i+w], 1)[0] for i in range(0, len(x)-w, w)]
print("slope per 30 s window (ppm):", " ".join(f"{v:.3f}" for v in loc))
