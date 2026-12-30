import re, sys, numpy as np
t = open(sys.argv[1], errors="ignore").read()
r = [tuple(int(v, 0) for v in m) for m in re.findall(
    r"BCN seq (\d+) ev (\d+) central (\d+) node (-?\d+) age (-?\d+) epoch (\d+) flags (0x[0-9a-f]+) boot (0x[0-9a-f]+) unmatched (\d+)", t)]
seq, ev, cen, node, age, ep, fl, boot, unm = map(np.array, zip(*r))
print(f"beacons {len(seq)}, seq {seq[0]}..{seq[-1]}, gaps {int(seq[-1]-seq[0]+1-len(seq))}, unmatched {unm[-1]}, epochs {set(ep)}, flags {set(fl)}, boot {hex(boot[0])}")
ok = age >= 0
print(f"delivery age (node now - its anchor): min {age[ok].min()/1000:.1f} ms, median {np.median(age[ok])/1000:.1f} ms, max {age[ok].max()/1000:.1f} ms")
x = node[ok].astype(float); d = cen[ok].astype(float) - x
xs = (x - x[0]) / 1e6
b, a = np.polyfit(xs, d, 1); res = d - (a + b * xs)
print(f"offset central - node: rate {b:.3f} us/s ({b:.3f} ppm), residual rms {res.std():.2f} us, max {abs(res).max():.2f} us")
q = np.polyfit(xs, d, 2); rq = d - np.polyval(q, xs)
print(f"quadratic: rms {rq.std():.2f} us, max {abs(rq).max():.2f} us")
for N in (16,):
    e = []
    for i in range(N, len(x)):
        bb, aa = np.polyfit(xs[i-N:i] - xs[i-1], d[i-N:i], 1)
        e.append(d[i] - (aa + bb * (xs[i] - xs[i-1])))
    e = np.array(e)
    print(f"16-pair fit predicting the next beacon: rms {e.std():.2f} us, max {abs(e).max():.2f} us")
