import re, sys, numpy as np
t = open(sys.argv[1], errors="ignore").read()
p = [(int(a), int(b), int(m)) for a, b, m in re.findall(r"TIE tick (\d+) local (\d+) b -?\d+ ppb rms \d+ ns n \d+ missed (\d+)", t)]
tk, loc, miss = map(np.array, zip(*p))
x = tk * 15625.0 / 512.0           # controller us
d = loc - x                         # local - ctrl
print(f"pairs {len(tk)}, span {(x[-1]-x[0])/1e6:.0f} s, missed {miss[-1]}")
b, a = np.polyfit(x - x[0], d, 1)
r = d - (a + b * (x - x[0]))
print(f"whole run: rate {b*1e9:.1f} ppb, residual rms {r.std():.2f} us, max |r| {abs(r).max():.2f} us")
q = np.polyfit(x - x[0], d, 2); rq = d - np.polyval(q, x - x[0])
print(f"quadratic: rms {rq.std():.2f} us, max {abs(rq).max():.2f} us, rate change {2*q[0]*(x[-1]-x[0])*1e9:.2f} ppb over the run")
for N in (8, 16, 32, 64):
    errs, rates = [], []
    for i in range(N, len(tk) - 1):
        xs = x[i-N:i] - x[i-1]; ys = d[i-N:i]
        bb, aa = np.polyfit(xs, ys, 1)
        rates.append(bb)
        # predict the next pair (about 1 s ahead) and half-way (0.5 s)
        pred = aa + bb * (x[i] - x[i-1])
        errs.append(d[i] - pred)
    e = np.array(errs); rr = np.array(rates) * 1e9
    print(f"N={N:2d}: predict +1 s rms {e.std():.2f} us, max {abs(e).max():.2f} us, mean {e.mean():+.2f}; rate rms {rr.std():.1f} ppb, range {rr.min():.0f}..{rr.max():.0f}")
w = 60
loc_rates = [np.polyfit(x[i:i+w], d[i:i+w], 1)[0]*1e9 for i in range(0, len(x)-w, w)]
print("rate per 60 s (ppb):", " ".join(f"{v:.0f}" for v in loc_rates))
