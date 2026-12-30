"""TS-6: pair the receiver's and the node's PULSE lines, error per phase.

usage: wire_check.py rx.log node.log bench.txt
error = node UTC of the edge - receiver UTC of the edge (us)
"""
import re
import statistics
import sys

ANSI = re.compile(rb"\x1b\[[0-9;]*[A-Za-z]")
RX = re.compile(r"PULSE (\d+) tick (\d+) local (-?\d+) frac (\d+) ns utc (-?\d+) on (\d)")
ND = re.compile(r"PULSE (\d+) local (-?\d+) utc (-?\d+) synced (\d) state (\d) since (\d+)")


def lines(path):
    return ANSI.sub(b"", open(path, "rb").read()).decode("ascii", "replace").splitlines()


rx = []
for ln in lines(sys.argv[1]):
    m = RX.search(ln)
    if m and m.group(6) == "1":
        rx.append(int(m.group(5)) + int(m.group(4)) / 1000.0)
nd = []
for ln in lines(sys.argv[2]):
    m = ND.search(ln)
    if m and m.group(4) == "1":
        nd.append((int(m.group(3)), int(m.group(5)), int(m.group(6))))
phases = []
for ln in open(sys.argv[3], encoding="utf-8", errors="replace"):
    if ln.startswith("PHASE "):
        _, name, t0, t1 = ln.split()
        phases.append((name, int(t0), int(t1)))

rx.sort()
pairs = []  # (receiver utc, error us, node state, ms since beacon)
j = 0
for t_n, st, since in nd:
    while j + 1 < len(rx) and abs(rx[j + 1] - t_n) < abs(rx[j] - t_n):
        j += 1
    if rx and abs(rx[j] - t_n) < 400000:
        pairs.append((rx[j], t_n - rx[j], st, since))
print(f"receiver edges {len(rx)}, node edges (synced) {len(nd)}, paired {len(pairs)}")


def stats(name, sel):
    if not sel:
        print(f"{name:10s} no pairs")
        return
    e = [p[1] for p in sel]
    rms = (sum(x * x for x in e) / len(e)) ** 0.5
    worst = max(e, key=abs)
    print(f"{name:10s} n {len(e):5d}  mean {statistics.mean(e):8.2f}  rms {rms:8.2f}  "
          f"sd {statistics.pstdev(e):7.2f}  worst {worst:8.2f} us  "
          f"locked {sum(1 for p in sel if p[2] == 2)}/{len(sel)}")


for name, t0, t1 in phases:
    stats(name, [p for p in pairs if t0 <= p[0] < t1])
hold = [p for name, t0, t1 in phases if name == "holdover"
        for p in pairs if t0 <= p[0] < t1]
if hold:
    print("holdover drift (s since the last beacon : error us):")
    for p in hold[:: max(1, len(hold) // 12)]:
        print(f"  {p[3] / 1000:7.1f} s : {p[1]:8.2f}")
