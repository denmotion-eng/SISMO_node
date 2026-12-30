"""Bench test of the receiver clock (R6), PC clock posing as GPS (test only).

Checks the command rules, then runs the loop on real USB for --minutes and
prints the offsets (USB delay scatter) and the rate the loop finds (receiver
crystal against the PC's performance counter).
"""
import argparse
from pathlib import Path
import statistics
import struct
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))  # sismo_dl
import sismo_dl as dl  # noqa: E402

GOOD_Q = bytes([3, 9, 0x1F]) + struct.pack("<I", 50)   # 3D, 9 SV, all flags, 50 ns
NO_Q = bytes([0, 0, 0]) + struct.pack("<I", 0)

PERF0 = time.perf_counter_ns()
WALL0 = time.time_ns() // 1000


def pc_us() -> int:
    return WALL0 + (time.perf_counter_ns() - PERF0) // 1000


def raw(rx, cmd_id: int, seq: int, payload: bytes, timeout=2.0):
    rx._write(dl.build_request(cmd_id, seq, payload))
    for f in rx.frames(timeout):
        if f.id == cmd_id and f.seq == seq:
            return f
    raise RuntimeError(f"no answer to 0x{cmd_id:02x} seq {seq}")


class Rx:
    def __init__(self, rx):
        self.rx = rx
        self.seq = 0

    def next(self) -> int:
        self.seq = (self.seq + 1) & 0xFF
        return self.seq

    def set_time(self, mode: int, q: bytes = GOOD_Q, seq=None):
        seq = self.next() if seq is None else seq
        utc = pc_us()
        f = raw(self.rx, 0x85, seq, struct.pack("<qB", utc, mode) + q)
        if f.status == 0:
            off, applied, gq = struct.unpack("<iBB", f.payload)
            return f.status, off, applied, gq
        return f.status, None, None, None

    def get_time(self) -> dict:
        f = raw(self.rx, 0x86, self.next(), b"")
        assert f.status == 0, f.status
        k = ("now_us state source hold ms_since_gps last_off max_off rate "
             "quality good_run").split()
        return dict(zip(k, struct.unpack("<qBBBIiiiBB", f.payload)))


def check(name, cond):
    print(("ok   " if cond else "FAIL ") + name)
    return cond


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--minutes", type=float, default=10.0)
    a = ap.parse_args()

    r = Rx(dl.Receiver(None, dl.ADDR_RECEIVER))
    g = r.get_time()
    check(f"not set at start ({g})", g["state"] == 0 and g["ms_since_gps"] == 0xFFFFFFFF)
    f = raw(r.rx, 0x85, r.next(), b"\x00" * 9)
    check("old 9-byte R_SET_TIME: BAD_LENGTH", f.status == 0x02)
    st, *_ = r.set_time(3)
    check("mode 3: BAD_PARAM", st == 0x03)
    st, *_ = r.set_time(0)
    check("mode 0 at once: GPS_NOT_READY (0x25)", st == 0x25)

    # Retry: the same seq gets the stored response, not run again.
    s = r.next()
    a1 = r.set_time(1, seq=s)
    time.sleep(0.3)
    a2 = r.set_time(1, seq=s)
    check(f"retry gets the same response {a1} {a2}", a1 == a2)
    g = r.get_time()
    check(f"good run counts once per seq: {g['good_run']}", g["good_run"] == 2)

    # Not usable resets the run.
    r.set_time(1, NO_Q)
    check("not usable resets the good run", r.get_time()["good_run"] == 0)

    for _ in range(11):
        r.set_time(1)
        time.sleep(1.0)
    st, off, applied, gq = r.set_time(0)
    check(f"mode 0 after 11 good: OK, applied {applied}, quality {gq}", st == 0 and applied == 1)
    t_step = time.monotonic()

    offs, rates, states = [], [], []
    lock_s = None
    last_state = None
    end = t_step + a.minutes * 60.0
    n = 0
    while time.monotonic() < end:
        t_next = t_step + (n + 1) * 1.0
        time.sleep(max(0.0, t_next - time.monotonic()))
        n += 1
        st, off, applied, gq = r.set_time(1)
        offs.append((time.monotonic() - t_step, off, applied))
        if n % 5 == 0:
            g = r.get_time()
            el = time.monotonic() - t_step
            rates.append((el, g["rate"]))
            states.append((el, g["state"]))
            if g["state"] != last_state:
                print(f"  t={el:6.1f} s  state {g['state']} hold 0x{g['hold']:02x} "
                      f"rate {g['rate']} ppb  last offset {g['last_off']} us", flush=True)
                last_state = g["state"]
            if g["state"] == 2 and lock_s is None:
                lock_s = el
        if n % 60 == 0:
            g = r.get_time()
            print(f"  t={n:5d} s  state {g['state']}  rate {g['rate']} ppb  "
                  f"last offset {g['last_off']} us", flush=True)

    print(f"lock after the step: {lock_s} s")
    relocks = sum(1 for i in range(1, len(states)) if states[i - 1][1] == 2 and states[i][1] == 1)
    print(f"re-locks: {relocks}")
    for lo, hi in ((0, 60), (60, 180), (180, 1e9)):
        o = [x[1] for x in offs if lo <= x[0] < hi]
        if o:
            o.sort()
            print(f"offset {lo:>4}-{hi if hi < 1e8 else 'end'} s: n {len(o)}, min {o[0]}, "
                  f"median {statistics.median(o)}, p95 {o[int(0.95 * (len(o) - 1))]}, max {o[-1]} us")
    tr = [x for x in rates if x[0] >= 180]
    if tr:
        v = [x[1] for x in tr]
        print(f"rate in track: mean {statistics.mean(v):.0f} ppb, min {min(v)}, max {max(v)}")
    late = [x for x in offs if x[0] >= 180]
    if len(late) > 60:
        # Error drift over the run in track: lower envelope at the start and the end.
        k = 60
        a0 = min(x[1] for x in late[:k])
        a1 = min(x[1] for x in late[-k:])
        dt = late[-1][0] - late[0][0]
        print(f"envelope moved {a1 - a0} us over {dt:.0f} s in track "
              f"({(a1 - a0) / dt * 1000:.0f} ppb average rate error)")

    # Host clock mode, then GPS sample measured only.
    st, off, applied, gq = r.set_time(2, NO_Q)
    g = r.get_time()
    check(f"mode 2: OK, free-running, source host ({g['state']}, {g['source']})",
          st == 0 and g["state"] == 4 and g["source"] == 2)
    st, off, applied, gq = r.set_time(1)
    check(f"GPS sample while free-running: measured, applied {applied}, offset {off}",
          st == 0 and applied == 0)
    f = dl.build_request(0x8E, r.next(), b"")
    r.rx._write(f)
    print("R_REBOOT sent (back to not set)")


if __name__ == "__main__":
    main()
