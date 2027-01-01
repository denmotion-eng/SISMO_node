"""Wire measurement TS-6 (node step 9d), PC clock posing as GPS (test only).

Phases, each printed with its PC UTC span (the receiver's UTC follows the PC
clock to well under a millisecond, enough to cut the logs into phases):
  lock     receiver set, node acquires and locks
  track    locked, --track minutes
  download a 60 s session recorded, then downloaded --downloads times
  holdover node taken off the receiver's list: no beacons, --hold minutes
  relock   list emptied again, the node reconnects and locks
"""
import argparse
from pathlib import Path
import struct
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))  # sismo_dl
import sismo_dl as dl  # noqa: E402

GOOD_Q = bytes([3, 9, 0x1F]) + struct.pack("<I", 50)
PERF0 = time.perf_counter_ns()
WALL0 = time.time_ns() // 1000
T0 = time.monotonic()
NODE = 1


def pc_us() -> int:
    return WALL0 + (time.perf_counter_ns() - PERF0) // 1000


def log(msg: str) -> None:
    print(f"[{time.monotonic() - T0:7.1f} s] {msg}", flush=True)


def phase(name: str, t0: int, t1: int) -> None:
    print(f"PHASE {name} {t0} {t1}", flush=True)


class Bench:
    def __init__(self):
        self.r = dl.Receiver(None, dl.ADDR_RECEIVER)

    def rx_req(self, cmd_id: int, payload: bytes) -> dl.Frame:
        self.r.addr = dl.ADDR_RECEIVER
        self.r.seq = (self.r.seq + 1) & 0xFF
        self.r._write(dl.build_request(cmd_id, self.r.seq, payload))
        for f in self.r.frames(2.0):
            if f.id == cmd_id and f.seq == self.r.seq:
                return f
        raise RuntimeError(f"no answer to 0x{cmd_id:02x}")

    def set_time(self, mode: int) -> int:
        return self.rx_req(0x85, struct.pack("<qB", pc_us(), mode) + GOOD_Q).status

    def node(self, name: str, payload: bytes = b"") -> dl.Frame:
        self.r.addr = NODE
        try:
            return self.r.request(name, payload, ok_only=False)
        finally:
            self.r.addr = dl.ADDR_RECEIVER

    def node_state(self) -> int:
        return struct.unpack_from("<qBiI", self.node("GET_TIME").payload)[1]

    def ready(self) -> bool:
        st = dl.receiver_status(self.r)
        return any(n["node_id"] == NODE and n["link_state"] == 2 for n in st["nodes"])

    def tick(self, secs: float, until=None, every=2):
        """GPS samples once a second; until(): checked every `every` s."""
        end = time.monotonic() + secs
        n = 0
        while time.monotonic() < end:
            time.sleep(1.0)
            self.set_time(1)
            n += 1
            if until is not None and n % every == 0 and until():
                return True
        return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--track", type=float, default=30.0, help="minutes")
    ap.add_argument("--hold", type=float, default=5.0, help="minutes")
    ap.add_argument("--downloads", type=int, default=5)
    ap.add_argument("--free-hold", action="store_true",
                    help="no GPS samples during holdover: the receiver free-runs "
                         "on its crystal, so the error is the node's own drift")
    a = ap.parse_args()
    b = Bench()
    if not b.tick(30, until=b.ready):
        raise SystemExit("node not ready")

    t0 = pc_us()
    for _ in range(11):
        b.set_time(1)
        time.sleep(1.0)
    log(f"receiver set from the PC clock (status {b.set_time(0)})")
    ok = b.tick(300, until=lambda: b.node_state() == 2)
    log("node locked" if ok else "node never locked")
    t1 = pc_us()
    phase("lock", t0, t1)

    b.tick(a.track * 60.0)
    t2 = pc_us()
    phase("track", t1, t2)
    log(f"track done ({a.track:.0f} min)")

    if a.downloads > 0:
        download_phase(b, a)

    b.r.addr = dl.ADDR_RECEIVER
    b.r.receiver_request("R_SET_NODES", bytes([1, 2]))
    log("node 1 off the list: beacons stop"
        + (", GPS samples stop: receiver free-running" if a.free_hold else ""))
    t5 = pc_us()
    if a.free_hold:
        end = time.monotonic() + a.hold * 60.0
        while time.monotonic() < end:
            time.sleep(1.0)
    else:
        b.tick(a.hold * 60.0)
    t6 = pc_us()
    phase("holdover", t5, t6)
    b.r.receiver_request("R_SET_NODES", bytes([0]))
    log("list emptied: node 1 may connect again")
    ok = b.tick(300, until=lambda: b.ready() and b.node_state() == 2)
    log("node locked again" if ok else "node did not lock again")
    b.tick(60.0)
    t7 = pc_us()
    phase("relock", t6, t7)
    b.r.close()


def download_phase(b, a):
    f = b.node("REC_START", dl.rec_start_payload(0, 60, b"9d-wire", 0))
    sid = struct.unpack("<I", f.payload[:4])[0] if f.status == 0 else None
    log(f"REC_START: {dl.STATUS.get(f.status, f.status)}, session {sid}")
    b.tick(65.0)
    t3 = pc_us()
    for i in range(a.downloads):
        b.r.addr = NODE
        blocks = {}
        got, reason, secs = dl.read_blocks(b.r, 0, sid, 0, 0xFFFFFFFF, blocks)
        b.r.addr = dl.ADDR_RECEIVER
        log(f"download {i + 1}: {got} blocks in {secs:.1f} s ({reason})")
        b.set_time(1)
    t4 = pc_us()
    phase("download", t3, t4)


if __name__ == "__main__":
    main()
