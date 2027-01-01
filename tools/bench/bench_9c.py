"""Bench of node step 9c through the receiver (PC clock posing as GPS, test only).

1. Node not synced: REC_START (flags 0) -> NOT_SYNCED.
2. Receiver set from the PC clock; node GET_TIME polled every 2 s: when it
   acquires and locks.
3. Locked: a 20 s session with flags 0 -> OK (synced).
4. Receiver rebooted: beacons stop; the node holds, "locked" clears at 60 s.
5. Receiver set again (new boot_id): the node drops and locks again.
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


def el() -> float:
    return time.monotonic() - T0


def log(msg: str) -> None:
    print(f"[{el():7.1f} s] {msg}", flush=True)


class Bench:
    def __init__(self):
        self.open()

    def open(self):
        for _ in range(60):
            try:
                self.r = dl.Receiver(None, dl.ADDR_RECEIVER)
                return
            except (Exception, SystemExit):
                time.sleep(1.0)
        raise SystemExit("receiver port not back")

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

    def node_time(self):
        t_req = pc_us()
        f = self.node("GET_TIME")
        t_rsp = pc_us()
        now, st, corr, since = struct.unpack_from("<qBiI", f.payload)
        return {"state": st, "corr": corr, "since": since,
                "vs_pc_ms": (now - (t_req + t_rsp) // 2) / 1000.0}

    def wait_node_ready(self, timeout=30.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                st = dl.receiver_status(self.r)
                if any(n["node_id"] == NODE and n["link_state"] == 2
                       for n in st["nodes"]):
                    return True
            except Exception:
                pass
            time.sleep(0.5)
        return False

    def gps_on(self):
        for _ in range(11):
            self.set_time(1)
            time.sleep(1.0)
        st = self.set_time(0)
        log(f"receiver set from the PC clock (status {st})")

    def run(self, secs: float, until_state=None, label=""):
        """GPS samples once a second, node GET_TIME every 2 s."""
        end = time.monotonic() + secs
        last = None
        n = 0
        while time.monotonic() < end:
            time.sleep(1.0)
            self.set_time(1)
            n += 1
            if n % 2 == 0:
                t = self.node_time()
                if t["state"] != last:
                    log(f"{label}node sync_state {t['state']} ({dl.SYNC_STATE.get(t['state'])}), "
                        f"last correction {t['corr']} us, since {t['since']} ms, "
                        f"now - PC {t['vs_pc_ms']:.1f} ms")
                    last = t["state"]
                if until_state is not None and t["state"] == until_state:
                    return t
        return None


def start_payload(flags: int, dur: int, name: bytes) -> bytes:
    return dl.rec_start_payload(0, dur, name, flags)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--track", type=float, default=120.0)
    a = ap.parse_args()
    b = Bench()
    if not b.wait_node_ready():
        raise SystemExit("node not ready")
    t = b.node_time()
    log(f"node at start: {t}")
    f = b.node("REC_START", start_payload(0, 20, b"9c-nosync"))
    log(f"REC_START flags 0, not synced: {dl.STATUS.get(f.status, f.status)}")

    b.gps_on()
    t_set = el()
    t = b.run(300.0, until_state=2)
    log(f"node locked {el() - t_set:.1f} s after the receiver was set" if t else "node never locked")

    t = b.run(a.track, label="track: ")
    t = b.node_time()
    log(f"after {a.track:.0f} s more: {t}")
    f = b.node("REC_START", start_payload(0, 20, b"9c-synced"))
    sid = struct.unpack("<I", f.payload[:4])[0] if f.status == 0 else None
    log(f"REC_START flags 0, locked: {dl.STATUS.get(f.status, f.status)}, session {sid}")
    b.run(25.0, label="rec: ")
    f = b.node("REC_STATUS")
    log(f"REC_STATUS state {f.payload[0]} (0 idle), synced byte {f.payload[24]}")

    log("R_REBOOT the receiver: beacons stop")
    b.r.addr = dl.ADDR_RECEIVER
    b.r._write(dl.build_request(0x8E, 0x77, b""))
    time.sleep(1.0)
    b.r.close()
    time.sleep(3.0)
    b.open()
    if not b.wait_node_ready(30.0):
        raise SystemExit("node not back")
    t_rb = el()
    for wait in (30.0, 66.0):
        while el() - t_rb < wait:
            time.sleep(0.5)
        log(f"holdover, {wait:.0f} s after the reboot: {b.node_time()}")

    b.gps_on()
    t_set = el()
    t = b.run(300.0, until_state=2, label="new receiver: ")
    log(f"node locked again {el() - t_set:.1f} s after the receiver was set" if t else "node never locked again")
    log(f"done; synced session {sid}")
    b.r.close()


if __name__ == "__main__":
    main()
