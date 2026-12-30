"""Bench of receiver step R7 (scheduled REC_START_ALL) on one DK node, PC
clock posing as GPS (test only).

1. Receiver clock not set: REC_START_ALL to 0xFF -> NO_CLOCK (a future
   start, and a start now without allow_unsynced).
2. Receiver set from the PC clock, node not locked yet: a future start ->
   NOT_ALL_SYNCED; with allow_unsynced -> the node's own NOT_SYNCED. Then
   wait for the node's lock.
3. Refusals: start_at 100 ms ahead (receiver BAD_PARAM), 61 s ahead and
   session ID 0 (node BAD_PARAM). Nothing started.
4. Cancel: start 5 s ahead, REC_STATUS waiting, REC_STOP before it: no
   blocks, the session is gone.
5. Scheduled start 2 s ahead for 5 s: waiting, then recording at start_at,
   closed by its duration; first block t0_us minus start_at under one
   sample period, session start_us = start_at.
Each start-all must come with its R_START_RESULT (relay protocol 3): outcome
0 for an accepted start, 1 for a refused one. Prints CHECK lines (ok / FAIL).
"""
import argparse
import struct
import time

from bench_9c import NODE, Bench, dl, log, pc_us

FAILS = []


def check(name: str, cond: bool, info: str = "") -> None:
    print(f"CHECK {'ok  ' if cond else 'FAIL'} {name}"
          + (f": {info}" if info else ""), flush=True)
    if not cond:
        FAILS.append(name)


def st_name(code) -> str:
    return dl.STATUS.get(code, str(code))


def rx_utc(b: Bench) -> int:
    f = b.rx_req(dl.R_CMD["R_GET_TIME"], b"")
    return struct.unpack_from("<q", f.payload)[0]


def start_all(b: Bench, sid: int, dur: int, at: int, flags: int = 0) -> dict:
    payload = (dl.rec_start_payload(sid, dur, b"r7", flags)
               + struct.pack("<q", at))
    t0 = time.perf_counter()
    got, result = b.r.request_all("REC_START_ALL", payload, {NODE},
                                  want_result=True)
    ms = (time.perf_counter() - t0) * 1000
    log(f"REC_START_ALL id {sid} at {at} ({(at - pc_us()) / 1e6:+.3f} s vs "
        f"PC): " + ", ".join(f"node {a}: {st_name(f.status)}"
                             for a, f in got.items())
        + f" ({ms:.0f} ms); result: "
        + (dl.describe_start_result(result) if result else "none"))
    f = got.get(NODE)
    want = 0 if (f is not None and f.status == 0) else 1
    check(f"R_START_RESULT outcome {want}",
          result is not None and result["outcome"] == want
          and result["session_id"] == sid
          and result["nodes"].get(NODE) == (f.status if f else None),
          dl.describe_start_result(result) if result else "none")
    return got


def status_of(got: dict) -> int | None:
    f = got.get(NODE) or got.get(dl.ADDR_ALL)
    return None if f is None else f.status


def rec_state(b: Bench) -> int:
    return b.node("REC_STATUS").payload[0]


def sessions(b: Bench) -> dict:
    b.r.addr = NODE
    try:
        return {s.session_id: s for s in dl.list_sessions(b.r)}
    finally:
        b.r.addr = dl.ADDR_RECEIVER


def feed(b: Bench, secs: float) -> None:
    """GPS samples once a second for secs."""
    end = time.monotonic() + secs
    while time.monotonic() < end:
        time.sleep(min(1.0, max(0.0, end - time.monotonic())))
        b.set_time(1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--lock-timeout", type=float, default=300.0)
    args = ap.parse_args()

    b = Bench()
    if not b.wait_node_ready():
        raise SystemExit("node not ready")
    base = max(sessions(b) or [0]) + 1
    log(f"session IDs from {base}")

    # 1. Receiver clock not set.
    t = b.node_time()
    log(f"node sync_state {t['state']} before the clock is set")
    got = start_all(b, base, 0, pc_us() + 2_000_000)
    check("no receiver clock, future start: NO_CLOCK",
          status_of(got) == 0x27, st_name(status_of(got)))
    got = start_all(b, base, 0, 0)
    check("no receiver clock, start now: NO_CLOCK",
          status_of(got) == 0x27, st_name(status_of(got)))
    check("nothing started", rec_state(b) == 0)

    # 2. Clock set, node not locked yet; then lock.
    b.gps_on()
    # A node may still hold a lock from an earlier receiver boot (up to
    # 60 s without beacons): wait until it drops it.
    end = time.monotonic() + 75.0
    while b.node_time()["state"] == 2 and time.monotonic() < end:
        feed(b, 2.0)
    t = b.node_time()
    log(f"node sync_state {t['state']} after the clock is set")
    got = start_all(b, base, 0, rx_utc(b) + 2_000_000)
    check("not locked: NOT_ALL_SYNCED", status_of(got) == 0x26,
          st_name(status_of(got)))
    got = start_all(b, base, 0, rx_utc(b) + 2_000_000,
                    dl.START_ALLOW_UNSYNCED)
    check("not locked, allow_unsynced, future start: node NOT_SYNCED",
          status_of(got) == dl.ST_NOT_SYNCED, st_name(status_of(got)))
    check("nothing started", rec_state(b) == 0)
    t = b.run(args.lock_timeout, until_state=2)
    if t is None:
        raise SystemExit("node did not lock")
    feed(b, 4.0)   # a few more beacons

    # 3. Refusals.
    got = start_all(b, base, 0, rx_utc(b) + 100_000)
    check("100 ms ahead: receiver BAD_PARAM", status_of(got) == 0x03,
          st_name(status_of(got)))
    got = start_all(b, base, 0, rx_utc(b) + 61_000_000)
    check("61 s ahead: node BAD_PARAM", status_of(got) == 0x03,
          st_name(status_of(got)))
    got = start_all(b, 0, 0, rx_utc(b) + 2_000_000)
    check("id 0: node BAD_PARAM", status_of(got) == 0x03,
          st_name(status_of(got)))
    check("nothing started", rec_state(b) == 0)

    # 4. Cancel while waiting.
    sid = base
    got = start_all(b, sid, 0, rx_utc(b) + 5_000_000)
    check("start 5 s ahead accepted", status_of(got) == 0)
    s = rec_state(b)
    check("REC_STATUS waiting", s == 2, dl.STATE.get(s, str(s)))
    f = b.node("REC_STOP")
    sid_s, blocks, samples = struct.unpack("<III", f.payload)
    check("REC_STOP cancels: 0 blocks, 0 samples",
          f.status == 0 and (blocks, samples) == (0, 0),
          f"{st_name(f.status)}, id {sid_s}, {blocks} blocks, {samples} samples")
    check("cancelled session erased", sid not in sessions(b))
    check("idle again", rec_state(b) == 0)

    # 5. Scheduled start, 2 s ahead, 5 s long.
    sid = base + 1
    at = rx_utc(b) + 2_000_000
    got = start_all(b, sid, 5, at)
    check("start 2 s ahead accepted", status_of(got) == 0)
    s = rec_state(b)
    check("waiting before start_at", s == 2, dl.STATE.get(s, str(s)))
    feed(b, max(0.0, (at - pc_us()) / 1e6 + 0.5))
    s = rec_state(b)
    check("recording after start_at", s == 1, dl.STATE.get(s, str(s)))
    feed(b, 6.0)
    s = rec_state(b)
    check("closed by its duration", s == 0, dl.STATE.get(s, str(s)))

    sess = sessions(b).get(sid)
    check("session kept", sess is not None)
    if sess is None:
        raise SystemExit(1)
    check("session start_us = start_at", sess.start_us == at,
          f"start_us - start_at = {sess.start_us - at} us")
    blocks: dict[int, bytes] = {}
    b.r.addr = NODE
    try:
        dl.read_blocks(b.r, 1, sess.first_block, 0, 1, blocks)
    finally:
        b.r.addr = dl.ADDR_RECEIVER
    blk, why = dl.check_block(blocks.get(sess.first_block, b"\xFF" * 4096))
    check("first block readable", blk is not None, why)
    if blk is not None:
        period = 1e6 / blk.rate_hz
        d = blk.t0_us - at
        check("first sample at or after start_at, under one period",
              0 <= d < period,
              f"t0_us - start_at = {d} us (period {period:.1f} us nominal), "
              f"sample_index {blk.sample_index}, seq {blk.seq}, "
              f"flags 0x{blk.flags:04X}")
        check("first block TIME_SYNCED, no GAP",
              bool(blk.flags & dl.FLAG_TIME_SYNCED) and
              not blk.flags & dl.FLAG_GAP)
    log(f"session {sid}: {sess.block_count} blocks, {sess.sample_count} "
        f"samples")

    print(f"RESULT {'all ok' if not FAILS else 'FAILED: ' + ', '.join(FAILS)}")


if __name__ == "__main__":
    main()
