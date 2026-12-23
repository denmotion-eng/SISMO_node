# /// script
# dependencies = ["pyserial>=3.5", "numpy>=1.26"]
# ///
"""USB tests for the SISMO copy of the CDC ACM class (plan step 7).

Run on the DK after any change to src/transport/usb/ or an SDK upgrade (the
copied class must then be compared with upstream and re-tested):

    uv run tools/usb_class_check.py [--shell COM5]

Needs the node on USB (protocol port, found by USB IDs) and its bench shell
(J-Link virtual COM port) for test 5. Test 1 reads the whole log flash; test
3 expects session 7 with 147 blocks, as recorded in step 7 (adjust
SESSION / SESSION_BLOCKS for another log).

1. whole flash in one SESS_READ (mode 1)
2. SESS_READ_ABORT mid-download
3. port closed mid-download: the node cancels it after 5 s (idle on reopen)
4. command bursts, sequential and pipelined
5. raw transfers of 1..16384 bytes around 64-byte multiples (zero-length
   packets), through the bench shell command usbtx
"""
import argparse
import struct
import sys
import time
from pathlib import Path

import serial

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sismo_dl as s  # noqa: E402

ALL = 0xFFFFFFFF
SESSION = 7
SESSION_BLOCKS = 147


def send(node, name, payload=b""):
    node.seq = (node.seq + 1) & 0xFF
    node.ser.write(b"\x00" + s.cobs_encode(s.build_request(s.CMD[name], node.seq, payload)) + b"\x00")
    return node.seq


def check_blocks(blocks):
    c = {}
    for raw in blocks.values():
        why = s.check_block(raw)[1]
        c[why] = c.get(why, 0) + 1
    return c


def test1(node):
    print("== 1. whole flash, 2044 blocks (8 MB), SESS_READ mode 1")
    blocks = {}
    got, reason, secs = s.read_blocks(node, 1, 0, 0, ALL, blocks)
    print(f"   {got} blocks, {got*4096/1e6:.2f} MB in {secs:.1f} s = {got*4096/secs/1e3:.0f} kB/s, end {reason}")
    print(f"   blocks: {check_blocks(blocks)}, damaged frames {node.bad_frames}")
    return got == 2044 and reason == "done"


def test2(node):
    print("== 2. SESS_READ_ABORT after 200 blocks")
    seq_read = send(node, "SESS_READ", struct.pack("<BIII", 1, 0, 0, ALL))
    n = 0
    abort_seq = None
    abort_ok = False
    end = None
    t_abort = None
    for f in node.frames(4.0):
        if f.id == s.EVT_BULK_DATA:
            blk, off = struct.unpack_from("<IH", f.payload)
            if off == 0:
                n += 1
            if n == 200 and abort_seq is None:
                abort_seq = send(node, "SESS_READ_ABORT")
                t_abort = time.monotonic()
                n_at_abort = n
        elif f.id == s.CMD["SESS_READ_ABORT"] and f.seq == abort_seq:
            abort_ok = (f.status == 0)
        elif f.id == s.EVT_BULK_END:
            end = struct.unpack("<IB", f.payload)
            dt = time.monotonic() - t_abort
            break
    print(f"   abort answer OK: {abort_ok}; BULK_END blocks_sent {end[0]}, reason {s.BULK_REASON.get(end[1])}; "
          f"{n - n_at_abort} blocks after the abort, end {dt*1000:.0f} ms after it")
    r = struct.unpack("<H", node.request("GET_RATE").payload)[0]
    print(f"   GET_RATE after: {r}")
    return abort_ok and end is not None and end[1] == 1


def test3(port):
    print("== 3. close the port mid-download, reopen")
    node = s.Node(port)
    send(node, "SESS_READ", struct.pack("<BIII", 1, 0, 0, ALL))
    n = 0
    for f in node.frames(4.0):
        if f.id == s.EVT_BULK_DATA and struct.unpack_from("<IH", f.payload)[1] == 0:
            n += 1
            if n == 100:
                break
    node.close()
    print(f"   closed after {n} blocks; waiting 7 s (node cancels after 5 s)")
    time.sleep(7.0)
    t0 = time.monotonic()
    node = s.Node(port)
    st = node.request("REC_STATUS", ok_only=False)
    state = s.STATE.get(st.payload[0]) if st.status == 0 else s.STATUS.get(st.status)
    print(f"   reopened: REC_STATUS answered in {(time.monotonic()-t0)*1000:.0f} ms: {state}; "
          f"damaged frames dropped {node.bad_frames}")
    idle = (st.status == 0 and st.payload[0] == 0)
    blocks = {}
    got, reason, secs = s.read_blocks(node, 0, SESSION, 0, ALL, blocks)
    c = check_blocks(blocks)
    print(f"   session {SESSION} after: {got} blocks, {reason}, {c}")
    node.close()
    return idle and got == SESSION_BLOCKS and c.get("ok") == SESSION_BLOCKS


def test4(node):
    print("== 4. command bursts")
    t0 = time.monotonic()
    for i in range(500):
        node.request("GET_RATE")
        node.request("REC_STATUS")
    dt = time.monotonic() - t0
    print(f"   1000 sequential commands in {dt:.2f} s = {1000/dt:.0f} /s ({dt:.3f} ms each), damaged {node.bad_frames}")
    # Pipelined: 60 requests written at once, then 60 answers.
    seqs = {}
    wire = b""
    for i in range(60):
        node.seq = (node.seq + 1) & 0xFF
        name = ["GET_RATE", "GET_RANGE", "GET_IDENTITY", "REC_STATUS", "GET_VERSION", "SESS_LIST"][i % 6]
        pl = b"\x00" if name == "SESS_LIST" else b""
        seqs[node.seq] = name
        wire += b"\x00" + s.cobs_encode(s.build_request(s.CMD[name], node.seq, pl)) + b"\x00"
    t0 = time.monotonic()
    node.ser.write(wire)
    answered = {}
    for f in node.frames(2.0):
        if f.seq in seqs and f.id == s.CMD[seqs[f.seq]]:
            answered[f.seq] = f.status
            if len(answered) == len(seqs):
                break
    dt = time.monotonic() - t0
    ok = sum(1 for v in answered.values() if v == 0)
    print(f"   60 pipelined ({len(wire)} bytes in one write): {len(answered)} answered, {ok} OK, in {dt*1000:.0f} ms")
    return len(answered) == 60 and ok == 60


def test5(port, shell_port):
    print("== 5. transfer lengths around 64-byte multiples (zero-length packet)")
    sh = serial.Serial(shell_port, 115200, timeout=0.2)
    usb = serial.Serial(port, 115200, timeout=0.01)
    usb.reset_input_buffer()
    sizes = list(range(1, 130)) + [191, 192, 193, 255, 256, 257, 511, 512, 513,
                                   4031, 4032, 4095, 4096, 4097, 4160, 8192, 8704, 12288, 16384]
    worst = (0.0, 0)
    bad = []
    pattern = bytes(1 + (i % 255) for i in range(256))
    for n in sizes:
        sh.reset_input_buffer()
        sh.write(f"usbtx {n}\r".encode())
        t0 = time.monotonic()
        buf = bytearray()
        while len(buf) < n and time.monotonic() - t0 < 2.0:
            buf += usb.read(max(1, usb.in_waiting))
        dt = time.monotonic() - t0
        expect = (pattern * (n // 256 + 1))[:n]
        if bytes(buf) != expect:
            bad.append((n, len(buf)))
        if dt > worst[0]:
            worst = (dt, n)
        time.sleep(0.02)
        extra = usb.read(usb.in_waiting or 1)
        if extra:
            bad.append((n, f"+{len(extra)} extra"))
    sh.close()
    usb.close()
    print(f"   {len(sizes)} sizes (1..129, 191..16384); wrong or late: {bad if bad else 'none'}")
    print(f"   slowest: {worst[0]*1000:.0f} ms for {worst[1]} bytes (shell command included)")
    return not bad


def main():
    ap = argparse.ArgumentParser(description="USB class tests (DK).")
    ap.add_argument("--shell", default="COM5", help="bench shell port")
    args = ap.parse_args()
    port = s.find_port()
    res = {}
    node = s.Node(port)
    res[1] = test1(node)
    res[2] = test2(node)
    node.close()
    res[3] = test3(port)
    node = s.Node(port)
    res[4] = test4(node)
    node.close()
    res[5] = test5(port, args.shell)
    print("RESULT", {k: ("pass" if v else "FAIL") for k, v in res.items()})


if __name__ == "__main__":
    main()
