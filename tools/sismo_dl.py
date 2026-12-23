# /// script
# requires-python = ">=3.10"
# dependencies = ["pyserial>=3.5", "numpy>=1.26"]
# ///
"""SISMO node PC tool (plan step 7): commands and session download over USB.

Usage (uv installs the dependencies on first run):

    uv run tools/sismo_dl.py info
    uv run tools/sismo_dl.py list
    uv run tools/sismo_dl.py start [--duration S] [--name NAME]
    uv run tools/sismo_dl.py stop
    uv run tools/sismo_dl.py download SESSION_ID [--out DIR] [--resample HZ]
    uv run tools/sismo_dl.py export FILE.bin [--out DIR] [--resample HZ]
    uv run tools/sismo_dl.py --help

Protocol: docs/protocol.md (frames, COBS over USB). Log blocks:
docs/log_format.md. Sample times follow the RD-4 amendment
(docs/review_2026-12-20.md): every sample is timed by linear interpolation
between block timestamps (each block's t0 is a hardware capture); one
fitted rate per session is reported as a diagnostic only.
"""

from __future__ import annotations

import argparse
import binascii
import json
import struct
import sys
import time
import zlib
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

# ---- Protocol constants (docs/protocol.md) -------------------------------

CMD = {
    "GET_VERSION": 0x10, "GET_BATTERY": 0x11, "GET_ENVIRONMENT": 0x12,
    "SELF_TEST": 0x13, "REC_START": 0x20, "REC_START_ALL": 0x21,
    "REC_STOP": 0x22, "REC_STATUS": 0x23, "SESS_LIST": 0x30,
    "SESS_READ": 0x31, "SESS_READ_ABORT": 0x32, "SESS_ERASE": 0x33,
    "ERASE_ALL_PREPARE": 0x34, "ERASE_ALL_CONFIRM": 0x35, "GET_RATE": 0x40,
    "SET_RATE": 0x41, "GET_RANGE": 0x42, "SET_RANGE": 0x43,
    "GET_PREVIEW": 0x44, "SET_PREVIEW": 0x45, "GET_IDENTITY": 0x46,
    "SET_IDENTITY": 0x47, "SYNC_BEACON": 0x50, "GET_TIME": 0x51,
    "REBOOT": 0x60, "ENTER_DFU": 0x61,
}
EVT_BULK_DATA = 0xE2
EVT_BULK_END = 0xE3

STATUS = {
    0x00: "OK", 0x01: "UNKNOWN_CMD", 0x02: "BAD_LENGTH", 0x03: "BAD_PARAM",
    0x04: "RECORDING", 0x05: "NOT_RECORDING", 0x06: "NOT_FOUND",
    0x07: "EXISTS", 0x08: "FLASH_FULL", 0x09: "FLASH_ERROR",
    0x0A: "SENSOR_ERROR", 0x0B: "UNSUPPORTED", 0x0C: "BAD_CONFIRM",
    0x0D: "BUSY", 0x0E: "NOT_SYNCED", 0x0F: "INTERNAL",
}
ERASE_ALL_CODE = 0x45524153
RANGE_G = {0: 0.5, 1: 1.0, 2: 2.0, 3: 4.0}
WHEEL = {0: "unset", 1: "FL", 2: "FR", 3: "RL", 4: "RR"}
STATE = {0: "idle", 1: "recording", 2: "waiting for start time",
         3: "downloading"}
BULK_REASON = {0: "done", 1: "aborted", 2: "flash error"}

# USB device of the node (CONFIG_CDC_ACM_SERIAL_VID / _PID).
USB_VID = 0x2FE3
USB_PID = 0x0004

# ---- Log format constants (docs/log_format.md) ---------------------------

BLOCK_SIZE = 4096
HDR_FMT = "<IBBHIIqIHHBBHI"
HDR_LEN = struct.calcsize(HDR_FMT)  # 40
BLOCK_MAGIC = 0x4B4C4253
FORMAT_VERSION = 1
SAMPLES_PER_BLOCK = 676
FLAG_TIME_SYNCED = 0x0001
FLAG_SESSION_END = 0x0002
FLAG_GAP = 0x0004

assert HDR_LEN == 40


class ProtocolError(Exception):
    """A command failed (status code or no answer)."""


# ---- Framing ------------------------------------------------------------


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF (protocol.md 2)."""
    return binascii.crc_hqx(data, 0xFFFF)


def cobs_encode(data: bytes) -> bytes:
    """COBS-encode (no delimiter)."""
    out = bytearray([0])
    code_pos = 0
    code = 1
    for byte in data:
        if byte == 0:
            out[code_pos] = code
            code_pos = len(out)
            out.append(0)
            code = 1
        else:
            out.append(byte)
            code += 1
            if code == 0xFF:
                out[code_pos] = code
                code_pos = len(out)
                out.append(0)
                code = 1
    out[code_pos] = code
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    """COBS-decode one frame (no delimiter). Raises ValueError if malformed."""
    out = bytearray()
    idx = 0
    n = len(data)
    while idx < n:
        code = data[idx]
        if code == 0:
            raise ValueError("zero byte inside a COBS frame")
        end = idx + code
        if end > n:
            raise ValueError("COBS block runs past the frame")
        out += data[idx + 1:end]
        idx = end
        if code < 0xFF and idx < n:
            out.append(0)
    return bytes(out)


def build_request(cmd_id: int, seq: int, payload: bytes = b"") -> bytes:
    """Request frame: len u16, id u8, seq u8, payload, crc16 u16."""
    length = 6 + len(payload)
    body = struct.pack("<HBB", length, cmd_id, seq & 0xFF) + payload
    return body + struct.pack("<H", crc16(body))


@dataclass
class Frame:
    """A node -> host frame (response or event)."""
    id: int
    seq: int
    status: int
    payload: bytes


def parse_frame(raw: bytes) -> Frame:
    """Parse a node frame; raises ValueError on length or CRC errors."""
    if len(raw) < 7:
        raise ValueError("frame too short")
    length, cmd_id, seq, status = struct.unpack_from("<HBBB", raw)
    if length != len(raw):
        raise ValueError(f"len field {length} != {len(raw)}")
    (crc,) = struct.unpack_from("<H", raw, length - 2)
    if crc != crc16(raw[:length - 2]):
        raise ValueError("CRC mismatch")
    return Frame(cmd_id, seq, status, raw[5:length - 2])


# ---- Serial link --------------------------------------------------------


def find_port() -> str:
    """The node's CDC-ACM port, by USB VID/PID or product string."""
    from serial.tools import list_ports

    found = [p for p in list_ports.comports()
             if (p.vid == USB_VID and p.pid == USB_PID)
             or (p.product or "").startswith("SISMO")]
    if not found:
        names = ", ".join(p.device for p in list_ports.comports()) or "none"
        raise SystemExit(f"No SISMO node found on USB (ports: {names}). "
                         "Connect the DK's nRF5340 USB connector, or give "
                         "--port.")
    if len(found) > 1:
        print(f"Several nodes found, using {found[0].device}",
              file=sys.stderr)
    return found[0].device


class Node:
    """Request/response over the node's USB serial port (COBS frames)."""

    def __init__(self, port: str | None, timeout: float = 4.0,
                 retries: int = 3):
        import serial

        self.port = port or find_port()
        self.ser = serial.Serial(self.port, 115200, timeout=0.05)
        self.ser.reset_input_buffer()
        self.timeout = timeout
        self.retries = retries
        self.seq = int(time.time()) & 0xFF
        self.buf = bytearray()
        self.bad_frames = 0

    def close(self) -> None:
        self.ser.close()

    def frames(self, timeout: float):
        """Yield node frames until timeout passes with nothing received."""
        deadline = time.monotonic() + timeout
        while True:
            while (zero := self.buf.find(0)) >= 0:
                enc = bytes(self.buf[:zero])
                del self.buf[:zero + 1]
                if not enc:
                    continue  # leading delimiter
                try:
                    frame = parse_frame(cobs_decode(enc))
                except ValueError:
                    self.bad_frames += 1
                    continue
                deadline = time.monotonic() + timeout
                yield frame
            if time.monotonic() > deadline:
                return
            data = self.ser.read(max(1, self.ser.in_waiting))
            if data:
                self.buf += data

    def request(self, name: str, payload: bytes = b"",
                ok_only: bool = True) -> Frame:
        """Send a request and wait for its response, with retries.

        State-changing commands are safe to retry (the node answers a
        repeat from its cache, protocol.md 2)."""
        cmd_id = CMD[name]
        self.seq = (self.seq + 1) & 0xFF
        frame = build_request(cmd_id, self.seq, payload)
        wire = b"\x00" + cobs_encode(frame) + b"\x00"
        for _ in range(self.retries):
            self.ser.write(wire)
            for rsp in self.frames(self.timeout):
                if rsp.id == cmd_id and rsp.seq == self.seq:
                    if ok_only and rsp.status != 0:
                        raise ProtocolError(
                            f"{name}: {STATUS.get(rsp.status, rsp.status)}")
                    return rsp
                # Anything else (old events, stale answers) is skipped.
        raise ProtocolError(f"{name}: no answer after {self.retries} tries")

    def send_only(self, name: str, payload: bytes = b"") -> None:
        """Send a request that has no response (SYNC_BEACON)."""
        self.seq = (self.seq + 1) & 0xFF
        frame = build_request(CMD[name], self.seq, payload)
        self.ser.write(b"\x00" + cobs_encode(frame) + b"\x00")


# ---- Commands -----------------------------------------------------------


def fixed_str(raw: bytes) -> str:
    return raw.split(b"\x00", 1)[0].decode("utf-8", "replace")


@dataclass
class Session:
    session_id: int
    first_block: int
    block_count: int
    sample_count: int
    start_us: int
    rate_hz: int
    range: int
    flags: int
    node_id: int
    wheel: int
    name: str


def get_version(node: Node) -> dict:
    p = node.request("GET_VERSION").payload
    major, minor, patch, proto, extra, git, max_frame = struct.unpack(
        "<BBBB8s8sH", p)
    return {"version": f"{major}.{minor}.{patch}-{fixed_str(extra)}",
            "git": fixed_str(git), "protocol": proto,
            "max_frame": max_frame}


def get_status(node: Node) -> dict:
    p = node.request("REC_STATUS").payload
    (state, sid, blocks, gaps, free, total, rate, rng,
     synced) = struct.unpack("<BIIIIIHBB", p)
    return {"state": STATE.get(state, state), "session_id": sid,
            "blocks_written": blocks, "gaps": gaps, "free_blocks": free,
            "total_blocks": total, "rate_hz": rate, "range": rng,
            "time_synced": bool(synced)}


def list_sessions(node: Node) -> list[Session]:
    out: list[Session] = []
    start = 0
    while True:
        p = node.request("SESS_LIST", struct.pack("<B", start)).payload
        total, count = struct.unpack_from("<BB", p)
        for i in range(count):
            f = struct.unpack_from("<IIIIqHBBBBH12s", p, 2 + 44 * i)
            out.append(Session(*f[:10], name=fixed_str(f[11])))
        start += count
        if count == 0 or start >= total:
            return out


def cmd_info(node: Node, args) -> None:
    v = get_version(node)
    print(f"Port        {node.port}")
    print(f"Firmware    {v['version']} (git {v['git']}), protocol "
          f"{v['protocol']}, max frame {v['max_frame']} B")
    s = get_status(node)
    print(f"State       {s['state']}" +
          (f", session {s['session_id']}" if s["session_id"] else ""))
    print(f"Log         {s['free_blocks']} of {s['total_blocks']} blocks "
          f"free ({s['free_blocks'] * SAMPLES_PER_BLOCK / s['rate_hz'] / 60:.1f}"
          f" min at {s['rate_hz']} Hz nominal)")
    rng = struct.unpack("<B", node.request("GET_RANGE").payload)[0]
    nid, wheel = struct.unpack("<BB", node.request("GET_IDENTITY").payload)
    print(f"Config      {s['rate_hz']} Hz, ±{RANGE_G.get(rng, rng)} g, "
          f"node {nid}, wheel {WHEEL.get(wheel, wheel)}")
    env = node.request("GET_ENVIRONMENT", ok_only=False)
    if env.status == 0:
        src, temp, die, hum, rh = struct.unpack("<BhhBH", env.payload)
        text = {0: "none", 1: "TMP1075", 2: "nRF die"}.get(src, src)
        print(f"Temperature {temp / 100:.2f} °C ({text})")
    else:
        print(f"Temperature {STATUS.get(env.status, env.status)}")
    bat = node.request("GET_BATTERY", ok_only=False)
    if bat.status == 0:
        mv, pct, chg = struct.unpack("<HBB", bat.payload)
        print(f"Battery     {mv} mV, {pct} %, charging {bool(chg)}")
    else:
        print(f"Battery     {STATUS.get(bat.status, bat.status)}")
    now_us, sync, corr, since = struct.unpack(
        "<qBiI", node.request("GET_TIME").payload)
    print(f"Time        {now_us / 1e6:.3f} s "
          f"({['not synced', 'coarse', 'fine'][min(sync, 2)]})")


def cmd_list(node: Node, args) -> None:
    sessions = list_sessions(node)
    s = get_status(node)
    print(f"{len(sessions)} sessions, {s['free_blocks']} free blocks")
    for x in sessions:
        flags = []
        if x.flags & 1:
            flags.append("open")
        if x.flags & 2:
            flags.append("recovered")
        if x.flags & 4:
            flags.append("synced")
        dur = x.sample_count / x.rate_hz if x.rate_hz else 0
        print(f"  {x.session_id:>10}  blocks {x.first_block}..."
              f"{x.first_block + x.block_count - 1} ({x.block_count}), "
              f"{x.sample_count} samples (~{dur:.1f} s nominal), "
              f"{x.rate_hz} Hz, ±{RANGE_G.get(x.range, x.range)} g, node "
              f"{x.node_id} {WHEEL.get(x.wheel, x.wheel)} "
              f"{' '.join(flags)} {x.name!r}")


def cmd_status(node: Node, args) -> None:
    for k, v in get_status(node).items():
        print(f"{k:15} {v}")


def cmd_start(node: Node, args) -> None:
    name = args.name.encode()[:12].ljust(12, b"\x00")
    p = node.request("REC_START", struct.pack("<II12s", args.id,
                                              args.duration, name)).payload
    sid, first = struct.unpack("<II", p)
    print(f"Recording session {sid} from block {first}"
          + (f" for {args.duration} s" if args.duration else ""))


def cmd_stop(node: Node, args) -> None:
    sid, blocks, samples = struct.unpack(
        "<III", node.request("REC_STOP").payload)
    print(f"Session {sid} closed: {blocks} blocks, {samples} samples")


def cmd_config(node: Node, args) -> None:
    if args.rate is not None:
        node.request("SET_RATE", struct.pack("<H", args.rate))
    if args.range is not None:
        code = {v: k for k, v in RANGE_G.items()}.get(args.range)
        if code is None:
            raise SystemExit("--range must be 0.5, 1, 2 or 4")
        node.request("SET_RANGE", struct.pack("<B", code))
    if args.node is not None or args.wheel is not None:
        nid, wheel = struct.unpack("<BB",
                                   node.request("GET_IDENTITY").payload)
        if args.node is not None:
            nid = args.node
        if args.wheel is not None:
            wheel = {v: k for k, v in WHEEL.items()}[args.wheel]
        node.request("SET_IDENTITY", struct.pack("<BB", nid, wheel))
    rate = struct.unpack("<H", node.request("GET_RATE").payload)[0]
    rng = struct.unpack("<B", node.request("GET_RANGE").payload)[0]
    nid, wheel = struct.unpack("<BB", node.request("GET_IDENTITY").payload)
    print(f"{rate} Hz, ±{RANGE_G.get(rng, rng)} g, node {nid}, wheel "
          f"{WHEEL.get(wheel, wheel)} (saved on the node)")


def cmd_selftest(node: Node, args) -> None:
    mask, ad, mst, part, jedec, hum = struct.unpack(
        "<HBBB3sB", node.request("SELF_TEST").payload)
    names = ["ADXL313 IDs", "ADXL313 data", "flash ID", "flash read",
             "TMP1075", "log index"]
    for bit, n in enumerate(names):
        print(f"  {n:13} {'FAIL' if mask & (1 << bit) else 'ok'}")
    print(f"  ADXL313 IDs 0x{ad:02X} 0x{mst:02X} 0x{part:02X}, flash JEDEC "
          f"{jedec.hex(' ').upper()}, humidity sensor "
          f"{'present' if hum else 'not fitted'}")
    if mask:
        raise SystemExit(1)


def cmd_erase(node: Node, args) -> None:
    node.request("SESS_ERASE", struct.pack("<I", args.session))
    print(f"Session {args.session} erased")


def cmd_erase_all(node: Node, args) -> None:
    if not args.yes:
        answer = input("Erase ALL sessions on the node? Type ERASE: ")
        if answer != "ERASE":
            raise SystemExit("Cancelled")
    nonce = struct.unpack("<I",
                          node.request("ERASE_ALL_PREPARE").payload)[0]
    node.request("ERASE_ALL_CONFIRM",
                 struct.pack("<II", nonce, ERASE_ALL_CODE))
    print("All sessions erased (session IDs continue, RD-3)")


def cmd_reboot(node: Node, args) -> None:
    node.request("REBOOT")
    print("Node rebooting")


# ---- Bulk download ------------------------------------------------------


def read_blocks(node: Node, mode: int, a: int, b: int, count: int,
                blocks: dict[int, bytes]) -> tuple[int, str, float]:
    """One SESS_READ; stores whole blocks by log block number.

    Returns (blocks received, end reason, seconds)."""
    req = struct.pack("<BIII", mode, a, b, count)
    rsp = node.request("SESS_READ", req, ok_only=False)
    if rsp.status == 0x0D:  # BUSY: a download left running (tool stopped)
        print("  node still sending an earlier download: aborting it",
              file=sys.stderr)
        node.request("SESS_READ_ABORT", ok_only=False)
        for ev in node.frames(1.0):
            if ev.id == EVT_BULK_END:
                break
        rsp = node.request("SESS_READ", req, ok_only=False)
    if rsp.status != 0:
        raise ProtocolError(f"SESS_READ: {STATUS.get(rsp.status, rsp.status)}")
    to_send, chunk_len = struct.unpack("<IH", rsp.payload)
    t0 = time.monotonic()
    partial: dict[int, bytearray] = {}
    expect_seq = 0
    got = 0
    reason = "no BULK_END"
    for ev in node.frames(node.timeout):
        if ev.id == EVT_BULK_DATA:
            if ev.seq != expect_seq & 0xFF:
                print(f"  event {expect_seq & 0xFF} lost (got {ev.seq})",
                      file=sys.stderr)
            expect_seq = ev.seq + 1
            blk, off = struct.unpack_from("<IH", ev.payload)
            data = ev.payload[6:]
            buf = partial.setdefault(blk, bytearray(BLOCK_SIZE))
            buf[off:off + len(data)] = data
            if off + len(data) >= BLOCK_SIZE:
                blocks[blk] = bytes(partial.pop(blk))
                got += 1
                if got % 100 == 0 or got == to_send:
                    rate = got * BLOCK_SIZE / max(time.monotonic() - t0,
                                                  1e-6) / 1000
                    print(f"\r  {got}/{to_send} blocks, {rate:.0f} kB/s",
                          end="", file=sys.stderr)
        elif ev.id == EVT_BULK_END:
            sent, why = struct.unpack("<IB", ev.payload)
            reason = BULK_REASON.get(why, str(why))
            break
    print(file=sys.stderr)
    return got, reason, time.monotonic() - t0


def cmd_download(node: Node, args) -> None:
    sessions = {s.session_id: s for s in list_sessions(node)}
    if args.session not in sessions:
        raise SystemExit(f"Session {args.session} not on the node "
                         f"(have {sorted(sessions)})")
    sess = sessions[args.session]
    blocks: dict[int, bytes] = {}
    got, reason, secs = read_blocks(node, 0, sess.session_id, 0,
                                    0xFFFFFFFF, blocks)
    kbps = got * BLOCK_SIZE / max(secs, 1e-6) / 1000
    print(f"Downloaded {got} blocks ({got * BLOCK_SIZE / 1e6:.2f} MB) in "
          f"{secs:.1f} s: {kbps:.0f} kB/s, end: {reason}")

    # Retry blocks that are missing or fail their CRC, one at a time.
    wanted = range(sess.first_block, sess.first_block + sess.block_count)
    for attempt in range(3):
        bad = [b for b in wanted
               if b not in blocks or check_block(blocks[b])[1] != "ok"]
        if not bad:
            break
        print(f"Re-reading {len(bad)} blocks (try {attempt + 1})")
        for b in bad:
            read_blocks(node, 1, b, 0, 1, blocks)

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    stem = out / f"session_{sess.session_id}"
    raw = b"".join(blocks.get(b, b"\xFF" * BLOCK_SIZE) for b in wanted)
    stem.with_suffix(".bin").write_bytes(raw)
    print(f"Raw blocks: {stem.with_suffix('.bin')}")
    export(raw, stem, args, wheel=sess.wheel)


# ---- Block decoding and timing (RD-4 amendment) -------------------------


@dataclass
class Block:
    flags: int
    session_id: int
    seq: int
    t0_us: int
    sample_index: int
    rate_hz: int
    lsb_per_g: int
    range: int
    node_id: int
    samples: np.ndarray  # (n, 3) int16


def check_block(raw: bytes) -> tuple[Block | None, str]:
    """Decode and verify one 4096-byte block (log_format.md 3)."""
    if raw == b"\xFF" * BLOCK_SIZE:
        return None, "erased"
    (magic, version, hdr_len, flags, sid, seq, t0, idx, rate, lsb, rng,
     nid, count, crc) = struct.unpack_from(HDR_FMT, raw)
    if magic != BLOCK_MAGIC:
        return None, "bad magic"
    if version != FORMAT_VERSION:
        return None, f"version {version}"
    if not 1 <= count <= (BLOCK_SIZE - hdr_len) // 6:
        return None, "bad sample count"
    payload = raw[hdr_len:hdr_len + 6 * count]
    if zlib.crc32(raw[:36] + payload) != crc:
        return None, "bad CRC"
    smp = np.frombuffer(payload, dtype="<i2").reshape(-1, 3)
    return Block(flags, sid, seq, t0, idx, rate, lsb, rng, nid, smp), "ok"


@dataclass
class Timed:
    """A session with a time for every sample."""
    blocks: list[Block]
    index: np.ndarray       # sample index since session start
    t_s: np.ndarray         # seconds, on the block time base
    mg: np.ndarray          # (n, 3) float, mg
    synced: bool
    report: dict = field(default_factory=dict)


def time_samples(blocks: list[Block]) -> Timed:
    """Give each sample its own time from the block timestamps.

    Inside a block, samples are placed by linear interpolation between this
    block's t0 and the next block's t0 (anchors at their sample_index), so a
    wandering sensor rate is followed block by block. Past the last block's
    t0, the local rate of the last blocks is used."""
    if not blocks:
        raise ValueError("no valid blocks")
    blocks = sorted(blocks, key=lambda b: b.seq)
    a_idx = np.array([b.sample_index for b in blocks], dtype=np.float64)
    a_t = np.array([b.t0_us for b in blocks], dtype=np.float64) / 1e6
    idx = np.concatenate([b.sample_index + np.arange(len(b.samples))
                          for b in blocks]).astype(np.float64)
    raw = np.concatenate([b.samples for b in blocks]).astype(np.float64)
    lsb = blocks[0].lsb_per_g
    mg = raw * 1000.0 / lsb

    if len(blocks) >= 2:
        k = min(len(blocks), 8)
        tail_rate = (a_idx[-1] - a_idx[-k]) / (a_t[-1] - a_t[-k])
    else:
        tail_rate = float(blocks[0].rate_hz)
    t = np.interp(idx, a_idx, a_t)
    past = idx > a_idx[-1]
    t[past] = a_t[-1] + (idx[past] - a_idx[-1]) / tail_rate

    timed = Timed(blocks, idx, t, mg,
                  all(b.flags & FLAG_TIME_SYNCED for b in blocks))
    timed.report = timing_report(a_idx, a_t, blocks)
    return timed


def timing_report(a_idx: np.ndarray, a_t: np.ndarray,
                  blocks: list[Block]) -> dict:
    """Diagnostics: one fitted rate, its largest error, rate per quarter,
    local jitter, gaps (the numbers sess verify prints on the node)."""
    rep: dict = {"blocks": len(blocks),
                 "gaps": sum(1 for b in blocks if b.flags & FLAG_GAP),
                 "session_end": bool(blocks[-1].flags & FLAG_SESSION_END)}
    seqs = [b.seq for b in blocks]
    rep["missing_seq"] = (seqs[-1] - seqs[0] + 1) - len(seqs)
    if len(blocks) < 2:
        return rep
    slope, icpt = np.polyfit(a_idx - a_idx[0], a_t - a_t[0], 1)
    resid = (a_t - a_t[0]) - (icpt + slope * (a_idx - a_idx[0]))
    rep["fitted_rate_hz"] = 1.0 / slope
    rep["fit_max_error_us"] = float(np.max(np.abs(resid)) * 1e6)
    rep["span_s"] = float(a_t[-1] - a_t[0])
    if len(blocks) >= 3:
        x = (a_idx[1:-1] - a_idx[:-2]) / (a_idx[2:] - a_idx[:-2])
        r = (a_t[1:-1] - a_t[:-2]) - x * (a_t[2:] - a_t[:-2])
        rep["local_jitter_us"] = float(np.max(np.abs(r)) * 1e6)
    if len(blocks) >= 8:
        q = []
        n = len(blocks) - 1
        for i in range(4):
            a, b = i * n // 4, (i + 1) * n // 4
            q.append(float((a_idx[b] - a_idx[a]) / (a_t[b] - a_t[a])))
        rep["rate_by_quarter_hz"] = q
    return rep


def lowpass_fir(fs: float, cutoff: float, transition: float,
                atten_db: float = 80.0) -> np.ndarray:
    """Windowed-sinc low-pass FIR (Kaiser window), odd length, unity DC gain.

    Kaiser's formulas: length from the attenuation and the transition width,
    beta from the attenuation (80 dB: beta 7.86)."""
    n = int(np.ceil((atten_db - 8.0) / (2.285 * 2.0 * np.pi * transition / fs)))
    n += 1 - (n % 2)
    beta = 0.1102 * (atten_db - 8.7)
    k = np.arange(n) - (n - 1) / 2.0
    h = (2.0 * cutoff / fs) * np.sinc(2.0 * cutoff / fs * k) * np.kaiser(n, beta)
    return h / h.sum()


def segments(t: np.ndarray, period: float) -> list[tuple[int, int]]:
    """[start, end) index ranges with no gap longer than 1.5 periods (a
    block missing from the log leaves a 676-sample hole)."""
    cuts = np.flatnonzero(np.diff(t) > 1.5 * period) + 1
    edges = np.concatenate([[0], cuts, [len(t)]])
    return [(int(a), int(b)) for a, b in zip(edges[:-1], edges[1:])]


def resample(timed: Timed, hz: float) -> tuple[np.ndarray, np.ndarray]:
    """Resample onto a uniform grid at hz, from the first sample.

    Puts several nodes on one time axis. Each sample keeps its own time
    (RD-4); values on the grid are linear interpolations between the two
    nearest samples. Linear interpolation alone loses at most 0.1 dB in the
    0-200 Hz band at 3200 Hz.

    - Lower target rate: always low-pass before decimating. A Kaiser-window
      FIR runs first, on each gap-free stretch, designed at the session's
      mean rate: -6 dB at 0.45 x hz, transition 0.1 x hz, so flat within
      0.001 dB up to 0.4 x hz and at least 79 dB down from 0.5 x hz (the
      new Nyquist frequency); same shape as the firmware raw preview.
    - Gaps (a block missing or rejected): grid points inside a gap are NaN,
      never interpolated across.
    """
    t = timed.t_s
    period = (t[-1] - t[0]) / (len(t) - 1)
    fs = 1.0 / period
    segs = segments(t, period)
    mg = timed.mg.copy()
    if hz < 0.95 * fs:
        h = lowpass_fir(fs, 0.45 * hz, 0.1 * hz)
        for a, b in segs:
            for i in range(3):
                # 'same' keeps the samples aligned (odd, symmetric FIR).
                mg[a:b, i] = np.convolve(mg[a:b, i], h, mode="same")
    grid = np.arange(t[0], t[-1], 1.0 / hz)
    out = np.full((len(grid), 3), np.nan)
    for a, b in segs:
        inside = (grid >= t[a]) & (grid <= t[b - 1])
        for i in range(3):
            out[inside, i] = np.interp(grid[inside], t[a:b], mg[a:b, i])
    return grid, out


def blocks_from_raw(raw: bytes) -> tuple[list[Block], dict[str, int]]:
    counts: dict[str, int] = {}
    good = []
    for off in range(0, len(raw) - BLOCK_SIZE + 1, BLOCK_SIZE):
        blk, why = check_block(raw[off:off + BLOCK_SIZE])
        counts[why] = counts.get(why, 0) + 1
        if blk is not None:
            good.append(blk)
    return good, counts


def print_report(timed: Timed, counts: dict[str, int]) -> None:
    rep = timed.report
    checks = ", ".join(f"{v} {k}" for k, v in sorted(counts.items()))
    print(f"Blocks: {checks}; {rep['gaps']} with GAP, {rep['missing_seq']} "
          f"missing; SESSION_END {'yes' if rep['session_end'] else 'no'}")
    print(f"Samples: {len(timed.t_s)}, time base "
          f"{'synced (UTC)' if timed.synced else 'node-local (since boot)'}")
    if "fitted_rate_hz" in rep:
        print(f"Timing: one fitted rate {rep['fitted_rate_hz']:.3f} Hz over "
              f"{rep['span_s']:.1f} s would be off by up to "
              f"{rep['fit_max_error_us']:.0f} µs; block-to-block jitter "
              f"{rep.get('local_jitter_us', 0):.1f} µs (samples are timed "
              "from the blocks, RD-4)")
    if "rate_by_quarter_hz" in rep:
        print("Rate by quarter: " + ", ".join(
            f"{r:.3f}" for r in rep["rate_by_quarter_hz"]) + " Hz")


# ---- Exports ------------------------------------------------------------


def export(raw: bytes, stem: Path, args, wheel: int = 0) -> None:
    blocks, counts = blocks_from_raw(raw)
    timed = time_samples(blocks)
    print_report(timed, counts)

    csv_path = stem.with_suffix(".csv")
    if args.resample:
        grid, mg = resample(timed, args.resample)
        data = np.column_stack([grid, mg])
        gaps = int(np.isnan(mg[:, 0]).sum())
        if gaps:
            print(f"  {gaps} grid points fall in gaps: written as nan",
                  file=sys.stderr)
        header = "t_s,x_mg,y_mg,z_mg"
    else:
        data = np.column_stack([timed.t_s, timed.mg])
        header = "t_s,x_mg,y_mg,z_mg"
    np.savetxt(csv_path, data, delimiter=",", header=header, comments="",
               fmt=["%.6f", "%.2f", "%.2f", "%.2f"])
    print(f"CSV: {csv_path} ({len(data)} rows)")

    replay = stem.with_suffix(".jsonl")
    write_replay(timed, replay, args, wheel)
    print(f"SISMO_web replay: {replay}")


def write_replay(timed: Timed, path: Path, args, wheel: int) -> None:
    """SISMO_web session file (SISMO_web docs/contract.md): a header line,
    then one accel message per block, t0 in seconds since the epoch and
    fs_hz the block's local rate."""
    sensor = args.sensor or WHEEL.get(wheel)
    if sensor not in ("FL", "FR", "RL", "RR"):
        print("  wheel not set on the node: replay uses sensor FL "
              "(set it with 'config --wheel', or give --sensor)",
              file=sys.stderr)
        sensor = "FL"
    if timed.synced:
        shift = 0.0
    else:
        start = args.epoch if args.epoch is not None else time.time()
        shift = start - timed.t_s[0]
        print(f"  node time not synced: replay starts at epoch "
              f"{start:.0f} (set with --epoch)", file=sys.stderr)

    with path.open("w", encoding="utf-8") as f:
        f.write(json.dumps({"type": "session", "contract_version": "1.5",
                            "source": "hardware", "simulated": [],
                            "sensors": [sensor]}) + "\n")
        pos = 0
        for b in sorted(timed.blocks, key=lambda x: x.seq):
            n = len(b.samples)
            t = timed.t_s[pos:pos + n]
            fs = (n - 1) / (t[-1] - t[0]) if n > 1 else float(b.rate_hz)
            msg = {"type": "accel", "sensor": sensor,
                   "t0": round(float(t[0] + shift), 6),
                   "fs_hz": round(float(fs), 3),
                   "samples": np.round(timed.mg[pos:pos + n], 1).tolist()}
            f.write(json.dumps(msg, separators=(",", ":")) + "\n")
            pos += n


def cmd_export(args) -> None:
    path = Path(args.file)
    stem = Path(args.out) / path.stem if args.out else path.with_suffix("")
    stem.parent.mkdir(parents=True, exist_ok=True)
    export(path.read_bytes(), stem, args)


# ---- Main ---------------------------------------------------------------


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(
        description="SISMO node tool: commands and session download over "
                    "USB (docs/protocol.md).")
    ap.add_argument("--port", help="serial port (default: find the node)")
    ap.add_argument("--timeout", type=float, default=4.0,
                    help="seconds to wait for an answer (default 4)")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("info", help="firmware, state, config, temperature")
    sub.add_parser("status", help="recording state")
    sub.add_parser("list", help="sessions on the node")
    p = sub.add_parser("start", help="start a recording")
    p.add_argument("--duration", type=int, default=0, help="seconds, 0 = "
                   "until stop")
    p.add_argument("--name", default="", help="up to 12 bytes")
    p.add_argument("--id", type=int, default=0, help="session ID, 0 = next")
    sub.add_parser("stop", help="stop the recording")
    p = sub.add_parser("config", help="show or set rate, range, identity")
    p.add_argument("--rate", type=int, choices=[1600, 3200])
    p.add_argument("--range", type=float, help="0.5, 1, 2 or 4 (g)")
    p.add_argument("--node", type=int, help="node ID 1-254")
    p.add_argument("--wheel", choices=["FL", "FR", "RL", "RR"])
    sub.add_parser("selftest", help="ADXL313, flash, TMP1075, index")
    p = sub.add_parser("erase", help="erase one session")
    p.add_argument("session", type=int)
    p = sub.add_parser("erase-all", help="erase every session")
    p.add_argument("--yes", action="store_true", help="no confirmation")
    sub.add_parser("reboot", help="reboot the node")
    for name, hlp in (("download", "download a session and export it"),
                      ("export", "export a downloaded .bin file")):
        p = sub.add_parser(name, help=hlp)
        if name == "download":
            p.add_argument("session", type=int)
            p.add_argument("--out", default="downloads",
                           help="folder (default: downloads)")
        else:
            p.add_argument("file")
            p.add_argument("--out", help="folder (default: next to file)")
        p.add_argument("--resample", type=float,
                       help="CSV on a uniform grid at this rate (Hz)")
        p.add_argument("--sensor", choices=["FL", "FR", "RL", "RR"],
                       help="replay sensor name (default: node's wheel)")
        p.add_argument("--epoch", type=float,
                       help="replay start, s since epoch, if not synced "
                            "(default: now)")

    args = ap.parse_args(argv)
    if args.cmd == "export":
        cmd_export(args)
        return

    node = Node(args.port, timeout=args.timeout)
    try:
        {"info": cmd_info, "status": cmd_status, "list": cmd_list,
         "start": cmd_start, "stop": cmd_stop, "config": cmd_config,
         "selftest": cmd_selftest, "erase": cmd_erase,
         "erase-all": cmd_erase_all, "reboot": cmd_reboot,
         "download": cmd_download}[args.cmd](node, args)
    except ProtocolError as exc:
        raise SystemExit(str(exc)) from None
    finally:
        if node.bad_frames:
            print(f"({node.bad_frames} damaged frames dropped)",
                  file=sys.stderr)
        node.close()


if __name__ == "__main__":
    main()
