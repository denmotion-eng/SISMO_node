# /// script
# requires-python = ">=3.10"
# dependencies = ["pyserial>=3.5", "numpy>=1.26", "bleak>=0.22"]
# ///
"""SISMO node PC tool (plan steps 7 and 8): commands, session download and
live preview, over USB or BLE.

Usage (uv installs the dependencies on first run):

    uv run tools/sismo_dl.py info
    uv run tools/sismo_dl.py list
    uv run tools/sismo_dl.py start [--duration S] [--name NAME]
    uv run tools/sismo_dl.py stop
    uv run tools/sismo_dl.py download SESSION_ID [--out DIR] [--resample HZ]
    uv run tools/sismo_dl.py export FILE.bin [--out DIR] [--resample HZ]
    uv run tools/sismo_dl.py --ble preview [--mode fft|raw] [--seconds S]
    uv run tools/sismo_dl.py --ble [--ble-name SISMO-1] list   (any command)
    uv run tools/sismo_dl.py --receiver [--node 1] list    (any command, via
                                                            SISMO receiver)
    uv run tools/sismo_dl.py receiver [--reboot | --uf2]
    uv run tools/sismo_dl.py --receiver start --all --id 31 --in 2
                                    (every ready node, 2 s ahead, step R7)
    uv run tools/sismo_dl.py dfu build/dfu_application.zip [--app-only]
                                    (firmware update over USB, step 10b)
    uv run tools/sismo_dl.py --help

Protocol: docs/protocol.md (frames, COBS over USB, one frame per GATT
write or notification over BLE). Log blocks:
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
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import sismo_smp as smp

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
    # Protocol 4 (step 10b, docs/dfu.md 5).
    "DFU_SMP": 0x62,
    # Protocol 3 (step 10a, docs/security.md 4).
    "PAIR_OPEN": 0x70, "BOND_LIST": 0x71, "UNPAIR": 0x72,
}
EVT_BULK_DATA = 0xE2
EVT_BULK_END = 0xE3
EVT_PREVIEW_FFT = 0xE0
EVT_PREVIEW_RAW = 0xE1

STATUS = {
    0x00: "OK", 0x01: "UNKNOWN_CMD", 0x02: "BAD_LENGTH", 0x03: "BAD_PARAM",
    0x04: "RECORDING", 0x05: "NOT_RECORDING", 0x06: "NOT_FOUND",
    0x07: "EXISTS", 0x08: "FLASH_FULL", 0x09: "FLASH_ERROR",
    0x0A: "SENSOR_ERROR", 0x0B: "UNSUPPORTED", 0x0C: "BAD_CONFIRM",
    0x0D: "BUSY", 0x0E: "NOT_SYNCED", 0x0F: "INTERNAL", 0x10: "USB_ONLY",
    # Answered by the SISMO receiver for a node (relay_protocol.md 3).
    0x20: "NO_NODE", 0x21: "NODE_LOST", 0x22: "RELAY_FULL",
    0x23: "RELAY_REFUSED", 0x24: "DOWNLOAD_ACTIVE", 0x25: "GPS_NOT_READY",
    0x26: "NOT_ALL_SYNCED", 0x27: "NO_CLOCK",
}
ERASE_ALL_CODE = 0x45524153
RANGE_G = {0: 0.5, 1: 1.0, 2: 2.0, 3: 4.0}
WHEEL = {0: "unset", 1: "FL", 2: "FR", 3: "RL", 4: "RR"}
STATE = {0: "idle", 1: "recording", 2: "waiting for start time",
         3: "downloading", 4: "DFU mode"}
BULK_REASON = {0: "done", 1: "aborted", 2: "flash error"}

# USB device of the node (CONFIG_CDC_ACM_SERIAL_VID / _PID).
USB_VID = 0x2FE3
USB_PID = 0x0004

# SISMO receiver (SISMO_receiver docs/relay_protocol.md): relay port on USB
# interface 0, text log on interface 2.
RECEIVER_PID = 0x0005
ADDR_RECEIVER = 0x00
ADDR_ALL = 0xFF
R_CMD = {
    "R_GET_VERSION": 0x80, "R_GET_STATUS": 0x81, "R_SCAN": 0x82,
    "R_GET_NODES": 0x83, "R_SET_NODES": 0x84, "R_SET_TIME": 0x85,
    "R_GET_TIME": 0x86, "R_GET_BONDS": 0x87, "R_UNPAIR": 0x88,
    "R_REBOOT": 0x8E, "R_ENTER_UF2": 0x8F,
}
R_EVT_NODE_STATE = 0xF0
R_EVT_SCAN_RESULT = 0xF1
R_EVT_START_RESULT = 0xF2
# R_START_RESULT outcome (relay protocol 3, SISMO_receiver RP-15).
START_OUTCOME = {0: "every node started", 1: "no node started",
                 2: "SPLIT: some nodes started, others refused",
                 3: "INCOMPLETE: a node did not answer, it may have started"}
LINK_STATE = {0: "connecting", 1: "setting up", 2: "ready"}
CLOCK_STATE = {0: "not set", 1: "locking", 2: "locked", 3: "holding",
               4: "free-running"}
# Node GET_TIME sync_state, as the receiver reports it (relay protocol 2,
# SISMO_receiver relay_protocol.md RP-14); 0xFF = not read yet.
SYNC_STATE = {0: "not synced", 1: "acquiring", 2: "locked", 0xFF: "unknown"}
# Link security and pairing errors (relay protocol 4, receiver R8, SISMO_node
# docs/security.md 5): pair_error is Zephyr's bt_security_err, or 0xFE.
LINK_SECURITY = {0: "not encrypted", 1: "encrypted", 2: "encrypted, bonded"}
PAIR_ERROR = {0: "none", 2: "key missing (the node dropped its bond)",
              6: "pairing refused (the node's window is closed)",
              9: "pairing refused, reason unspecified (as when the node's "
                 "window is closed)",
              0xFE: "no connection (the node filters the "
              "receiver out: no bond with it)"}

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
FLAG_SYNC_DEGRADED = 0x0008  # step 9c: synced, past the holdover limit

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
             or (p.product or "").startswith("SISMO node")]
    if not found:
        names = ", ".join(p.device for p in list_ports.comports()) or "none"
        raise SystemExit(f"No SISMO node found on USB (ports: {names}). "
                         "Connect the DK's nRF5340 USB connector, or give "
                         "--port.")
    if len(found) > 1:
        print(f"Several nodes found, using {found[0].device}",
              file=sys.stderr)
    return found[0].device


class Link:
    """Request/response on top of a transport (USB or BLE).

    A transport gives frames(timeout), a generator of node frames that ends
    after timeout seconds with nothing received, and _write(frame)."""

    port = ""
    max_frame = 0

    def __init__(self, timeout: float, retries: int):
        self.timeout = timeout
        self.retries = retries
        self.seq = int(time.time()) & 0xFF
        self.bad_frames = 0

    def frames(self, timeout: float):
        raise NotImplementedError

    def _write(self, frame: bytes) -> None:
        raise NotImplementedError

    def close(self) -> None:
        pass

    def request(self, name: str, payload: bytes = b"",
                ok_only: bool = True) -> Frame:
        """Send a request and wait for its response, with retries.

        State-changing commands are safe to retry (the node answers a
        repeat from its cache, protocol.md 2)."""
        cmd_id = CMD[name] if name in CMD else R_CMD[name]
        self.seq = (self.seq + 1) & 0xFF
        frame = build_request(cmd_id, self.seq, payload)
        for _ in range(self.retries):
            self._write(frame)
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
        self._write(build_request(CMD[name], self.seq, payload))


class Node(Link):
    """The node's USB serial port: COBS frames with 0x00 delimiters."""

    def __init__(self, port: str | None, timeout: float = 4.0,
                 retries: int = 3):
        import serial

        super().__init__(timeout, retries)
        self.port = port or find_port()
        self.ser = serial.Serial(self.port, 115200, timeout=0.05)
        self.ser.reset_input_buffer()
        self.buf = bytearray()

    def close(self) -> None:
        self.ser.close()

    def _write(self, frame: bytes) -> None:
        self.ser.write(b"\x00" + cobs_encode(frame) + b"\x00")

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


# ---- BLE link (docs/protocol.md 3.2) ------------------------------------

BLE_SERVICE = "60160001-02fa-4f83-9fde-2e1481c4853a"
BLE_COMMAND = "60160002-02fa-4f83-9fde-2e1481c4853a"
BLE_RESPONSE = "60160003-02fa-4f83-9fde-2e1481c4853a"
BLE_PREVIEW = "60160004-02fa-4f83-9fde-2e1481c4853a"
BLE_BULK = "60160005-02fa-4f83-9fde-2e1481c4853a"


class BleConnectError(Exception):
    """No node found, or the node refused this PC (a SystemExit raised in
    the bleak loop thread would end that thread instead)."""


class BleNode(Link):
    """The node over BLE (bleak): one frame per write or notification.

    bleak is asynchronous; its event loop runs in a background thread and
    notifications from the Response, Bulk and (with preview=True) Preview
    characteristics go into one queue, in arrival order."""

    def __init__(self, target: str | None, timeout: float = 4.0,
                 retries: int = 3, preview: bool = False):
        import asyncio
        import queue
        import threading

        super().__init__(timeout, retries)
        self.q: queue.Queue[bytes] = queue.Queue()
        self.loop = asyncio.new_event_loop()
        self.thread = threading.Thread(target=self.loop.run_forever,
                                       daemon=True)
        self.thread.start()
        try:
            self.client = self._run(self._connect(target, preview), 40.0)
        except BaseException as exc:
            # Stop the loop thread: a failed connect leaves nothing to close.
            self.loop.call_soon_threadsafe(self.loop.stop)
            if isinstance(exc, BleConnectError):
                raise SystemExit(str(exc)) from None
            raise
        self.max_frame = self.client.mtu_size - 3

    def _run(self, coro, timeout: float | None = None):
        import asyncio

        return asyncio.run_coroutine_threadsafe(coro, self.loop).result(
            timeout)

    async def _connect(self, target: str | None, preview: bool):
        from bleak import BleakClient, BleakScanner

        def match(dev, adv) -> bool:
            uuids = [u.lower() for u in adv.service_uuids]
            name = adv.local_name or dev.name or ""
            if target is None:
                return BLE_SERVICE in uuids
            return (name == target or dev.address.lower() == target.lower())

        dev = await BleakScanner.find_device_by_filter(match, timeout=15.0)
        if dev is None:
            raise BleConnectError(f"No SISMO node found over BLE"
                             f"{f' named {target}' if target else ''}.")
        self.port = f"BLE {dev.name or ''} {dev.address}".strip()
        self.address = dev.address
        chars = [BLE_RESPONSE, BLE_BULK] + ([BLE_PREVIEW] if preview else [])
        client = await self._open(BleakClient, dev, chars)
        if client is None:
            # Step 10a: the PC still holds a bond the node no longer has (the
            # node was unpaired or erased), so encryption fails and the link
            # drops. Forget the PC's bond and pair again, once.
            print("BLE: encryption failed; removing this PC's bond and pairing "
                  "again", file=sys.stderr)
            client = await self._open(BleakClient, dev, chars, unpair=True)
        if client is None:
            raise BleConnectError("BLE: the node refused this PC: open its pairing "
                             "window over USB (sismo_dl.py pair --open).")
        return client

    async def _open(self, client_cls, dev, chars, unpair: bool = False):
        """Connect, bond or encrypt, and subscribe; None if that fails."""
        client = client_cls(dev)
        if unpair:
            try:
                await client.unpair()
            except Exception:  # no bond to remove, or backend-specific
                pass
        await client.connect()
        # Commands and subscriptions need an encrypted link. Bond (Just
        # Works) or, once bonded, encrypt with the stored keys. A node whose
        # pairing window is closed refuses a new bond.
        try:
            await client.pair()
        except Exception as exc:  # bleak raises backend-specific errors
            print(f"BLE pairing failed ({exc})", file=sys.stderr)
        try:
            for uuid in chars:
                await client.start_notify(uuid, self._on_notify)
        except Exception:
            try:
                await client.disconnect()
            except Exception:
                pass
            return None
        return client

    def _on_notify(self, _char, data: bytearray) -> None:
        self.q.put(bytes(data))

    def close(self) -> None:
        if not self.loop.is_running():
            return  # closed already (dfu closes it before the reset)
        try:
            self._run(self.client.disconnect(), 10.0)
        finally:
            self.loop.call_soon_threadsafe(self.loop.stop)

    def _write(self, frame: bytes) -> None:
        self._run(self.client.write_gatt_char(BLE_COMMAND, frame,
                                              response=False), 10.0)

    def frames(self, timeout: float):
        import queue

        while True:
            try:
                raw = self.q.get(timeout=timeout)
            except queue.Empty:
                return
            try:
                yield parse_frame(raw)
            except ValueError:
                self.bad_frames += 1


# ---- Through the SISMO receiver (SISMO_receiver relay_protocol.md) -------


def envelope_wire(addr: int, frame: bytes) -> bytes:
    """00 | COBS(addr u8 | frame) | 00, host to receiver."""
    return b"\x00" + cobs_encode(bytes([addr & 0xFF]) + frame) + b"\x00"


def parse_envelope(enc: bytes) -> tuple[int, Frame]:
    """One COBS-encoded envelope from the receiver: (addr, frame).
    Raises ValueError if it is damaged (the frame's len and CRC)."""
    env = cobs_decode(enc)
    if len(env) < 8:
        raise ValueError("envelope too short")
    return env[0], parse_frame(env[1:])


def find_receiver_port() -> str:
    """The receiver's relay port: VID/PID 0x2FE3/0x0005, USB interface 0
    (interface 2 is its text log)."""
    from serial.tools import list_ports

    ports = [p for p in list_ports.comports()
             if p.vid == USB_VID and p.pid == RECEIVER_PID]
    # Linux and macOS give "...:1.0" for interface 0; Windows gives
    # "...:x.2" for interface 2 but no location for interface 0. So: the
    # port whose location names interface 0, or names no interface.
    def interface(p) -> int | None:
        loc = p.location or ""
        tail = loc.rsplit(".", 1)[-1] if ":" in loc else ""
        return int(tail) if tail.isdigit() else None

    relay = [p for p in ports if interface(p) in (0, None)]
    if not relay:
        names = ", ".join(f"{p.device} ({p.location})" for p in ports)
        raise SystemExit("No SISMO receiver relay port found on USB"
                         + (f" (receiver ports: {names}; give --port)"
                            if ports else "") + ".")
    return relay[0].device


class Receiver(Link):
    """A node through the SISMO receiver's relay port: every frame wrapped
    in an envelope with the node's address (relay_protocol.md 2).

    addr is the node_id the requests go to (0x00 the receiver itself).
    frames() yields only frames from that address; R_NODE_STATE events are
    reported on stderr, anything else is skipped."""

    max_frame = 495  # ATT MTU 498 - 3, the receiver's link to the node

    def __init__(self, port: str | None, node: int | None,
                 timeout: float = 4.0, retries: int = 3):
        import serial

        super().__init__(timeout, retries)
        dev = port or find_receiver_port()
        self.ser = serial.Serial(dev, 115200, timeout=0.05)
        self.ser.reset_input_buffer()
        self.buf = bytearray()
        self.other = 0  # frames for another address, skipped
        self.last_addr = ADDR_RECEIVER  # addr of the last frame yielded
        self.addr = ADDR_RECEIVER
        if node is None:
            ready = [n["node_id"] for n in receiver_status(self)["nodes"]
                     if n["link_state"] == 2]
            if len(ready) != 1:
                self.close()
                raise SystemExit(
                    f"{len(ready)} nodes ready on the receiver "
                    f"{sorted(ready)}: give --node." if ready else
                    "No node ready on the receiver.")
            node = ready[0]
        self.addr = node
        self.port = (f"{dev} (receiver)" if node == ADDR_RECEIVER else
                     f"{dev} via receiver, node {node}")

    def close(self) -> None:
        self.ser.close()

    def _write(self, frame: bytes) -> None:
        self.ser.write(envelope_wire(self.addr, frame))

    def frames(self, timeout: float):
        deadline = time.monotonic() + timeout
        while True:
            while (zero := self.buf.find(0)) >= 0:
                enc = bytes(self.buf[:zero])
                del self.buf[:zero + 1]
                if not enc:
                    continue
                try:
                    addr, frame = parse_envelope(enc)
                except ValueError:
                    self.bad_frames += 1
                    continue
                if addr == ADDR_RECEIVER and frame.id == R_EVT_NODE_STATE:
                    ev = parse_node_state(frame.payload)
                    if ev["link_state"] != 2:
                        note = f"down, reason 0x{ev['reason']:02X}"
                        if ev.get("pair_error"):
                            pe = ev["pair_error"]
                            note += (", " + PAIR_ERROR.get(pe, f"pair error "
                                                           f"{pe}"))
                    elif ev["sync_state"] is None:
                        note = "ready"
                    else:
                        sync = ev["sync_state"]
                        note = f"ready, {SYNC_STATE.get(sync, sync)}"
                    print(f"[receiver: node {ev['node_id']} {note}]",
                          file=sys.stderr)
                    if self.addr == ADDR_RECEIVER:
                        continue
                # A start-all's result, while collecting its answers.
                if (addr == ADDR_RECEIVER and frame.id == R_EVT_START_RESULT
                        and self.addr == ADDR_ALL):
                    self.last_addr = addr
                    yield frame
                    continue
                # To 0xFF, each node answers with its own addr.
                if addr != self.addr and not (
                        self.addr == ADDR_ALL and addr != ADDR_RECEIVER):
                    self.other += 1
                    continue
                self.last_addr = addr
                deadline = time.monotonic() + timeout
                yield frame
            if time.monotonic() > deadline:
                return
            data = self.ser.read(max(1, self.ser.in_waiting))
            if data:
                self.buf += data

    def request_all(self, name: str, payload: bytes, nodes: set[int],
                    want_result: bool = False
                    ) -> tuple[dict[int, Frame], dict | None]:
        """Send once to every ready node (addr 0xFF, relay_protocol.md
        4.3) and collect one answer per node, keyed by node ID (0xFF: the
        receiver answered for all). Not retried: a start must not be sent
        twice. With want_result, also wait for the receiver's
        R_START_RESULT of this request (REC_START_ALL, relay protocol 3);
        None if none came."""
        cmd_id = CMD[name]
        node, self.addr = self.addr, ADDR_ALL
        self.seq = (self.seq + 1) & 0xFF
        got: dict[int, Frame] = {}
        result = None
        try:
            self._write(build_request(cmd_id, self.seq, payload))
            for rsp in self.frames(self.timeout):
                if self.last_addr == ADDR_RECEIVER:
                    r = parse_start_result(rsp.payload)
                    if r["req_seq"] == self.seq:
                        result = r
                elif rsp.id == cmd_id and rsp.seq == self.seq:
                    got[self.last_addr] = rsp
                answered = ADDR_ALL in got or nodes <= set(got)
                if answered and (result is not None or not want_result):
                    break
        finally:
            self.addr = node
        return got, result

    def receiver_request(self, name: str, payload: bytes = b"",
                         ok_only: bool = True) -> Frame:
        """A receiver command (addr 0x00, relay_protocol.md 5)."""
        node, self.addr = self.addr, ADDR_RECEIVER
        try:
            return self.request(name, payload, ok_only)
        finally:
            self.addr = node


PPB_NONE = -0x80000000  # GET_TIME rate_ppb, slew_ppb before the clock is acquired


def parse_get_time(p: bytes) -> dict:
    """GET_TIME (protocol.md 5.5): 17 bytes, then (2027-01-01, same protocol
    version) i32 rate_ppb and i32 slew_ppb; those are None in a 17-byte answer
    or before the node's clock is acquired."""
    if len(p) < 17:
        raise ValueError(f"GET_TIME payload {len(p)} bytes, need 17")
    now_us, sync, corr, since = struct.unpack_from("<qBiI", p)
    rate = slew = None
    if len(p) >= 25:
        rate, slew = struct.unpack_from("<ii", p, 17)
        rate = None if rate == PPB_NONE else rate
        slew = None if slew == PPB_NONE else slew
    return {"now_us": now_us, "sync_state": sync, "last_correction_us": corr,
            "ms_since_sync": since, "rate_ppb": rate, "slew_ppb": slew}


def parse_node_state(p: bytes) -> dict:
    """R_NODE_STATE payload (SISMO_receiver relay_protocol.md 5.1).

    Relay protocol 1 (receiver R4, R5) sends 5 bytes; protocol 2 (R6) adds
    u8 sync_state (RP-14); protocol 4 (R8) u8 security and u8 pair_error.
    A field the form does not have is None; bytes past the known fields are
    ignored, so a later addition does not break.
    """
    if len(p) < 5:
        raise ValueError(f"R_NODE_STATE too short: {len(p)} bytes")
    nid, slot, state, why, wheel = struct.unpack_from("<BBBBB", p)
    return {"node_id": nid, "slot": slot, "link_state": state,
            "reason": why, "wheel": wheel,
            "sync_state": p[5] if len(p) >= 6 else None,
            "security": p[6] if len(p) >= 8 else None,
            "pair_error": p[7] if len(p) >= 8 else None}


def parse_start_result(p: bytes) -> dict:
    """R_START_RESULT payload (relay_protocol.md 5.1, relay protocol 3)."""
    seq, sid, at, outcome, count = struct.unpack_from("<BIqBB", p)
    nodes = {p[15 + 2 * i]: p[16 + 2 * i] for i in range(count)}
    return {"req_seq": seq, "session_id": sid, "start_at_us": at,
            "outcome": outcome, "nodes": nodes}


def describe_start_result(r: dict) -> str:
    out = START_OUTCOME.get(r["outcome"], f"outcome {r['outcome']}")
    per = ", ".join(f"node {n}: " + ("no answer" if s == 0xFF else
                                     STATUS.get(s, str(s)))
                    for n, s in sorted(r["nodes"].items()))
    return f"{out}" + (f" ({per})" if per else "")


def receiver_relay_protocol(rx: Receiver) -> int:
    """relay_protocol_version from R_GET_VERSION."""
    return rx.receiver_request("R_GET_VERSION").payload[3]


def receiver_status(rx: Receiver, relay_proto: int | None = None) -> dict:
    """R_GET_STATUS, decoded (relay protocol 1 to 4)."""
    if relay_proto is None:
        relay_proto = receiver_relay_protocol(rx)
    return parse_receiver_status(rx.receiver_request("R_GET_STATUS").payload,
                                 relay_proto)


def parse_receiver_status(p: bytes, relay_proto: int) -> dict:
    """R_GET_STATUS payload. Relay protocol 4 (R8) adds u8 security to each
    node entry (27 bytes) and the refused list at the end."""
    entry = 27 if relay_proto >= 4 else 26
    clock, scanning, count = struct.unpack_from("<BBB", p)
    nodes = []
    for i in range(count):
        # The last byte was reserved (0) in relay protocol 1 and is the
        # node's sync_state from protocol 2 (RP-14); 0 reads as not synced,
        # which was true before R6 anyway.
        (slot, nid, wheel, state, addr, atype, rssi, itv, phy, mtu, fwd,
         drop, sync) = struct.unpack_from("<BBBB6sBbHBHIIB", p,
                                          3 + entry * i)
        nodes.append({"slot": slot, "node_id": nid, "wheel": wheel,
                      "link_state": state,
                      "bt_addr": ":".join(f"{b:02X}" for b in addr[::-1]),
                      "random": bool(atype), "rssi": rssi,
                      "interval_ms": itv * 1.25, "phy_tx": phy & 0x0F,
                      "phy_rx": phy >> 4, "mtu": mtu, "forwarded": fwd,
                      "dropped": drop, "sync_state": sync,
                      "security": (p[3 + entry * i + 26] if entry == 27
                                   else None)})
    off = 3 + entry * count
    dups = []
    for i in range(p[off]):
        nid, addr, atype = struct.unpack_from("<B6sB", p, off + 1 + 8 * i)
        dups.append({"node_id": nid,
                     "bt_addr": ":".join(f"{b:02X}" for b in addr[::-1])})
    # Relay protocol 3 (R7): the last start-all, after the duplicates.
    last = None
    off += 1 + 8 * p[off]
    if off < len(p) and p[off] > 0:
        age_ms = struct.unpack_from("<I", p, off + 1)[0]
        last = parse_start_result(p[off + 5:off + 1 + p[off]])
        last["age_ms"] = age_ms
    # Relay protocol 4 (R8): the nodes in their 60 s back-off.
    refused = []
    if relay_proto >= 4 and off < len(p):
        off += 1 + p[off]
        for i in range(p[off]):
            nid, addr, atype, err = struct.unpack_from("<B6sBB", p,
                                                       off + 1 + 9 * i)
            refused.append({"node_id": nid,
                            "bt_addr": format_bt_addr(addr + bytes([atype])),
                            "pair_error": err})
    return {"clock_state": clock, "scanning": bool(scanning),
            "nodes": nodes, "duplicates": dups, "last_start": last,
            "refused": refused}


def parse_receiver_bonds(p: bytes) -> dict:
    """R_GET_BONDS payload (relay protocol 4): u8 count, u8 max, then count x
    (u8[6] addr, u8 type, u8 node_id last seen, 0 unknown)."""
    count, max_bonds = struct.unpack_from("<BB", p)
    bonds = []
    for i in range(count):
        raw = p[2 + 8 * i:10 + 8 * i]
        if len(raw) != 8:
            raise ProtocolError("R_GET_BONDS: payload too short")
        bonds.append({"bt_addr": format_bt_addr(raw[:7]), "node_id": raw[7]})
    return {"bonds": bonds, "max": max_bonds}


def parse_scan_result(p: bytes) -> dict:
    """R_SCAN_RESULT payload (relay_protocol.md 6), 26 bytes."""
    addr, atype, rssi, nid, flags, name = struct.unpack("<6sBbBB16s", p)
    return {"bt_addr": ":".join(f"{b:02X}" for b in addr[::-1]),
            "random": bool(atype), "rssi": rssi, "node_id": nid,
            "connected": bool(flags & 1), "listed": bool(flags & 2),
            "duplicate": bool(flags & 4), "name": fixed_str(name)}


def receiver_scan(rx: Receiver, seconds: int) -> None:
    """R_SCAN for seconds, printing each R_SCAN_RESULT as it comes."""
    rx.receiver_request("R_SCAN", struct.pack("<H", seconds))
    print(f"Scanning {seconds} s ...")
    seen = 0
    end = time.monotonic() + seconds + 1.0
    while time.monotonic() < end:
        for f in rx.frames(min(0.2, max(0.0, end - time.monotonic()))):
            if f.id != R_EVT_SCAN_RESULT:
                continue
            r = parse_scan_result(f.payload)
            seen += 1
            tags = [t for t in ("connected", "listed", "duplicate") if r[t]]
            print(f"  {r['name'] or '?':<16} node {r['node_id']:<3} "
                  f"{r['bt_addr']}{' (random)' if r['random'] else ''}, "
                  f"RSSI {r['rssi']} dBm"
                  f"{', ' + ', '.join(tags) if tags else ''}")
    print(f"{seen} node(s) seen")


def cmd_receiver(rx: Link, args) -> None:
    if not isinstance(rx, Receiver):
        raise SystemExit("Add --receiver.")
    if args.set_nodes is not None:
        ids = [int(x) for x in args.set_nodes.replace(",", " ").split()]
        if len(ids) > 8 or any(not 1 <= i <= 254 for i in ids):
            raise SystemExit("--set-nodes: up to 8 node IDs, 1-254.")
        rx.receiver_request("R_SET_NODES", bytes([len(ids)] + ids))
        args.nodes = True
    if args.nodes:
        p = rx.receiver_request("R_GET_NODES").payload
        ids = list(p[1:1 + p[0]])
        print("Node list   " + (", ".join(map(str, ids)) if ids else
                                "empty (any SISMO node)"))
        return
    if args.scan is not None:
        receiver_scan(rx, args.scan)
        return
    if args.bonds:
        b = parse_receiver_bonds(rx.receiver_request("R_GET_BONDS").payload)
        print(f"{len(b['bonds'])} of {b['max']} bonds on the receiver")
        for e in b["bonds"]:
            who = f"node {e['node_id']}" if e["node_id"] else "node unknown"
            print(f"  {e['bt_addr']}, {who}")
        return
    if args.unpair is not None or args.unpair_all:
        raw = (bytes(6) + bytes([UNPAIR_ALL]) if args.unpair_all else
               parse_bt_addr(args.unpair, args.type))
        left = rx.receiver_request("R_UNPAIR", raw).payload[0]
        what = "every bond" if args.unpair_all else format_bt_addr(raw)
        print(f"Receiver unpaired {what}; {left} bonds left")
        return
    if args.uf2 or args.reboot:
        name = "R_ENTER_UF2" if args.uf2 else "R_REBOOT"
        rx.receiver_request(name)
        print("Receiver rebooting" + (" into the UF2 bootloader (a USB "
                                      "drive appears)" if args.uf2 else ""))
        return
    p = rx.receiver_request("R_GET_VERSION").payload
    major, minor, patch, proto, extra, git, max_env, max_nodes = (
        struct.unpack("<BBBB8s8sHB", p))
    print(f"Receiver    {major}.{minor}.{patch}-{fixed_str(extra)} (git "
          f"{fixed_str(git)}), relay protocol {proto}, max envelope "
          f"{max_env} B, up to {max_nodes} nodes")
    st = receiver_status(rx, proto)
    print(f"Clock       {CLOCK_STATE.get(st['clock_state'], '?')}, "
          f"scanning {'yes' if st['scanning'] else 'no'}")
    if not st["nodes"]:
        print("Nodes       none connected")
    for n in st["nodes"]:
        print(f"Node {n['node_id']:<3}    slot {n['slot']}, "
              f"{LINK_STATE.get(n['link_state'], '?')}, "
              f"wheel {WHEEL.get(n['wheel'], n['wheel'])}, {n['bt_addr']}"
              f"{' (random)' if n['random'] else ''}, RSSI {n['rssi']} dBm, "
              f"interval {n['interval_ms']:.2f} ms, PHY tx {n['phy_tx']} "
              f"rx {n['phy_rx']}, MTU {n['mtu']}, events forwarded "
              f"{n['forwarded']}, dropped {n['dropped']}, "
              f"sync {SYNC_STATE.get(n['sync_state'], n['sync_state'])}"
              + ("" if n["security"] is None else
                 f", {LINK_SECURITY.get(n['security'], n['security'])}"))
    for r in st["refused"]:
        print(f"Refused     node {r['node_id']} at {r['bt_addr']}: "
              f"{PAIR_ERROR.get(r['pair_error'], r['pair_error'])}; "
              "retried within 60 s")
    for d in st["duplicates"]:
        print(f"Duplicate   node {d['node_id']} at {d['bt_addr']} (not "
              "connected)")
    if st["last_start"] is not None:
        ls = st["last_start"]
        print(f"Last start  session {ls['session_id']}, "
              f"{ls['age_ms'] / 1000:.0f} s ago: {describe_start_result(ls)}")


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
    t = parse_get_time(node.request("GET_TIME").payload)
    since = t["ms_since_sync"]
    ago = "never" if since == 0xFFFFFFFF else f"{since / 1000:.1f} s ago"
    rate = "" if t["rate_ppb"] is None else (
        f", rate {t['rate_ppb']:+d} ppb, slew {t['slew_ppb']:+d} ppb")
    print(f"Time        {t['now_us'] / 1e6:.6f} s "
          f"({SYNC_STATE.get(t['sync_state'], t['sync_state'])}; "
          f"last beacon {ago}, last correction "
          f"{t['last_correction_us']} µs{rate})")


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


START_ALLOW_UNSYNCED = 0x01   # REC_START start_flags bit 0 (protocol 2)
ST_BAD_LENGTH = 0x02
ST_NOT_SYNCED = 0x0E


def rec_start_payload(sid: int, duration: int, name: bytes,
                      flags: int | None) -> bytes:
    """REC_START request: protocol 2 with start_flags, or the protocol 1
    form (flags None)."""
    name = name[:12].ljust(12, b"\x00")
    if flags is None:
        return struct.pack("<II12s", sid, duration, name)
    return struct.pack("<II12sB", sid, duration, name, flags)


def start_recording(node: Link, sid: int, duration: int, name: bytes,
                    allow_unsynced: bool, confirm) -> tuple[int, int]:
    """Start a session (protocol.md 5.2). A node that is not locked to the
    receiver clock answers NOT_SYNCED unless allow_unsynced is set: then
    confirm(message) asks the user, and on yes the request is sent again
    with the flag. A protocol 1 node (BAD_LENGTH to the new form) gets the
    old form. Returns (session_id, first_block)."""
    flags = START_ALLOW_UNSYNCED if allow_unsynced else 0
    rsp = node.request("REC_START", rec_start_payload(sid, duration, name,
                                                      flags), ok_only=False)
    if rsp.status == ST_BAD_LENGTH:
        rsp = node.request("REC_START", rec_start_payload(
            sid, duration, name, None), ok_only=False)
    elif rsp.status == ST_NOT_SYNCED and not allow_unsynced:
        if not confirm("The node is not locked to the receiver clock: this "
                       "session would be timed in node time (us since boot), "
                       "not on the shared clock. Record anyway?"):
            raise SystemExit("Not started (use --allow-unsynced to skip "
                             "this question)")
        rsp = node.request("REC_START", rec_start_payload(
            sid, duration, name, START_ALLOW_UNSYNCED), ok_only=False)
    if rsp.status != 0:
        raise ProtocolError(
            f"REC_START: {STATUS.get(rsp.status, rsp.status)}")
    return struct.unpack("<II", rsp.payload)


def ask_yes_no(message: str) -> bool:
    """Ask on the terminal; no terminal means no."""
    if not sys.stdin.isatty():
        print(message)
        return False
    return input(f"{message} [y/N] ").strip().lower() in ("y", "yes")


def receiver_utc(rx: Receiver) -> tuple[int, int]:
    """R_GET_TIME: (receiver UTC now in us, clock_state)."""
    p = rx.receiver_request("R_GET_TIME").payload
    now_us, clock = struct.unpack_from("<qB", p)
    return now_us, clock


def start_all(rx: Link, args) -> None:
    """REC_START_ALL to every ready node through the receiver (protocol.md
    5.2, relay_protocol.md 4.3): the same ID, and with --in a common start
    time that many seconds ahead of the receiver clock (step R7)."""
    if not isinstance(rx, Receiver):
        raise SystemExit("start --all needs --receiver.")
    if args.id == 0:
        raise SystemExit("start --all needs --id: every node gets the same "
                         "session ID.")
    st = receiver_status(rx)
    ready = {n["node_id"] for n in st["nodes"] if n["link_state"] == 2}
    if not ready:
        raise SystemExit("No node ready on the receiver.")
    at = 0
    if args.in_s > 0:
        now_us, clock = receiver_utc(rx)
        if clock == 0:
            raise SystemExit("The receiver clock is not set: no common "
                             "start time.")
        at = now_us + round(args.in_s * 1e6)
    flags = START_ALLOW_UNSYNCED if args.allow_unsynced else 0
    payload = (rec_start_payload(args.id, args.duration, args.name.encode(),
                                 flags) + struct.pack("<q", at))
    got, result = rx.request_all("REC_START_ALL", payload, ready,
                                 want_result=True)
    if ADDR_ALL in got:
        s = got[ADDR_ALL].status
        raise SystemExit(f"REC_START_ALL: {STATUS.get(s, s)}")
    when = ("now" if at == 0 else
            f"at {datetime.fromtimestamp(at / 1e6, timezone.utc).isoformat()}"
            f" (in {args.in_s:g} s, receiver clock)")
    print(f"Start all, session {args.id}, {when}"
          + (f", for {args.duration} s" if args.duration else ""))
    failed = False
    for nid in sorted(ready | set(got)):
        rsp = got.get(nid)
        if rsp is None:
            print(f"  node {nid}: no answer")
            failed = True
        elif rsp.status == 0:
            sid, first = struct.unpack("<II", rsp.payload)
            print(f"  node {nid}: session {sid} from block {first}")
        else:
            print(f"  node {nid}: {STATUS.get(rsp.status, rsp.status)}")
            failed = True
    if any(r.status == 0x26 for r in got.values()):
        print("Not every node is locked to the receiver clock: none started "
              "(--allow-unsynced to start anyway).")
    if result is not None:
        print(f"Receiver: {describe_start_result(result)}")
        failed = failed or result["outcome"] != 0
    if failed:
        raise SystemExit(1)


def cmd_start(node: Node, args) -> None:
    if args.all:
        start_all(node, args)
        return
    if args.in_s > 0:
        raise SystemExit("--in needs --all.")
    sid, first = start_recording(node, args.id, args.duration,
                                 args.name.encode(), args.allow_unsynced,
                                 ask_yes_no)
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


# ---- BLE bonds (protocol 3, step 10a, docs/security.md 4) ---------------

BT_ADDR_TYPE = {0: "public", 1: "random"}
LINK_SECURITY = {0: "none", 1: "encrypted", 2: "encrypted, bonded"}
UNPAIR_ALL = 0xFF


def format_bt_addr(raw: bytes) -> str:
    """u8[6] little-endian address + u8 type, as Zephyr prints it."""
    text = ":".join(f"{b:02X}" for b in reversed(raw[:6]))
    return f"{text} ({BT_ADDR_TYPE.get(raw[6], raw[6])})"


def parse_bt_addr(text: str, addr_type: str = "random") -> bytes:
    """'C6:05:04:03:02:01' to u8[6] little-endian + u8 type."""
    parts = text.split(":")
    if len(parts) != 6:
        raise ValueError(f"{text!r}: not an address like C6:05:04:03:02:01")
    raw = bytes(int(p, 16) for p in reversed(parts))
    kind = {v: k for k, v in BT_ADDR_TYPE.items()}[addr_type]
    return raw + bytes([kind])


def parse_bond_list(payload: bytes) -> dict:
    count, max_bonds, window_s, link = struct.unpack_from("<BBHB", payload)
    bonds = [payload[5 + 7 * i:12 + 7 * i] for i in range(count)]
    if any(len(b) != 7 for b in bonds):
        raise ProtocolError("BOND_LIST: payload too short")
    return {"bonds": bonds, "max": max_bonds, "window_s": window_s,
            "link": link}


def cmd_pair(node: Node, args) -> None:
    window_s = 0 if args.close else args.open
    if window_s is None:
        raise SystemExit("pair: give --open [SECONDS] or --close")
    left = struct.unpack("<H", node.request(
        "PAIR_OPEN", struct.pack("<H", window_s)).payload)[0]
    if left:
        print(f"Pairing window open for {left} s: a central may bond now "
              f"(the window closes after one new bond)")
    else:
        print("Pairing window closed: bonded centrals only")


def cmd_bonds(node: Node, args) -> None:
    b = parse_bond_list(node.request("BOND_LIST").payload)
    window = f"open, {b['window_s']} s left" if b["window_s"] else "closed"
    print(f"{len(b['bonds'])} of {b['max']} bonds; pairing window {window}; "
          f"BLE link {LINK_SECURITY.get(b['link'], b['link'])}")
    for raw in b["bonds"]:
        print(f"  {format_bt_addr(raw)}")


def cmd_unpair(node: Node, args) -> None:
    if args.all:
        raw = bytes(6) + bytes([UNPAIR_ALL])
    elif args.addr:
        raw = parse_bt_addr(args.addr, args.type)
    else:
        raise SystemExit("unpair: give an address or --all")
    left = node.request("UNPAIR", raw).payload[0]
    what = "every bond" if args.all else format_bt_addr(raw)
    print(f"Unpaired {what}; {left} bonds left")


# ---- Firmware update (protocol 4, step 10b, docs/dfu.md) ----------------

# Largest SMP packet in one DFU_SMP request over USB (PROTO_DFU_SMP_MAX).
DFU_SMP_MAX_USB = 2048
# Largest request on the node's Command characteristic (step 10b-3; 64
# before), and the request frame's own bytes (build_request).
BLE_REQ_MAX = 495
REQ_OVERHEAD = 6
# The node waits up to 5 s for MCUmgr's reply (src/dfu/dfu_smp.c).
DFU_SMP_TIMEOUT = 8.0
# After the reset: MCUboot checks and installs (about 15 s for the app on
# the DK, docs/handoff.md 10b-1), then the USB port comes back.
DFU_BACK_TIMEOUT = 120.0


class Smp:
    """SMP calls through DFU_SMP (the node must be in DFU mode)."""

    def __init__(self, node: Link):
        self.node = node
        self.seq = 0

    def call(self, op: int, group: int, cmd: int, body: dict) -> dict:
        self.seq = (self.seq + 1) & 0xFF
        pkt = smp.smp_packet(op, group, cmd, self.seq, body)
        old = self.node.timeout
        self.node.timeout = max(old, DFU_SMP_TIMEOUT)
        try:
            rsp = self.node.request("DFU_SMP", pkt)
        finally:
            self.node.timeout = old
        try:
            return smp.smp_parse(rsp.payload, op, group, cmd, self.seq)
        except smp.SmpError as exc:
            raise ProtocolError(f"DFU_SMP: {exc}") from None

    def state(self) -> list[dict]:
        return self.call(smp.OP_READ, smp.GROUP_IMAGE, smp.IMG_STATE,
                         {}).get("images", [])

    def mark(self, image_hash: bytes) -> list[dict]:
        """Mark an uploaded image for install at the next reset."""
        return self.call(smp.OP_WRITE, smp.GROUP_IMAGE, smp.IMG_STATE,
                         {"hash": image_hash, "confirm": False}
                         ).get("images", [])

    def upload(self, img: smp.Image, max_packet: int, progress=None) -> None:
        total = len(img.data)
        first = smp.chunk_size(max_packet, img.image, total)
        later = smp.chunk_size(max_packet, img.image, total, first=False)
        sha = img.sha256
        off = 0
        stuck = 0
        while off < total:
            data = img.data[off:off + (first if off == 0 else later)]
            rsp = self.call(smp.OP_WRITE, smp.GROUP_IMAGE, smp.IMG_UPLOAD,
                            smp.upload_body(img.image, off, data, total, sha))
            nxt = rsp.get("off")
            if not isinstance(nxt, int) or not 0 <= nxt <= total:
                raise ProtocolError(f"upload: bad offset {nxt!r} after {off}")
            # The node answers where it wants the next chunk: after a lost
            # reply (the tool's retry) that may be another offset.
            stuck = stuck + 1 if nxt == off else 0
            if stuck > 3:
                raise ProtocolError(f"upload: no progress at offset {off}")
            off = nxt
            if progress:
                progress(off, total)


def describe_slots(images: list[dict]) -> str:
    lines = []
    for e in images:
        flags = [k for k in ("active", "confirmed", "pending", "permanent")
                 if e.get(k)]
        h = e.get("hash", b"")
        lines.append(f"  image {e.get('image', 0)} slot {e.get('slot')}: "
                     f"{e.get('version', '?')}, hash {h[:8].hex()}"
                     + (f" ({', '.join(flags)})" if flags else ""))
    return "\n".join(lines) if lines else "  (no images listed)"


def slot_hash(images: list[dict], image: int, slot: int) -> bytes | None:
    for e in images:
        if e.get("image", 0) == image and e.get("slot") == slot:
            return e.get("hash")
    return None


def wait_node_back(port: str, timeout: float) -> tuple[Node, float]:
    """Reopen the node's USB port after its reset; seconds it took."""
    import serial

    t0 = time.monotonic()
    time.sleep(1.0)  # let the port go away first
    while time.monotonic() - t0 < timeout:
        try:
            node = Node(port, timeout=2.0, retries=1)
        except (serial.SerialException, OSError):
            time.sleep(0.25)
            continue
        try:
            node.request("GET_VERSION")
            return node, time.monotonic() - t0
        except ProtocolError:
            node.close()
            time.sleep(0.25)
    raise SystemExit(f"dfu: the node did not come back within {timeout:.0f} s")


def dfu_max_packet(node: Link) -> int:
    """Largest SMP packet one DFU_SMP request carries over this link
    (protocol.md 5.6): 2,048 over USB; over BLE the request limit (495, and
    the ATT MTU - 3); through the receiver also its input limit
    (R_GET_VERSION max_envelope_len, the envelope's address byte off)."""
    if isinstance(node, Node):
        return DFU_SMP_MAX_USB
    frame = min(node.max_frame, BLE_REQ_MAX)
    if isinstance(node, Receiver):
        p = node.receiver_request("R_GET_VERSION").payload
        frame = min(frame, struct.unpack_from("<H", p, 20)[0] - 1)
    return frame - REQ_OVERHEAD


def wait_ble_back(address: str, timeout: float) -> tuple[BleNode, float]:
    """Connect again to the node over BLE after its reset."""
    t0 = time.monotonic()
    time.sleep(1.0)
    while time.monotonic() - t0 < timeout:
        try:
            node = BleNode(address, timeout=2.0, retries=1)
        # Not advertising yet, or refused: bleak raises backend errors.
        except (SystemExit, Exception):  # noqa: BLE001
            time.sleep(1.0)
            continue
        try:
            node.request("GET_VERSION")
            return node, time.monotonic() - t0
        except ProtocolError:
            node.close()
            time.sleep(1.0)
    raise SystemExit(f"dfu: the node did not come back within {timeout:.0f} s")


def wait_relay_back(rx: Receiver, timeout: float) -> tuple[Receiver, float]:
    """Wait until the receiver has the node ready again after its reset
    (the receiver reconnects on its own; until then NO_NODE)."""
    t0 = time.monotonic()
    old = rx.timeout, rx.retries
    rx.timeout, rx.retries = 2.0, 1
    try:
        time.sleep(1.0)
        while time.monotonic() - t0 < timeout:
            try:
                rx.request("GET_VERSION")
                return rx, time.monotonic() - t0
            except ProtocolError:
                time.sleep(0.5)
    finally:
        rx.timeout, rx.retries = old
    raise SystemExit(f"dfu: the node did not come back within {timeout:.0f} s")


def wait_back(node: Link, timeout: float) -> tuple[Link, float]:
    """After REBOOT: the same link to the node, open again."""
    if isinstance(node, Receiver):
        return wait_relay_back(node, timeout)
    node.close()
    if isinstance(node, BleNode):
        return wait_ble_back(node.address, timeout)
    return wait_node_back(node.port, timeout)


def cmd_dfu(node: Link, args) -> None:
    try:
        images = smp.load_images(args.file)
    except (OSError, ValueError, KeyError) as exc:
        raise SystemExit(f"dfu: {args.file}: {exc}") from None
    if args.app_only:
        images = [i for i in images if i.image == 0]
    if not images:
        raise SystemExit("dfu: no image to upload")

    ver = get_version(node)
    if ver["protocol"] < 4:
        raise SystemExit(f"dfu: the node speaks protocol {ver['protocol']}; "
                         "updates need protocol 4 (step 10b): flash it by SWD")
    st = get_status(node)
    if st["state"] in ("recording", "waiting for start time", "downloading"):
        raise SystemExit(f"dfu: the node is {st['state']}: stop it first")
    print(f"Node {ver['version']} (git {ver['git']}), protocol "
          f"{ver['protocol']}")
    for img in images:
        where = f", board {img.board}" if img.board else ""
        print(f"Image {img.image}: {img.name}, {len(img.data)} B, version "
              f"{img.version}, hash {img.hash[:8].hex()}{where}")
    max_packet = dfu_max_packet(node)
    try:
        chunk = smp.chunk_size(max_packet, 0, max(len(i.data) for i in images),
                               first=False)
    except ValueError:
        raise SystemExit(f"dfu: this link carries requests of up to "
                         f"{max_packet + REQ_OVERHEAD} bytes, too small for an "
                         "upload (a receiver before step 10b-3 takes 64: "
                         "update it)") from None
    print(f"Over {node.port}: SMP packets up to {max_packet} B, chunks of "
          f"{chunk} B")

    node.request("ENTER_DFU")
    s = Smp(node)
    before = s.state()
    print("Slots before:\n" + describe_slots(before))
    # An image already running cannot be marked for install (SMP rc 33):
    # skip it. Only the app's running hash is listed (image 0 slot 0); the
    # network core image is always sent.
    running = [i for i in images if slot_hash(before, i.image, 0) == i.hash]
    for img in running:
        print(f"Image {img.image} is running already: not sent")
    images = [i for i in images if i not in running]
    if not images:
        node.request("REBOOT")  # leave DFU mode
        print("Nothing to update")
        return

    t_all = time.monotonic()
    for img in images:
        t0 = time.monotonic()
        last = [0.0]

        def progress(off: int, total: int, t0=t0, last=last,
                     n=img.image) -> None:
            now = time.monotonic()
            if now - last[0] >= 1.0 or off == total:
                last[0] = now
                rate = off / max(now - t0, 1e-6) / 1000.0
                print(f"\r  image {n}: {off}/{total} B "
                      f"({100 * off // total} %), {rate:.1f} kB/s",
                      end="", flush=True)

        try:
            s.upload(img, max_packet, progress)
        except ProtocolError as exc:
            if isinstance(node, Node):
                raise
            raise ProtocolError(f"{exc} (a node before step 10b-3 takes BLE "
                                "requests of up to 64 bytes only: update it "
                                "over USB)") from None
        dt = time.monotonic() - t0
        print(f"\n  image {img.image} uploaded in {dt:.1f} s "
              f"({len(img.data) / dt / 1000.0:.1f} kB/s)")
    up_s = time.monotonic() - t_all

    after = s.state()
    for img in images:
        if slot_hash(after, img.image, 1) != img.hash:
            print("Slots after the upload:\n" + describe_slots(after))
            raise SystemExit(f"dfu: image {img.image} in the secondary slot "
                             "does not have the uploaded hash")
    for img in images:
        after = s.mark(img.hash)
    print("Slots marked:\n" + describe_slots(after))
    if args.no_reboot:
        print(f"Uploaded in {up_s:.1f} s; installed at the next reset")
        return

    node.request("REBOOT")
    print("Node resetting: MCUboot checks the images and installs them")
    back, back_s = wait_back(node, DFU_BACK_TIMEOUT)
    try:
        back.timeout = args.timeout
        back.retries = 3
        back.request("ENTER_DFU")
        now = Smp(back).state()
        print(f"Back after {back_s:.1f} s. Slots now:\n" + describe_slots(now))
        missing = [i.image for i in images
                   if slot_hash(now, i.image, 0) != i.hash and i.image == 0]
        # The network core image is copied out of its slot by MCUboot and
        # is not listed as running: the app cannot read its version (check
        # it by behaviour, docs/handoff.md 10b-4).
        back.request("REBOOT")  # leave DFU mode
        if missing:
            raise SystemExit("dfu: not installed (MCUboot refused it or kept "
                             "the old image): image " +
                             ", ".join(map(str, missing)))
        print(f"Installed: upload {up_s:.1f} s, reset to back {back_s:.1f} s")
    finally:
        back.close()


# ---- Live preview (docs/protocol.md 5.7) --------------------------------

PREVIEW_HDR = "<IqHIB"            # frame, t_us, rate_hz, rate_mhz, axis
PREVIEW_HDR_LEN = struct.calcsize(PREVIEW_HDR)  # 19
PREVIEW_MODE = {"off": 0, "fft": 1, "raw": 2}
AXES = "xyz"
FFT_N = 2048

assert PREVIEW_HDR_LEN == 19


@dataclass
class PreviewEvent:
    kind: str                      # "fft" or "raw"
    seq: int
    frame: int
    t_us: int
    rate_hz: int
    rate_mhz: int
    axis: int
    first_bin: int = 0
    n_bins: int = 0
    n_fft: int = FFT_N
    scale: int = 0
    mag_mg: np.ndarray | None = None   # FFT magnitudes, mg
    lsb_per_g: int = 0
    samples: np.ndarray | None = None  # raw, (n, 3) counts

    @property
    def rate(self) -> float:
        """Measured input rate (RD-5), nominal if not measured yet."""
        return self.rate_mhz / 1000 if self.rate_mhz else float(self.rate_hz)

    def bin_hz(self, k: int | np.ndarray):
        return k * self.rate / self.n_fft


def decode_preview(fr: Frame) -> PreviewEvent:
    """PREVIEW_FFT or PREVIEW_RAW event; raises ValueError otherwise."""
    p = fr.payload
    if fr.id not in (EVT_PREVIEW_FFT, EVT_PREVIEW_RAW) or len(p) < 19:
        raise ValueError("not a preview event")
    frame, t_us, rate_hz, rate_mhz, axis = struct.unpack_from(PREVIEW_HDR, p)
    ev = PreviewEvent("fft" if fr.id == EVT_PREVIEW_FFT else "raw", fr.seq,
                      frame, t_us, rate_hz, rate_mhz, axis)
    body = p[PREVIEW_HDR_LEN:]
    if ev.kind == "fft":
        ev.n_fft, ev.first_bin, ev.n_bins, ev.scale = struct.unpack_from(
            "<HHHB", body)
        vals = body[7:]
        if ev.scale == 0:
            v = np.frombuffer(vals, "<u2", ev.n_bins).astype(float)
            ev.mag_mg = v / 10.0                    # 0.1 mg units
        else:
            v = np.frombuffer(vals, "u1", ev.n_bins).astype(float)
            ev.mag_mg = np.where(v > 0, 0.01 * 10 ** (v / 40.0), 0.0)
    else:
        ev.lsb_per_g, n = struct.unpack_from("<HH", body)
        ev.samples = np.frombuffer(body[4:], "<i2", 3 * n).reshape(n, 3)
    return ev


def get_preview(node: Link) -> dict:
    mode, axes, fft_max, scale, raw_rate = struct.unpack(
        "<BBHBH", node.request("GET_PREVIEW").payload)
    return {"mode": mode, "axes": axes, "fft_max_hz": fft_max,
            "fft_scale": scale, "raw_rate_hz": raw_rate}


def set_preview(node: Link, cfg: dict) -> None:
    node.request("SET_PREVIEW", struct.pack(
        "<BBHBH", cfg["mode"], cfg["axes"], cfg["fft_max_hz"],
        cfg["fft_scale"], cfg["raw_rate_hz"]))


def cmd_preview(node: Link, args) -> None:
    if not isinstance(node, (BleNode, Receiver)):
        raise SystemExit("The live preview is sent over BLE only: add --ble "
                         "or --receiver.")
    cfg = get_preview(node)
    if args.mode is not None:
        cfg["mode"] = PREVIEW_MODE[args.mode]
    if args.axes is not None:
        cfg["axes"] = sum(1 << AXES.index(c) for c in set(args.axes))
    if args.max_hz is not None:
        cfg["fft_max_hz"] = args.max_hz
    if args.scale is not None:
        cfg["fft_scale"] = 0 if args.scale == "lin" else 1
    if args.raw_rate is not None:
        cfg["raw_rate_hz"] = args.raw_rate
    set_preview(node, cfg)
    mode = {v: k for k, v in PREVIEW_MODE.items()}[cfg["mode"]]
    rate = struct.unpack("<H", node.request("GET_RATE").payload)[0]
    print(f"Preview {mode}, axes "
          f"{''.join(a for i, a in enumerate(AXES) if cfg['axes'] >> i & 1)}"
          f", FFT 0-{cfg['fft_max_hz']} Hz "
          f"{'linear' if cfg['fft_scale'] == 0 else 'log'}, raw "
          f"{cfg['raw_rate_hz']} Hz; sensor {rate} Hz nominal, "
          f"max frame {node.max_frame} B")
    if cfg["mode"] == 0:
        return

    out = open(args.out, "w", encoding="utf-8") if args.out else None
    total_bins = min(cfg["fft_max_hz"] * FFT_N // rate + 1, FFT_N // 2 + 1)
    spectra: dict[tuple[int, int], np.ndarray] = {}
    raw_buf: list[np.ndarray] = []
    raw_t: list[int] = []
    n_evt = n_bytes = lost = 0
    last_seq: int | None = None
    last_print = time.monotonic()
    t_end = time.monotonic() + args.seconds
    first_ev: PreviewEvent | None = None
    last_ev: PreviewEvent | None = None
    while time.monotonic() < t_end:
        for fr in node.frames(1.0):
            if fr.id not in (EVT_PREVIEW_FFT, EVT_PREVIEW_RAW):
                continue
            ev = decode_preview(fr)
            n_evt += 1
            n_bytes += len(fr.payload) + 7
            if last_seq is not None and ev.seq != (last_seq + 1) & 0xFF:
                lost += (ev.seq - last_seq - 1) & 0xFF
            last_seq = ev.seq
            first_ev = first_ev or ev
            last_ev = ev
            if out:
                rec = {"kind": ev.kind, "seq": ev.seq, "frame": ev.frame,
                       "t_us": ev.t_us, "rate_hz": ev.rate_hz,
                       "rate_mhz": ev.rate_mhz, "axis": ev.axis}
                if ev.kind == "fft":
                    rec.update(first_bin=ev.first_bin,
                               mag_mg=np.round(ev.mag_mg, 2).tolist())
                else:
                    rec.update(lsb_per_g=ev.lsb_per_g,
                               samples=ev.samples.tolist())
                out.write(json.dumps(rec) + "\n")
            if ev.kind == "fft":
                key = (ev.frame, ev.axis)
                spec = spectra.setdefault(key, np.full(total_bins, np.nan))
                spec[ev.first_bin:ev.first_bin + ev.n_bins] = ev.mag_mg
                if ev.first_bin + ev.n_bins >= total_bins:
                    s = spectra.pop(key)
                    k = int(np.nanargmax(s[1:])) + 1     # skip DC
                    print(f"  frame {ev.frame:5}  t {ev.t_us / 1e6:9.3f} s  "
                          f"{AXES[ev.axis]}: peak {ev.bin_hz(k):6.2f} Hz "
                          f"{s[k]:8.2f} mg  (fs {ev.rate:.3f} Hz)")
            else:
                raw_buf.append(ev.samples)
                raw_t.append(ev.t_us)
                if time.monotonic() - last_print >= 1.0 and len(raw_t) > 1:
                    x = np.concatenate(raw_buf) * 1000.0 / ev.lsb_per_g
                    out_rate = (len(x) - len(ev.samples)) / (
                        (raw_t[-1] - raw_t[0]) / 1e6)
                    mean = x.mean(axis=0)
                    rms = x.std(axis=0)
                    print(f"  t {ev.t_us / 1e6:9.3f} s  {len(x)} samples at "
                          f"{out_rate:.2f} Hz  mean x {mean[0]:7.1f} y "
                          f"{mean[1]:7.1f} z {mean[2]:7.1f} mg  ac rms "
                          f"{rms[0]:6.2f} {rms[1]:6.2f} {rms[2]:6.2f} mg")
                    raw_buf.clear()
                    raw_t.clear()
                    last_print = time.monotonic()
            if time.monotonic() >= t_end:
                break
    if out:
        out.close()
    if first_ev is None or last_ev is None:
        raise SystemExit("No preview event received.")
    span = max((last_ev.t_us - first_ev.t_us) / 1e6, 1e-6)
    print(f"{n_evt} events, {lost} lost, {n_bytes / span:.0f} B/s over "
          f"{span:.1f} s of node time")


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
                 "degraded": sum(1 for b in blocks
                                 if b.flags & FLAG_SYNC_DEGRADED),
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
    if rep.get("degraded", 0):
        print(f"Sync: {rep['degraded']} blocks SYNC_DEGRADED (over 5 min "
              "without a beacon: still receiver time, accuracy not guaranteed)")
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
        description="SISMO node tool: commands, session download and live "
                    "preview over USB or BLE (docs/protocol.md).")
    ap.add_argument("--port", help="serial port (default: find the node)")
    ap.add_argument("--ble", action="store_true",
                    help="use BLE instead of USB")
    ap.add_argument("--ble-name", help="BLE: advertised name (e.g. SISMO-1) or "
                    "address (default: first SISMO node found)")
    ap.add_argument("--receiver", action="store_true",
                    help="go through the SISMO receiver (USB relay port)")
    ap.add_argument("--node", type=int, dest="via_node", metavar="NODE",
                    help="receiver: node ID to talk to (default: the only "
                         "ready node)")
    ap.add_argument("--timeout", type=float, default=4.0,
                    help="seconds to wait for an answer (default 4)")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("receiver", help="receiver version, status and "
                       "nodes (with --receiver)")
    p.add_argument("--reboot", action="store_true", help="reboot it")
    p.add_argument("--uf2", action="store_true",
                   help="reboot it into the UF2 bootloader")
    p.add_argument("--scan", type=int, metavar="SECONDS",
                   help="scan for SISMO nodes and list what it sees")
    p.add_argument("--nodes", action="store_true",
                   help="show the node list it connects to")
    p.add_argument("--set-nodes", metavar="IDS",
                   help='set the node list, e.g. "1,2,3,4" ("" = any node)')
    p.add_argument("--bonds", action="store_true",
                   help="list the receiver's bonds with the nodes")
    p.add_argument("--unpair", metavar="ADDR",
                   help="delete the receiver's bond with this node address")
    p.add_argument("--type", choices=["random", "public"], default="random",
                   help="with --unpair: address type (default random)")
    p.add_argument("--unpair-all", action="store_true",
                   help="delete every bond of the receiver")

    sub.add_parser("info", help="firmware, state, config, temperature")
    sub.add_parser("status", help="recording state")
    sub.add_parser("list", help="sessions on the node")
    p = sub.add_parser("start", help="start a recording")
    p.add_argument("--duration", type=int, default=0, help="seconds, 0 = "
                   "until stop")
    p.add_argument("--name", default="", help="up to 12 bytes")
    p.add_argument("--id", type=int, default=0, help="session ID, 0 = next")
    p.add_argument("--allow-unsynced", action="store_true",
                   help="start even if the node is not locked to the "
                   "receiver clock, without asking")
    p.add_argument("--all", action="store_true",
                   help="receiver: every ready node at once (REC_START_ALL, "
                   "needs --id)")
    p.add_argument("--in", type=float, default=0.0, dest="in_s",
                   metavar="SECONDS", help="with --all: start this many "
                   "seconds ahead on the receiver clock (0.2 to 60; "
                   "0 = now)")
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
    p = sub.add_parser("pair", help="open or close the BLE pairing window "
                       "(USB only)")
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--open", type=int, nargs="?", const=120, metavar="SECONDS",
                   help="open it (default 120 s, at most 600)")
    g.add_argument("--close", action="store_true", help="close it")
    sub.add_parser("bonds", help="BLE bonds and the pairing window")
    p = sub.add_parser("unpair", help="delete a BLE bond (USB only)")
    p.add_argument("addr", nargs="?", help="address, e.g. C6:05:04:03:02:01")
    p.add_argument("--type", choices=["random", "public"], default="random",
                   help="address type (default random)")
    p.add_argument("--all", action="store_true", help="every bond")
    p = sub.add_parser("dfu", help="firmware update: upload signed images, "
                       "install, check (USB, --ble or --receiver; step 10b)")
    p.add_argument("file", help="build/dfu_application.zip, or one signed "
                   "app image (.bin)")
    p.add_argument("--app-only", action="store_true",
                   help="from the zip, the app-core image only")
    p.add_argument("--no-reboot", action="store_true",
                   help="upload and mark only; install at the next reset")
    p = sub.add_parser("preview", help="show the live preview (BLE only)")
    p.add_argument("--seconds", type=float, default=10.0,
                   help="how long to listen (default 10)")
    p.add_argument("--mode", choices=list(PREVIEW_MODE),
                   help="set the preview mode first (saved on the node)")
    p.add_argument("--axes", help="FFT axes, e.g. xyz or z")
    p.add_argument("--max-hz", type=int, help="FFT band upper edge, 1-200")
    p.add_argument("--scale", choices=["lin", "log"], help="FFT scale")
    p.add_argument("--raw-rate", type=int, choices=[100, 200, 400],
                   help="decimated raw rate")
    p.add_argument("--out", help="also write every event to this .jsonl")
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

    if args.cmd == "receiver":
        args.receiver = True
    if args.receiver:
        node: Link = Receiver(
            args.port,
            ADDR_RECEIVER if (args.cmd == "receiver" or
                              (args.cmd == "start" and args.all))
            else args.via_node,
            timeout=args.timeout)
    elif args.ble:
        node = BleNode(args.ble_name, timeout=args.timeout,
                       preview=(args.cmd == "preview"))
    else:
        node = Node(args.port, timeout=args.timeout)
    try:
        {"info": cmd_info, "status": cmd_status, "list": cmd_list,
         "start": cmd_start, "stop": cmd_stop, "config": cmd_config,
         "selftest": cmd_selftest, "erase": cmd_erase,
         "erase-all": cmd_erase_all, "reboot": cmd_reboot,
         "pair": cmd_pair, "bonds": cmd_bonds, "unpair": cmd_unpair,
         "download": cmd_download, "preview": cmd_preview,
         "receiver": cmd_receiver, "dfu": cmd_dfu}[args.cmd](node, args)
    except ProtocolError as exc:
        raise SystemExit(str(exc)) from None
    finally:
        if node.bad_frames:
            print(f"({node.bad_frames} damaged frames dropped)",
                  file=sys.stderr)
        node.close()


if __name__ == "__main__":
    main()
