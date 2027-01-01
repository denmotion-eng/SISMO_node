"""Tests for tools/sismo_dl.py (no node needed).

Run: uv run --with pytest --with numpy --with pyserial pytest tools -q
"""

import random
import struct
import zlib

import numpy as np
import pytest

import sismo_dl as s


def make_block(seq, sample_index, t0_us, samples, flags=0, sid=7):
    """A log block as the node writes it (log_format.md 3)."""
    payload = np.asarray(samples, dtype="<i2").tobytes()
    hdr = struct.pack("<IBBHIIqIHHBBH", s.BLOCK_MAGIC, 1, 40, flags, sid, seq,
                      int(round(t0_us)), sample_index, 3200, 1024, 3, 1,
                      len(samples))
    crc = zlib.crc32(hdr + payload)
    return (hdr + struct.pack("<I", crc) + payload).ljust(s.BLOCK_SIZE,
                                                          b"\xff")


def make_session(rate_of, n_blocks, signal, missing=()):
    """Blocks whose real rate follows rate_of(seq); samples from
    signal(t_seconds) as (n, 3) mg, stored at 1024 LSB/g."""
    raw = []
    idx = 0
    t_us = 1.0e6
    for seq in range(n_blocks):
        n = s.SAMPLES_PER_BLOCK
        rate = rate_of(seq)
        t = (t_us + np.arange(n) * 1e6 / rate) / 1e6
        smp = np.round(signal(t) * 1.024).astype(np.int16)
        flags = s.FLAG_SESSION_END if seq == n_blocks - 1 else 0
        if seq not in missing:
            raw.append(make_block(seq, idx, t_us, smp, flags))
        else:
            raw.append(b"\xff" * s.BLOCK_SIZE)
        idx += n
        t_us += n * 1e6 / rate
    return b"".join(raw)


def test_cobs_round_trip():
    rng = random.Random(1)
    for n in list(range(600)) + [4200]:
        data = bytes(rng.choice([0, 0, 1, 255, rng.randrange(256)])
                     for _ in range(n))
        enc = s.cobs_encode(data)
        assert 0 not in enc
        assert s.cobs_decode(enc) == data


def test_crc16_check_value():
    # CRC-16/CCITT-FALSE check value (protocol.md 2).
    assert s.crc16(b"123456789") == 0x29B1


def test_frame_crc_rejected():
    body = struct.pack("<HBBBH", 9, 0x40, 1, 0, 3200)
    raw = body + struct.pack("<H", s.crc16(body))
    assert s.parse_frame(raw).payload == struct.pack("<H", 3200)
    with pytest.raises(ValueError):
        s.parse_frame(raw[:-1] + bytes([raw[-1] ^ 1]))


def test_bad_block_rejected():
    blk = bytearray(make_block(0, 0, 0, np.zeros((676, 3))))
    assert s.check_block(bytes(blk))[1] == "ok"
    blk[100] ^= 1
    assert s.check_block(bytes(blk)) == (None, "bad CRC")
    assert s.check_block(b"\xff" * s.BLOCK_SIZE) == (None, "erased")


def test_timing_follows_drifting_rate():
    # Rate wanders 3299 -> 3301 Hz: interpolation between block t0s
    # follows it; one fitted rate would not.
    raw = make_session(lambda q: 3299 + 2 * q / 39, 40,
                       lambda t: np.zeros((len(t), 3)))
    blocks, counts = s.blocks_from_raw(raw)
    timed = s.time_samples(blocks)
    assert counts == {"ok": 40}
    # True time of each sample, rebuilt the way make_session made it.
    true_t = []
    t_us = 1.0e6
    for q in range(40):
        rate = 3299 + 2 * q / 39
        true_t.append((t_us + np.arange(676) * 1e6 / rate) / 1e6)
        t_us += 676 * 1e6 / rate
    err = np.abs(timed.t_s - np.concatenate(true_t))
    # Between block timestamps: within the 1 us t0 rounding.
    assert err[:-676].max() < 2e-6
    # Last block: extrapolated at the mean rate of the last 8 blocks (to
    # average out the 15-26 us t0 jitter); this test drifts 7x faster than
    # the DK measured, which still leaves only ~12 us at the very end.
    assert err[-676:].max() < 20e-6
    assert timed.report["fit_max_error_us"] > 100


def test_resample_low_pass_and_gap():
    # 15 Hz wheel tone (100 mg) plus 1200 Hz (300 mg), which would alias
    # to 200 Hz at a 1000 Hz output rate. Block 10 is missing.
    def signal(t):
        x = 100 * np.sin(2 * np.pi * 15 * t) + 300 * np.sin(2 * np.pi * 1200 * t)
        return np.column_stack([x, x, x])

    raw = make_session(lambda q: 3300.0, 30, signal, missing=(10,))
    blocks, counts = s.blocks_from_raw(raw)
    timed = s.time_samples(blocks)
    assert counts == {"ok": 29, "erased": 1}
    grid, out = s.resample(timed, 1000.0)

    nan = np.isnan(out[:, 0])
    gap_start = 1.0 + 10 * 676 / 3300
    gap_end = 1.0 + 11 * 676 / 3300
    assert nan[(grid > gap_start + 0.002) & (grid < gap_end - 0.002)].all()
    assert nan.sum() < 0.215 * 1000   # only the gap (205 ms) and its edges

    # Spectrum of the longest stretch after the gap, away from its edges.
    seg = out[(grid > gap_end + 0.05) & (grid < grid[-1] - 0.05), 0]
    n = len(seg)
    spec = np.abs(np.fft.rfft(seg * np.hanning(n))) / (np.hanning(n).sum() / 2)
    f = np.fft.rfftfreq(n, 1e-3)
    amp15 = spec[np.argmin(np.abs(f - 15))]
    alias = spec[(f > 190) & (f < 210)].max()
    assert amp15 == pytest.approx(100, rel=0.02)
    assert alias < 0.3                 # 300 mg tone at least 60 dB down


def test_resample_same_rate_keeps_band():
    def signal(t):
        x = 100 * np.sin(2 * np.pi * 200 * t)
        return np.column_stack([x, x, x])

    raw = make_session(lambda q: 3299.5, 10, signal)
    timed = s.time_samples(s.blocks_from_raw(raw)[0])
    grid, out = s.resample(timed, 3200.0)
    assert not np.isnan(out).any()
    core = out[100:-100, 0]
    assert np.max(np.abs(core)) == pytest.approx(100, rel=0.02)


@pytest.mark.parametrize("hz", [1000.0, 400.0, 100.0])
def test_resample_filter_response(hz):
    # Same shape as the firmware raw preview: flat to 0.4 x the output rate,
    # far down from its Nyquist frequency (0.5 x).
    fs = 3296.0
    h = s.lowpass_fir(fs, 0.45 * hz, 0.1 * hz)
    k = np.arange(len(h))

    def gain_db(f):
        return 20 * np.log10(abs(np.sum(h * np.exp(-2j * np.pi * f / fs * k))))

    assert all(abs(gain_db(f)) < 0.01 for f in np.linspace(0, 0.4 * hz, 50))
    assert max(gain_db(f) for f in np.linspace(0.5 * hz, fs / 2, 2000)) < -78


# ---- BLE: chunked bulk download and preview events (step 8) -------------


def node_frame(cmd_id, seq, payload, status=0):
    """A node -> host frame (response or event)."""
    body = struct.pack("<HBBB", 7 + len(payload), cmd_id, seq, status) + payload
    return body + struct.pack("<H", s.crc16(body))


class FakeLink(s.Link):
    """Answers SESS_READ, then plays back a list of event frames."""

    def __init__(self, events, chunk_len):
        super().__init__(timeout=0.2, retries=1)
        self.events = events
        self.chunk_len = chunk_len
        self.pending = []

    def _write(self, frame):
        cmd_id, seq = frame[2], frame[3]
        assert cmd_id == s.CMD["SESS_READ"]
        n_blocks = len({struct.unpack_from("<I", e, 5)[0]
                        for e in self.events if e[2] == s.EVT_BULK_DATA})
        self.pending = [node_frame(cmd_id, seq, struct.pack(
            "<IH", n_blocks, self.chunk_len))] + self.events

    def frames(self, timeout):
        while self.pending:
            yield s.parse_frame(self.pending.pop(0))


def test_ble_chunks_reassembled():
    """BULK_DATA chunks of 482 bytes (ATT MTU 498) rebuild whole blocks."""
    rng = random.Random(3)
    blocks = {100 + i: bytes(rng.randrange(256) for _ in range(s.BLOCK_SIZE))
              for i in range(3)}
    chunk = 495 - 7 - 6
    events = []
    seq = 0
    for blk, data in blocks.items():
        for off in range(0, s.BLOCK_SIZE, chunk):
            events.append(node_frame(s.EVT_BULK_DATA, seq & 0xFF, struct.pack(
                "<IH", blk, off) + data[off:off + chunk]))
            seq += 1
    events.append(node_frame(s.EVT_BULK_END, seq & 0xFF,
                             struct.pack("<IB", 3, 0)))
    assert len(events) == 3 * 9 + 1
    got = {}
    n, reason, _ = s.read_blocks(FakeLink(events, chunk), 1, 100, 0, 3, got)
    assert (n, reason) == (3, "done")
    assert got == blocks


def preview_header(frame, t_us, rate_hz, rate_mhz, axis):
    return struct.pack("<IqHIB", frame, t_us, rate_hz, rate_mhz, axis)


def test_decode_preview_fft_linear_and_log():
    lin = node_frame(s.EVT_PREVIEW_FFT, 5, preview_header(
        12, 3_000_000, 3200, 3296196, 1) + struct.pack(
        "<HHHB", 2048, 105, 3, 0) + struct.pack("<3H", 0, 1000, 25))
    ev = s.decode_preview(s.parse_frame(lin))
    assert (ev.kind, ev.seq, ev.frame, ev.axis) == ("fft", 5, 12, 1)
    assert ev.rate == pytest.approx(3296.196)
    assert ev.mag_mg.tolist() == [0.0, 100.0, 2.5]           # 0.1 mg units
    assert ev.bin_hz(ev.first_bin + 1) == pytest.approx(
        106 * 3296.196 / 2048)

    log = node_frame(s.EVT_PREVIEW_FFT, 6, preview_header(
        12, 3_000_000, 3200, 0, 2) + struct.pack(
        "<HHHB", 2048, 0, 3, 1) + bytes([0, 40, 172]))
    ev = s.decode_preview(s.parse_frame(log))
    assert ev.rate == 3200.0                                  # not measured
    assert ev.mag_mg[0] == 0.0
    assert ev.mag_mg[1] == pytest.approx(0.1)                 # 0.01 mg x 10
    assert ev.mag_mg[2] == pytest.approx(200.0, rel=0.03)     # 0.5 dB steps


def test_decode_preview_raw():
    smp = np.array([[1, -2, 1024], [3, -4, 1000]], dtype="<i2")
    raw = node_frame(s.EVT_PREVIEW_RAW, 0, preview_header(
        3, -105_000, 3200, 3296196, 3) + struct.pack("<HH", 1024, 2)
        + smp.tobytes())
    ev = s.decode_preview(s.parse_frame(raw))
    assert (ev.kind, ev.lsb_per_g, ev.t_us) == ("raw", 1024, -105_000)
    assert ev.samples.tolist() == smp.tolist()


def test_receiver_envelope_examples():
    # SISMO_receiver relay_protocol.md 9: GET_VERSION to node 3, seq 5, and
    # R_GET_TIME to the receiver, seq 9.
    assert s.envelope_wire(3, s.build_request(0x10, 5)) == bytes.fromhex(
        "00 03 03 06 05 10 05 8f f0 00")
    assert s.envelope_wire(0, s.build_request(0x86, 9)) == bytes.fromhex(
        "00 01 02 06 05 86 09 4e 83 00")


def test_receiver_envelope_parse():
    # relay_protocol.md 9: REC_STATUS seq 1 to node 7, answered NO_NODE.
    addr, fr = s.parse_envelope(bytes.fromhex("03 07 07 06 23 01 20 1d be"))
    assert (addr, fr.id, fr.seq, fr.status) == (7, 0x23, 1, 0x20)
    assert s.STATUS[fr.status] == "NO_NODE"
    with pytest.raises(ValueError):
        s.parse_envelope(bytes.fromhex("03 07 07 06 23 01 20 1d bf"))
    with pytest.raises(ValueError):
        s.parse_envelope(bytes.fromhex("02 07 06 23 01 20 1d be"))


def test_receiver_scan_result():
    # SISMO_receiver relay_protocol.md 6: R_SCAN_RESULT, address in LE order.
    p = (bytes([0x66, 0x55, 0x44, 0x33, 0x22, 0xC1, 1, 0xD6, 3, 0x06])
         + b"SISMO-3".ljust(16, b"\0"))
    r = s.parse_scan_result(p)
    assert r["bt_addr"] == "C1:22:33:44:55:66" and r["random"]
    assert (r["rssi"], r["node_id"], r["name"]) == (-42, 3, "SISMO-3")
    assert (r["connected"], r["listed"], r["duplicate"]) == (False, True,
                                                             True)


def test_receiver_node_state_5_and_6_bytes():
    # SISMO_receiver relay_protocol.md 5.1: R_NODE_STATE is 5 bytes in relay
    # protocol 1 (R4, R5) and 6 from protocol 2 (R6, u8 sync_state, RP-14).
    old = s.parse_node_state(bytes([3, 1, 0, 0x08, 2]))
    assert (old["node_id"], old["slot"], old["link_state"]) == (3, 1, 0)
    assert (old["reason"], old["wheel"], old["sync_state"]) == (0x08, 2, None)
    new = s.parse_node_state(bytes([3, 1, 2, 0, 2, 2]))
    assert (new["link_state"], new["sync_state"]) == (2, 2)
    later = s.parse_node_state(bytes([3, 1, 2, 0, 2, 0xFF, 0x55]))
    assert later["sync_state"] == 0xFF
    with pytest.raises(ValueError):
        s.parse_node_state(bytes([3, 1, 2, 0]))


def test_receiver_node_state_8_bytes():
    # Relay protocol 4 (R8): u8 security, u8 pair_error.
    ev = s.parse_node_state(bytes([3, 0, 0, 0x3E, 1, 0xFF, 0, 0xFE]))
    assert (ev["reason"], ev["security"], ev["pair_error"]) == (0x3E, 0, 0xFE)
    assert s.parse_node_state(bytes([3, 1, 2, 0, 2, 2]))["security"] is None


def _status_payload(entry_len: int, refused: bytes = b"") -> bytes:
    node = bytearray(entry_len)
    node[0:4] = bytes([0, 1, 1, 2])                   # slot, id, wheel, ready
    node[4:10] = bytes([0xF9, 0xC5, 0xE5, 0x1F, 0xAE, 0xEC])
    node[10] = 1                                      # random
    node[25] = 2                                      # locked
    if entry_len == 27:
        node[26] = 2                                  # bonded
    return bytes([2, 0, 1]) + bytes(node) + bytes([0, 0]) + refused


def test_receiver_status_relay_3_and_4():
    old = s.parse_receiver_status(_status_payload(26), 3)
    assert old["nodes"][0]["sync_state"] == 2
    assert old["nodes"][0]["security"] is None
    assert old["refused"] == []
    ref = bytes([1, 4, 1, 2, 3, 4, 5, 6, 1, 0xFE])   # one refused node
    new = s.parse_receiver_status(_status_payload(27, ref), 4)
    assert new["nodes"][0]["bt_addr"] == "EC:AE:1F:E5:C5:F9"
    assert new["nodes"][0]["security"] == 2
    assert new["refused"] == [{"node_id": 4,
                               "bt_addr": "06:05:04:03:02:01 (random)",
                               "pair_error": 0xFE}]


def test_receiver_bonds():
    p = bytes([2, 8]) + bytes([1, 2, 3, 4, 5, 6, 1, 3]) + bytes(8)
    b = s.parse_receiver_bonds(p)
    assert b["max"] == 8
    assert b["bonds"][0] == {"bt_addr": "06:05:04:03:02:01 (random)",
                             "node_id": 3}
    assert b["bonds"][1]["node_id"] == 0
    with pytest.raises(s.ProtocolError):
        s.parse_receiver_bonds(p[:-1])


class StartLink(s.Link):
    """Answers REC_START with a status chosen from the request it gets."""

    def __init__(self, answer):
        super().__init__(timeout=0.2, retries=1)
        self.answer = answer      # payload -> status
        self.sent = []
        self.pending = []

    def _write(self, frame):
        cmd_id, seq = frame[2], frame[3]
        payload = bytes(frame[4:-2])
        self.sent.append(payload)
        st = self.answer(payload)
        body = struct.pack("<II", 9, 42) if st == 0 else b""
        self.pending = [node_frame(cmd_id, seq, body, st)]

    def frames(self, timeout):
        while self.pending:
            yield s.parse_frame(self.pending.pop(0))


def test_start_new_form_and_flag():
    link = StartLink(lambda p: 0)
    assert s.start_recording(link, 0, 5, b"car", False, None) == (9, 42)
    assert link.sent == [struct.pack("<II12sB", 0, 5, b"car".ljust(12, b"\0"), 0)]
    link = StartLink(lambda p: 0)
    s.start_recording(link, 0, 0, b"", True, None)
    assert link.sent[0][20] == s.START_ALLOW_UNSYNCED


def test_start_not_synced_asks_then_resends():
    def answer(p):
        return 0 if p[20] & s.START_ALLOW_UNSYNCED else s.ST_NOT_SYNCED
    asked = []
    link = StartLink(answer)
    assert s.start_recording(link, 0, 0, b"", False,
                             lambda m: asked.append(m) or True) == (9, 42)
    assert len(asked) == 1 and len(link.sent) == 2
    assert link.sent[1][20] == s.START_ALLOW_UNSYNCED
    link = StartLink(answer)
    with pytest.raises(SystemExit):
        s.start_recording(link, 0, 0, b"", False, lambda m: False)
    assert len(link.sent) == 1


def test_start_protocol_1_node_gets_old_form():
    link = StartLink(lambda p: 0 if len(p) == 20 else s.ST_BAD_LENGTH)
    assert s.start_recording(link, 0, 0, b"", False, None) == (9, 42)
    assert [len(p) for p in link.sent] == [21, 20]


class FakeSerial:
    """The receiver's relay port: each written envelope is answered by
    answer(addr, frame) -> list of (addr, response frame) envelopes."""

    def __init__(self, answer):
        self.answer = answer
        self.rx = bytearray()
        self.sent = []

    @property
    def in_waiting(self):
        return len(self.rx)

    def write(self, data):
        self.sent.append(bytes(data))
        for a, f in self.answer(bytes(data)):
            self.rx += s.envelope_wire(a, f)

    def read(self, n):
        out, self.rx = bytes(self.rx[:n]), self.rx[n:]
        return out


def fake_receiver(answer):
    rx = s.Receiver.__new__(s.Receiver)
    s.Link.__init__(rx, timeout=0.3, retries=1)
    rx.ser = FakeSerial(answer)
    rx.buf = bytearray()
    rx.other = 0
    rx.last_addr = s.ADDR_RECEIVER
    rx.addr = s.ADDR_RECEIVER
    return rx


def test_request_all_collects_one_answer_per_node():
    """REC_START_ALL to 0xFF: each node answers with its own addr (R7)."""
    def answer(wire):
        sent = s.cobs_decode(wire[1:-1])
        assert sent[0] == s.ADDR_ALL
        fr = sent[1:]
        return [(nid, node_frame(fr[2], fr[3], struct.pack("<II", 7, b), st))
                for nid, b, st in ((1, 10, 0), (2, 20, 0))]
    rx = fake_receiver(answer)
    got, result = rx.request_all("REC_START_ALL", bytes(29), {1, 2})
    assert result is None
    assert sorted(got) == [1, 2]
    assert struct.unpack("<II", got[2].payload) == (7, 20)
    assert len(rx.ser.sent) == 1, "sent once, never retried"
    assert rx.addr == s.ADDR_RECEIVER, "address restored"


def test_request_all_receiver_answer_for_all():
    def answer(wire):
        fr = s.cobs_decode(wire[1:-1])[1:]
        return [(s.ADDR_ALL, node_frame(fr[2], fr[3], b"", 0x20))]
    rx = fake_receiver(answer)
    got, _ = rx.request_all("REC_START_ALL", bytes(29), {1})
    assert list(got) == [s.ADDR_ALL] and got[s.ADDR_ALL].status == 0x20


def start_result(seq, sid, at, outcome, nodes):
    return (struct.pack("<BIqBB", seq, sid, at, outcome, len(nodes))
            + b"".join(bytes([n, st]) for n, st in nodes))


def test_request_all_waits_for_start_result():
    """R_START_RESULT (relay protocol 3): a split start is seen."""
    def answer(wire):
        fr = s.cobs_decode(wire[1:-1])[1:]
        return [(1, node_frame(fr[2], fr[3], struct.pack("<II", 7, 10), 0)),
                (2, node_frame(fr[2], fr[3], b"", 0x03)),
                (0, node_frame(s.R_EVT_START_RESULT, 0, start_result(
                    (fr[3] - 1) & 0xFF, 7, 5, 0, [(1, 0)]))),  # older one
                (0, node_frame(s.R_EVT_START_RESULT, 1, start_result(
                    fr[3], 7, 5, 2, [(1, 0), (2, 0x03)])))]
    rx = fake_receiver(answer)
    got, result = rx.request_all("REC_START_ALL", bytes(29), {1, 2},
                                 want_result=True)
    assert sorted(got) == [1, 2]
    assert result["outcome"] == 2 and result["nodes"] == {1: 0, 2: 3}
    assert "SPLIT" in s.describe_start_result(result)
    assert "node 2: BAD_PARAM" in s.describe_start_result(result)


def test_parse_start_result_no_answer():
    r = s.parse_start_result(start_result(4, 9, -1, 3, [(1, 0), (2, 0xFF)]))
    assert (r["req_seq"], r["session_id"], r["start_at_us"]) == (4, 9, -1)
    assert "node 2: no answer" in s.describe_start_result(r)


# ---- BLE bonds (protocol 3, step 10a) -------------------------------------


def test_bt_addr_round_trip():
    raw = s.parse_bt_addr("C6:05:04:03:02:01")
    assert raw == bytes([1, 2, 3, 4, 5, 0xC6, 1])
    assert s.format_bt_addr(raw) == "C6:05:04:03:02:01 (random)"
    assert s.parse_bt_addr("aa:bb:cc:dd:ee:ff", "public")[6] == 0
    with pytest.raises(ValueError):
        s.parse_bt_addr("C6:05:04")


def test_parse_bond_list():
    a = bytes([1, 2, 3, 4, 5, 0xC6, 1])
    b = bytes([9, 8, 7, 6, 5, 4, 0])
    got = s.parse_bond_list(struct.pack("<BBHB", 2, 3, 42, 2) + a + b)
    assert got == {"bonds": [a, b], "max": 3, "window_s": 42, "link": 2}
    assert s.parse_bond_list(struct.pack("<BBHB", 0, 3, 0, 0))["bonds"] == []
    with pytest.raises(s.ProtocolError):
        s.parse_bond_list(struct.pack("<BBHB", 1, 3, 0, 0) + a[:3])

def test_get_time_17_and_25_bytes():
    # protocol.md 5.5: rate_ppb and slew_ppb appended (2027-01-01), found by
    # the length; 0x80000000 before the node's clock is acquired.
    base = struct.pack("<qBiI", 1798675200000000, 2, -3, 400)
    old = s.parse_get_time(base)
    assert (old["sync_state"], old["last_correction_us"]) == (2, -3)
    assert (old["rate_ppb"], old["slew_ppb"]) == (None, None)
    new = s.parse_get_time(base + struct.pack("<ii", 32700, -12))
    assert (new["rate_ppb"], new["slew_ppb"], new["ms_since_sync"]) == (
        32700, -12, 400)
    none = s.parse_get_time(base + struct.pack("<ii", s.PPB_NONE, s.PPB_NONE))
    assert (none["rate_ppb"], none["slew_ppb"]) == (None, None)
    with pytest.raises(ValueError):
        s.parse_get_time(base[:16])
