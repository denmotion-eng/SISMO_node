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
