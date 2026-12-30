# Bench scripts: time sync (step 9, receiver steps R6 and R7)

Test scripts used for the time sync measurements in `docs/handoff.md` §11 and SISMO_receiver
`docs/timesync.md`. They talk to the SISMO receiver (XIAO) relay port through `../sismo_dl.py`.
Several of them send the **PC clock as GPS samples**: a bench test only, never a real time source
(SISMO_receiver `timesync.md` §8, TS-7).

Run them with uv from this folder, for example:

```
uv run --with pyserial --with numpy --with bleak python bench_9d.py --track 30 --hold 5
```

| Script | Step | What it does |
| --- | --- | --- |
| `readlog.py PORT SECONDS OUT` | all | Record a serial log port (node log COM5 on the DK's J-Link, receiver log on its second CDC-ACM port) to a file; reopens the port if it drops |
| `bench_clock.py --minutes N` | R6 | Receiver clock rules and its GPS loop on the PC clock; ends with `R_REBOOT` |
| `ap_match.py NODE_LOG RX_LOG` | TS-8 | Spike: match the anchor points of both sides by event counter; offset line and residual |
| `tie_check.py NODE_LOG` | 9a | LFXO–HFXO tie pairs (`TIE` lines): fits and prediction error |
| `bcn_check.py NODE_LOG` | 9b | Beacon pairs (`BCN` lines): gaps, delivery age, offset line and residual |
| `bench_9c.py` | 9c | Node clock through the receiver: `NOT_SYNCED`, acquire, lock, a synced session, holdover after a receiver reboot, new `boot_id` |
| `bench_9d.py` | 9d (TS-6) | Wire measurement: lock, track, downloads, holdover (node off the receiver's list), relock; prints `PHASE name t0 t1` lines (PC UTC µs) |
| `wire_check.py RX_LOG NODE_LOG BENCH_OUT` | 9d (TS-6) | Pairs the `PULSE` lines of both logs (node UTC minus receiver UTC of each edge) and gives mean, rms and worst per phase |
| `rx_rate.py RX_LOG T0 T1` | 9d (TS-6) | The receiver clock's own wander between two PC UTC times, from its `PULSE` lines |
| `hold_fit.py RX_LOG NODE_LOG T0 T1` | 9d (TS-6) | Holdover drift: error against the time since the last beacon, line and quadratic fit; use with `bench_9d.py --free-hold` (receiver free-running) |
| `bench_r7.py` | R7 | Scheduled `REC_START_ALL` through the receiver on one node: `NO_CLOCK` before the receiver clock, `NOT_ALL_SYNCED` before the lock, each `R_START_RESULT`, the refusals (under 200 ms, over 60 s, ID 0), cancel while waiting, a start 2 s ahead (first block `t0_us` against `start_at`); prints `CHECK` lines |

The wire measurement needs both bench images: SISMO_receiver and SISMO_node built with
`pulse.conf`, XIAO D0 wired to the DK's Arduino D3, plus GND. The node log lines `TIE`, `BCN`
and `AP` need `spike_anchor.conf`.
