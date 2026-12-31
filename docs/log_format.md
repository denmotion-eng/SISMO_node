# Flash log format (v1)

Status: **approved v1** (plan step 2, approved by Denis 2026-12-19). Implementation starts in step 3.
Decisions marked **D-n** were accepted as proposed and are listed at the end.

## 1. Principles

- Raw append-only log of 4096-byte blocks, no filesystem.
- Every block describes itself: a block read on its own gives the session,
  its order in the session, the time and scale of its samples, and a CRC.
- A small rewritable **session index** sits in front of the log. The index
  is a convenience: the PC tool, and the node itself, can rebuild the session
  list by scanning block headers if the index is lost.
- All multi-byte fields are **little-endian**. Integers are fixed-width.
- **CRC-32** is IEEE 802.3, the same as `zlib.crc32` in Python and
  `crc32_ieee()` in Zephyr:
  - reflected polynomial 0xEDB88320
  - init 0xFFFFFFFF
  - final XOR 0xFFFFFFFF

## 2. Flash layout

The log lives in a devicetree flash partition (`sismo_log`), never at a
hard-coded address. Block numbers below are relative to the partition start
(block n = byte offset n × 4096). Block numbers are 32-bit, so the 4-byte
addressing of the W25Q512JV only matters inside the flash backend.

| Blocks | Size | Content |
| --- | --- | --- |
| 0–1 | 8 KB | Session index, two sectors used in turn (section 5) |
| 2–3 | 8 KB | Reserved (future use, e.g. a node info record) |
| 4 … end | rest | Log blocks (log block 0 = partition block 4) |

Capacity (3 axes × int16 at 3200 Hz, 676 samples per block):

| Flash | Log blocks | At 3200 Hz | At 1600 Hz |
| --- | --- | --- | --- |
| DK MX25R64 (7,008 KB of 8 MB, step 10b) | 1 748 | 6.2 min | 12.3 min |
| W25Q512JV (64 MB less 1,184 KB of update slots) | 16 084 | 56.6 min | 113 min |

The DK flash cannot hold a full 20-minute drive at 3200 Hz. That is fine for
bench work (step 6) but worth knowing. Since step 10b, MCUboot's two update
slots (928 KB app, 256 KB network core) sit at the end of the same chip, so
the log partition ends there (`docs/dfu.md` section 2; before 10b it was
the whole chip, 2 044 log blocks).

## 3. Block layout

```
offset  0                                40                            4096
        +--------------------------------+------------------------------+
        | header (40 B)                  | 676 samples × 6 B = 4056 B   |
        +--------------------------------+------------------------------+
```

4096 = 40 + 676 × 6 exactly: no wasted bytes. Payload efficiency is 99.0 %.
One block holds 211.25 ms at 3200 Hz and 422.5 ms at 1600 Hz.

### 3.1 Header (40 bytes)

| Offset | Size | Type | Field | Notes |
| --- | --- | --- | --- | --- |
| 0 | 4 | u32 | `magic` | 0x4B4C4253: bytes `S B L K` in flash |
| 4 | 1 | u8 | `version` | Format version, 1 |
| 5 | 1 | u8 | `header_len` | 40. A reader skips to this offset for the payload, so later versions can grow the header |
| 6 | 2 | u16 | `flags` | See 3.2 |
| 8 | 4 | u32 | `session_id` | See section 4 |
| 12 | 4 | u32 | `seq` | Block number within the session, from 0, no gaps |
| 16 | 8 | i64 | `t0_us` | Time of the first sample, µs (see 3.3) |
| 24 | 4 | u32 | `sample_index` | Index of the first sample since session start. A jump shows lost samples |
| 28 | 2 | u16 | `rate_hz` | Nominal output data rate: 1600 or 3200 |
| 30 | 2 | u16 | `lsb_per_g` | Scale: mg = raw × 1000 / `lsb_per_g` (1024 in full-resolution mode) |
| 32 | 1 | u8 | `range` | ADXL313 range code: 0 = ±0.5 g, 1 = ±1 g, 2 = ±2 g, 3 = ±4 g |
| 33 | 1 | u8 | `node_id` | Node identity at recording time, so a block names its node |
| 34 | 2 | u16 | `sample_count` | 1–676. Less than 676 only in the last block of a session, or in the block written just before a gap |
| 36 | 4 | u32 | `crc32` | Over header bytes 0–35, then the `sample_count` × 6 payload bytes |

The CRC does not cover the unused payload of a partial block. The writer
leaves those bytes at 0xFF.

### 3.2 Flags

| Bit | Name | Meaning |
| --- | --- | --- |
| 0 | `TIME_SYNCED` | `t0_us` is on the shared, synced time base. Clear: node-local time |
| 1 | `SESSION_END` | Last block of the session (written by Stop or on duration end) |
| 2 | `GAP` | The previous block was closed early: samples were lost just before this block (ADXL313 FIFO overrun or full RAM buffer), and `sample_index` tells how many; or, with no `sample_index` jump, the time stepped back (section 3.3) |
| 3 | `SYNC_DEGRADED` | With `TIME_SYNCED`: the block began over 5 min (starting value) after the node's last beacon. Still receiver time, but its accuracy is no longer guaranteed. Once set, set in every later block of the session (step 9c, decided by Denis 2026-12-28) |
| 4–15 | — | 0 |

Bit 3 was 0 in every block before step 9c, so older readers that ignore it
read the blocks as before; the format version stays 1.

### 3.3 Time base

`t0_us` is the time of the block's first sample, in µs, as a signed 64-bit
integer. `rate_hz` is the nominal rate: the real ADXL313 rate differs by
about 3 % and wanders by 50–110 ppm within a session (step 6), so sample i
is **not** at `t0_us + i × 1 000 000 / rate_hz`. A reader times each sample
by linear interpolation between this block's `t0_us` and the next block's,
using `sample_index` as the anchor; past the last block's `t0_us` it uses
the mean local rate of the last blocks (RD-4 amendment, done in
`tools/sismo_dl.py`, measured on the DK in step 7). A missing block leaves a
gap but does not shift the times of the others.

- **Synced** (`TIME_SYNCED` set): µs since the Unix epoch, UTC, as
  distributed by the central. This matches the SISMO_web contract, which
  uses seconds since the epoch derived from GPS time, so `t = t0_us / 1e6`.
- **Not synced**: µs since node boot. Still enough to order and space the
  blocks of one node, but not to compare nodes.

The node computes `t0_us` from the INT1 watermark time, minus the samples
already in the FIFO. Each block re-anchors the time every 0.21 s, so the
ADXL313's rate tolerance does not accumulate.

**Time step back (2026-12-26).** Each FIFO drain is timed from its INT1
edge (first sample = edge − 15 periods). The node also predicts that time
by counting the samples read since the previous drain. When the edge time
is more than half a period *earlier* than the prediction, with no overrun,
more samples were counted than time allows (most likely a bad FIFO read).
The node keeps the edge time, closes the block, and starts the next one at
that time with `GAP` set and no `sample_index` jump (seen once: SISMO-1
session 14, block 7, about 8 periods). The readers need no change: they
interpolate between the two block times, which spreads that error over the
short block that was closed, and later blocks are timed correctly. The
samples of that block next to the bad read stay in the log as read.

**Stale INT1 edges (measured 2026-12-26, not a timing problem).** On the
DK at 3296 Hz, INT1 rises a second time during almost every drain: about
one stale edge per drain, with or without a BLE connection (6 575 in 6 576
drains connected, 6 571 in 6 572 advertising). Likely cause, not measured:
the first FIFO read takes the count from 16 to 15, and the next sample
(303 µs after the edge) brings it back to 16 before the second read, so
the time from edge to second read is over one period. The edge time is
latched in hardware (GPIOTE → DPPI → TIMER2), so CPU load does not change
it; an edge earlier than the end of the drain is ignored, and its samples
are timed by the next real edge. One rare case remains: if the interrupt of
a real edge were delayed by more than one period, the stale edge would
overwrite the single capture register and that drain would be timed one
period late; the next edge then steps back and the time-step check above
closes the block, so the error lasts one drain. Not seen so far (largest
edge minus predicted: +2 µs over 2.2 million samples). Open, if it matters
later: the cost of two interrupts and wake-ups per drain, and the time one
SPI transaction takes (it sets how much CPU the drains use). How the time gets synced is
step 9 and open (**D-1**).

### 3.4 Samples

Each sample is 6 bytes: `x`, `y`, `z` as int16, little-endian, raw ADXL313
counts exactly as read from the FIFO. Conversion to mg is done on the PC
using `lsb_per_g`. Raw counts are lossless and need no float on the node.

## 4. Sessions

- A session is a contiguous run of blocks with the same `session_id` and
  `seq` = 0, 1, 2, …
- **Session ID**: u32.
  - **Start all** (from the ZUBoard) carries the ID, so the 4 nodes use the
    same one. Proposal: the UTC start time in seconds, which also matches
    how SISMO_web names its JSONL sessions (**D-2**).
  - A local **Start** without an ID uses the index's next session ID
    (section 5.1): the larger of its counter and the highest ID + 1. IDs
    are never reused, also after Erase all (RD-3).
  - An ID already present on the node is refused.
- Sample rate and range are fixed for a session. They are still repeated in
  every block, so the log stays self-describing.

## 5. Session index

Two 4 KB sectors (partition blocks 0 and 1), used in turn. The sector with
the highest valid `generation` is the current one.

### 5.1 Sector header (32 bytes)

| Offset | Size | Type | Field | Notes |
| --- | --- | --- | --- | --- |
| 0 | 4 | u32 | `magic` | 0x48444953: bytes `S I D H` |
| 4 | 1 | u8 | `version` | 1 |
| 5 | 3 | — | reserved | 0 |
| 8 | 4 | u32 | `generation` | Incremented at each rewrite (compaction, Erase all, repair) |
| 12 | 4 | u32 | `next_session_id` | Never decreases (RD-3); see below |
| 16 | 12 | — | reserved | 0 |
| 28 | 4 | u32 | `crc32` | Over bytes 0–27 |

There are 63 record slots of 64 bytes from offset 32 (32 + 63 × 64 = 4064).
An empty slot reads all 0xFF.

`next_session_id` (RD-3):

- Each rewrite stores the larger of the old value and every ID the index
  held + 1. Erase all therefore carries it over to the new, empty index.
- A local Start uses the larger of `next_session_id` and the highest ID in
  the index + 1.
- A new session then never shares its ID with stale blocks left beyond the
  write pointer.
- The header grew from 16 to 32 bytes in step 6, before any node was
  deployed, so the version stays 1.

### 5.2 Session record (64 bytes)

A record is written in two passes, using the NOR property that bits can be
programmed from 1 to 0 without an erase. The start part is written at Start.
The end part and the delete mark stay 0xFF until they are needed.

| Offset | Size | Type | Field | Written |
| --- | --- | --- | --- | --- |
| 0 | 4 | u32 | `magic` 0x58444953 (`S I D X`) | Start |
| 4 | 4 | u32 | `session_id` | Start |
| 8 | 4 | u32 | `first_block` (log block number) | Start |
| 12 | 2 | u16 | `rate_hz` | Start |
| 14 | 1 | u8 | `range` | Start |
| 15 | 1 | u8 | `node_id` | Start |
| 16 | 8 | i64 | `start_us` (same time base as `t0_us`) | Start |
| 24 | 1 | u8 | `wheel`: 0 unset, 1 FL, 2 FR, 3 RL, 4 RR | Start |
| 25 | 1 | u8 | `start_flags`: bit 0 `TIME_SYNCED` | Start |
| 26 | 2 | u16 | reserved, 0 | Start |
| 28 | 12 | char | `name`, UTF-8, zero-padded, optional | Start |
| 40 | 4 | u32 | `crc32` over 0–39 | Start |
| 44 | 1 | u8 | `deleted`: 0xFF live, 0x00 deleted | Erase session |
| 45 | 3 | — | 0xFF, unused | — |
| 48 | 4 | u32 | `block_count` | Stop / recovery |
| 52 | 4 | u32 | `sample_count` | Stop / recovery |
| 56 | 1 | u8 | `end_flags`: bit 0 recovered after reset, bit 1 stopped because log full, bit 2 duration elapsed | Stop / recovery |
| 57 | 3 | — | reserved, 0 | Stop / recovery |
| 60 | 4 | u32 | `crc32` over 48–59 | Stop / recovery |

A record whose end part is still 0xFF is an **open** session: recording, or
interrupted by a reset.

### 5.3 Compaction

When the current sector is full, the live records (not deleted) are copied
into the other sector with `generation + 1`, then the old sector is erased.
If power fails in between, both sectors are valid and the higher generation
wins. Old data is erased only after the new copy is complete.

## 6. Writing rules

1. The log is **linear**: the write pointer only moves forward. It is the
   block after the last block of the newest session in the index, or log
   block 0 if the index is empty.
2. The node always keeps the blocks ahead of the write pointer erased, at
   least one and normally several. Erasing happens in the flash thread, never
   in the sampling path (RD-2):
   - A block that already reads blank (all 0xFF) is not erased again.
   - While idle, the node erases ahead with 64 KB block erases (16 log
     blocks) where the group is 64 KB-aligned, so a recording rarely
     erases at all.
   - While recording, only the next block or two are erased, one 4 KB
     sector at a time.

   RAM buffering must cover the worst-case erase time:
   - W25Q512JV sector erase: 45 ms typical, 400 ms maximum.
   - 400 ms is about 2 blocks at 3200 Hz, so a 4-block (16 KB) RAM ring is
     the minimum.
   - Measured in step 6 on the MX25R64 (section 8): 4 KB erase up to 95 ms,
     64 KB erase up to 841 ms. Start waits for a running idle erase, so
     only write-path work fills the queue: 400 ms worst case from the
     datasheet. The chunk queue holds 2.5 s (86 KB) for now. Measure again
     on the W25Q512JV.
3. A block is built completely in RAM, then programmed. Payload pages go
   first and the header page (magic and CRC) last, so a block cut by power
   loss never looks valid. A full block is programmed when the next sample
   arrives (or at Stop), so the last block of a session always carries
   `SESSION_END`. A gap (lost samples) ends the current block early, so
   samples inside one block are always contiguous.
4. **Start**:
   - Write the index record start part.
   - Then the blocks with `seq` 0, 1, …
5. **Stop**:
   - Flush the partial block with `SESSION_END` set.
   - Program the record end part.
6. **Erase session**: program `deleted` = 0x00. It is instant and
   power-safe.
   - The blocks are not erased. Erasing them would break the scan in
     section 7.
   - If it was the newest session, the write pointer moves back to the end
     of the previous live session.
   - Otherwise the space is freed only by Erase all (**D-3**).
7. **Erase all**:
   - Write an empty index sector with `generation + 1`, carrying
     `next_session_id` over (RD-3).
   - Then erase log block 0.
   - The rest is erased lazily ahead of the write pointer. Stale blocks
     beyond the write pointer are never reached by the scan (section 7).

## 7. Recovery

At boot:

1. Load the index (highest valid generation).
2. If the newest record is **open** (reset during a recording):
   - scan forward from its `first_block`, block by block, while the block
     has a valid magic and CRC, the same `session_id`, and the expected `seq`;
   - program the end part with the counts found and `end_flags` bit 0
     (recovered).
3. Erase the block at the write pointer before using it, unless it reads
   blank. A half-programmed block never reads blank.
   - Limit: an erase cut by power loss can leave cells that read 0xFF but
     are weak. The CRC of every block still catches a bad write.

If both index sectors are invalid, the log is rebuilt by scanning from log
block 0 until the first block that is erased or fails its CRC:

- Consecutive blocks with the same `session_id` form one session.
- Sessions that were only marked deleted come back (**D-3**).

Only the block being built in RAM, plus at most the block being programmed,
is lost at power failure. At 3200 Hz that is 0.21 s, or 0.42 s at most.

The PC tool applies the same rules to a raw dump. It checks every CRC and
reports gaps (`GAP` flag, `sample_index` jumps) instead of hiding them.

## 8. Numbers

676 samples per block.

- 20 min at 3200 Hz nominal: 3 840 000 samples → 5 681 blocks → 23.3 MB
  (22.2 MiB). At the measured 3299.5 Hz (step 5–6, the ADXL313 runs about
  3 % fast): 3 959 400 samples → 5 858 blocks → 24.0 MB.
- Write rate at 3299.5 Hz: 4.9 blocks/s, one block every 205 ms.
- DK log partition (MX25R64, 8 MB, 2044 log blocks): 6.98 min at 3299.5 Hz
  (7.2 min at 3200 Hz nominal).

Measured on the DK (MX25R6435F, QSPI 8 MHz, 2026-12-22), against the
datasheet (`docs/datasheets/`, rev 1.6, ultra-low-power mode, 25 °C typical).
The Zephyr driver leaves the chip in ultra-low-power mode (no
high-performance mode support) and polls erases every 10 ms:

| Operation | Measured typical | Measured range | Datasheet typ / max | Note |
| --- | --- | --- | --- | --- |
| Erase 4 KB, sector holding log data | 69 ms | 63–95 ms | 58 / 240 ms | 42–51 ms if the sector was all zeros: benches must erase real data |
| Erase 64 KB, block holding log data | 788 ms | 738–841 ms | 0.8 / 3.5 s | 83 KB/s, against 59 KB/s for 4 KB erases |
| Program one block (4 KB, 16 pages) of log data | 30 ms | up to 57 ms | 16 × 3.2 / 16 × 10 ms = 51 / 160 ms | Bytes 0xFF program nothing; all-zero blocks take 90 ms |
| Read | 1.1 MB/s | | | Blank check of the whole 8 MB: 11.5 s at boot |
| Erase ahead of the full 8 MB | 101 s | | | 127 × 64 KB + 14 × 4 KB, against about 141 s in 4 KB erases |
| Recovery scan at boot | 0.41 s | | | 99-block session left open by a reset |

High-performance mode would cut page program to 0.85 / 4 ms and sector
erase to 40 ms typical; not needed at 15 % flash busy time.

While recording, the flash thread is busy about 15 % of the time (30 ms per
205 ms block). With erase ahead done, nothing is erased while recording.
Start waits for a running erase-ahead step (same lock, at most one 64 KB
erase: 0.8 s typical, 3.5 s datasheet maximum), so an idle erase never
backs up the chunk queue.

- RAM:
  - one block being built, 4 KB;
  - the chunk queue of section 6, rule 2: 512 chunks of 16 samples, 2.5 s,
    86 KB. Highest use measured: 27 chunks in a 4.7 min recording.
    Worst case from the datasheet while recording: one 4 KB erase (240 ms,
    only if erase ahead has not finished) plus one block program (160 ms),
    400 ms, about 83 chunks. The queue could shrink to 128 chunks (0.6 s,
    21 KB); kept at 512 until the W25Q512JV is measured;
  - one block of read buffer for downloads, 4 KB.

## 9. Decisions (accepted 2026-12-19)

| # | Question | Decision |
| --- | --- | --- |
| D-1 | Time base of `t0_us` when synced | µs since Unix epoch, UTC, from the central (matches the SISMO_web contract). Unsynced: µs since boot, flag clear |
| D-2 | Who picks the session ID | ZUBoard, via Start all: UTC start time in seconds. Local Start: highest + 1, replaced by `next_session_id` (RD-3, section 5.1) |
| D-3 | Linear log, logical session delete | Accept: space comes back with Erase all (or when the newest session is deleted). A circular log would reuse holes but makes recovery by scan much harder |
| D-4 | Raw counts in flash, mg on the PC | Accept: lossless, cheap on the node; `lsb_per_g` in every block |
| D-5 | Range fixed per session | Refuse range changes while recording, like the rate, so one session has one scale |
| D-6 | Session name length | 12 bytes (fits the 64-byte record). Longer names would need 128-byte records |
