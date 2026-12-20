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
| DK MX25R64 (8 MB, whole chip) | 2 044 | 7.2 min | 14.4 min |
| W25Q512JV (64 MB) | 16 380 | 57.7 min | 115 min |

The DK flash cannot hold a full 20-minute drive at 3200 Hz. That is fine for
bench work (step 6) but worth knowing. If MCUboot later puts its secondary
slot on the same chip (step 10), the log partition shrinks accordingly.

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
| 2 | `GAP` | Samples were lost just before this block (ADXL313 FIFO overrun or full RAM buffer); `sample_index` tells how many |
| 3–15 | — | 0 |

### 3.3 Time base

`t0_us` is the time of the block's first sample, in µs, as a signed 64-bit
integer. Sample i of the block is at `t0_us + i × 1 000 000 / rate_hz`.

- **Synced** (`TIME_SYNCED` set): µs since the Unix epoch, UTC, as
  distributed by the central. This matches the SISMO_web contract, which
  uses seconds since the epoch derived from GPS time, so `t = t0_us / 1e6`.
- **Not synced**: µs since node boot. Still enough to order and space the
  blocks of one node, but not to compare nodes.

The node computes `t0_us` from the INT1 watermark time, minus the samples
already in the FIFO. Each block re-anchors the time every 0.21 s, so the
ADXL313's rate tolerance does not accumulate. How the time gets synced is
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
  - A local **Start** without an ID uses the highest ID in the index + 1.
  - An ID already present on the node is refused.
- Sample rate and range are fixed for a session. They are still repeated in
  every block, so the log stays self-describing.

## 5. Session index

Two 4 KB sectors (partition blocks 0 and 1), used in turn. The sector with
the highest valid `generation` is the current one.

### 5.1 Sector header (16 bytes)

| Offset | Size | Type | Field | Notes |
| --- | --- | --- | --- | --- |
| 0 | 4 | u32 | `magic` | 0x48444953: bytes `S I D H` |
| 4 | 1 | u8 | `version` | 1 |
| 5 | 3 | — | reserved | 0 |
| 8 | 4 | u32 | `generation` | Incremented at each compaction |
| 12 | 4 | u32 | `crc32` | Over bytes 0–11 |

There are 63 record slots of 64 bytes from offset 16 (16 + 63 × 64 = 4048).
An empty slot reads all 0xFF.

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
   in the sampling path. RAM buffering must cover the worst-case erase time:
   - W25Q512JV sector erase: 45 ms typical, 400 ms maximum.
   - 400 ms is about 2 blocks at 3200 Hz, so a 4-block (16 KB) RAM ring is
     the minimum. Measure in step 6.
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
   - Write an empty index sector with `generation + 1`.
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
3. Erase the block at the write pointer before using it. It may hold a
   half-programmed block.

If both index sectors are invalid, the log is rebuilt by scanning from log
block 0 until the first block that is erased or fails its CRC:

- Consecutive blocks with the same `session_id` form one session.
- Sessions that were only marked deleted come back (**D-3**).

Only the block being built in RAM, plus at most the block being programmed,
is lost at power failure. At 3200 Hz that is 0.21 s, or 0.42 s at most.

The PC tool applies the same rules to a raw dump. It checks every CRC and
reports gaps (`GAP` flag, `sample_index` jumps) instead of hiding them.

## 8. Numbers

- 20 min at 3200 Hz:
  - 3 840 000 samples → 5 681 blocks → 23.3 MB (22.2 MiB).
  - Write rate: 4.7 blocks/s, so one 4 KB erase plus 16 page programs every
    211 ms.
- RAM:
  - one block being built, 4 KB;
  - the ring buffer of section 6, rule 2, 16 KB or more;
  - one block of read buffer for downloads, 4 KB.

## 9. Decisions (accepted 2026-12-19)

| # | Question | Decision |
| --- | --- | --- |
| D-1 | Time base of `t0_us` when synced | µs since Unix epoch, UTC, from the central (matches the SISMO_web contract). Unsynced: µs since boot, flag clear |
| D-2 | Who picks the session ID | ZUBoard, via Start all: UTC start time in seconds. Local Start: highest + 1 |
| D-3 | Linear log, logical session delete | Accept: space comes back with Erase all (or when the newest session is deleted). A circular log would reuse holes but makes recovery by scan much harder |
| D-4 | Raw counts in flash, mg on the PC | Accept: lossless, cheap on the node; `lsb_per_g` in every block |
| D-5 | Range fixed per session | Refuse range changes while recording, like the rate, so one session has one scale |
| D-6 | Session name length | 12 bytes (fits the 64-byte record). Longer names would need 128-byte records |
