# Command protocol (v1)

Status: **approved v1** (plan step 2, approved by Denis 2026-12-19). Implementation starts in step 3.
**`protocol_version` 2** (step 9b, 2026-12-29, changes decided by Denis 2026-12-28 and 2026-12-29,
handoff §11): `SYNC_BEACON` in 20 bytes (section 5.5), `start_flags` in `REC_START` and
`REC_START_ALL` (section 5.2). Frames and every other command are unchanged. Step 9c
(2026-12-30) builds the node clock on the same version: starts need the lock or
`allow_unsynced`, and `GET_TIME` reports the clock (section 5.5). Receiver step R7
(2026-12-30) adds the scheduled start of `REC_START_ALL`, same version: a node before it
answers `UNSUPPORTED` to a future `start_at_us` (section 5.2).
**`protocol_version` 3** (step 10a, 2026-12-30, design approved by Denis the same day in
[security.md](security.md)): BLE bonding with an accept list, the `PAIR_OPEN`, `BOND_LIST` and
`UNPAIR` commands and the `USB_ONLY` status (section 5.8). Frames and every other command are
unchanged; over BLE, commands now need an encrypted link (section 3.2).
**`protocol_version` 4** (step 10b, 2026-12-31, design approved by Denis the same day in
[dfu.md](dfu.md)): `ENTER_DFU` defined (DFU mode), the new `DFU_SMP` carrying MCUmgr SMP
packets for the firmware update, `REC_STATUS` state 4 (section 5.6). Requests over USB may
now be up to 2,054 bytes (a `DFU_SMP`). Frames and every other command are unchanged.
`GET_TIME` grows to 25 bytes on the same version (2027-01-01, section 5.5): `rate_ppb` and
`slew_ppb`, found by the length.
Decisions marked **P-n** were accepted as proposed and are listed at the end. Block and session
formats are in [log_format.md](log_format.md).

## 1. Principles

- One binary protocol and one parser, carried by two transports: BLE GATT
  and USB CDC-ACM. A frame has the same bytes on both.
- The host (ZUBoard central, PC tool) sends **requests**. The node sends
  one **response** per request and, on its own, **events** (preview data,
  bulk download data).
- All multi-byte fields are little-endian. Strings are UTF-8, zero-padded
  to a fixed size.
- Times are i64 µs on the same time base as the log (`t0_us`, see
  log_format.md 3.3).

## 2. Frame

```
Request  (host → node):  | len u16 | id u8 | seq u8 |               payload | crc16 u16 |
Response (node → host):  | len u16 | id u8 | seq u8 | status u8   | payload | crc16 u16 |
Event    (node → host):  | len u16 | id u8 | seq u8 | status u8=0 | payload | crc16 u16 |
```

- `len`: total frame length in bytes, from `len` to `crc16` inclusive.
  - Minimum is 6 for a request and 7 from the node.
  - The maximum depends on the transport (section 3). The node reports it in
    `GET_VERSION`.
- `id`: command ID (section 5). A response carries the ID of its request.
  Events use their own IDs (0xE0–0xEF). The direction tells requests from
  responses, so no reply bit is needed.
- `seq`: chosen by the host and echoed in the response. For events it is a
  per-stream counter, so the host can detect a lost event. Bulk download
  events count from 0 at each `SESS_READ`.
- `status`: section 4.
- `crc16`: CRC-16/CCITT-FALSE over every byte from `len` up to the end of the
  payload:
  - polynomial 0x1021, init 0xFFFF, not reflected, no final XOR;
  - Zephyr: `crc16_itu_t(0xFFFF, …)`; Python: `binascii.crc_hqx(data, 0xFFFF)`.

Error handling:

- A frame with a bad CRC or an impossible `len` is **dropped without a
  reply**, because its `seq` cannot be trusted. The host retries after a
  timeout (proposal: 1 s, 3 tries).
- **Retries are safe**: for commands that change state (Start, Start all,
  Stop, Erase session, both Erase all commands, every Set, Reboot, Enter
  DFU, Pair open, Unpair), the node remembers the last `(id, seq)` and its response, per
  transport, for 5 s. A repeat within 5 s is answered from that copy and not
  executed again, so a retried Start does not open a second session.
  Read-only commands are always executed, so a new host run that restarts
  its `seq` at 0 never gets a stale answer. `DFU_SMP` is not remembered
  either (its replies are too large): a retried upload chunk is run again,
  and MCUmgr answers with the offset it wants next (section 5.6).

## 3. Transports

### 3.1 USB CDC-ACM

The serial line is a byte stream, so each frame is COBS-encoded and
followed by a 0x00 delimiter.

- After any error the receiver resyncs at the next 0x00.
- Overhead: at most 1 byte per 254, plus the delimiter.
- Maximum frame: 4200 bytes, enough for a whole 4096-byte log block in one
  `BULK_DATA` event. Requests up to 2,054 bytes: a `DFU_SMP` with a 2,048-byte
  SMP packet (protocol 4).
- On the DK: the "nRF5340 USB" connector (not the J-Link one). The node
  enumerates as a USB serial port, product "SISMO node", VID 0x2FE3 /
  PID 0x0004, with the chip's device ID as USB serial number, which tells
  the 4 nodes apart. 0x2FE3/0x0004 are the Zephyr Project test IDs, for
  development only (`CONFIG_SISMO_USB_VID` / `_PID`). The line settings
  (baud rate) are ignored.
- The node writes a 0x00 before each frame too, so a host that opens the
  port mid-stream resyncs at once.

### 3.2 BLE GATT

One frame per ATT write or notification, with no extra wrapping, because the
link layer already delimits packets.

- Maximum frame = negotiated ATT MTU − 3. The node offers ATT MTU 498, so
  frames go up to **495 bytes**; `GET_VERSION` reports the value for the
  connection that asks. The node sizes events to fit.
- One custom service (step 8, `src/transport/ble/`). UUIDs
  `6016000n-02fa-4f83-9fde-2e1481c4853a`:

| n | Characteristic | Properties | Carries |
| --- | --- | --- | --- |
| 1 | (service) | | |
| 2 | Command | write without response, write | Requests, up to 495 bytes (64 before step 10b-3), and at most the ATT MTU − 3 |
| 3 | Response | notify | Responses |
| 4 | Preview | notify | `PREVIEW_*` events |
| 5 | Bulk | notify | `BULK_*` events |

Keeping preview and bulk on their own characteristics lets the central
subscribe only to what it needs. Bulk download competes with preview for
airtime; the node pauses preview during a download (**P-4**), over BLE or
USB.

- Write with response is accepted too, for phone apps that only offer it.
- Advertising: connectable, every 100–150 ms, name `SISMO-<node_id>`
  (`SISMO` while the ID is 0), the service UUID in the scan response. The
  name follows `SET_IDENTITY` from the next advertising. One connection at
  a time.
- On connection the node asks for the 2M PHY and 251-byte data length. It
  prefers a 15–30 ms connection interval, and asks for 7.5–15 ms while a BLE
  download runs. The central decides.
- Security (step 10a, RD-6, [security.md](security.md)): LE Secure
  Connections bonding, Just Works, up to 3 bonds. Writing Command and
  subscribing to Response, Preview or Bulk need an encrypted link (ATT
  "insufficient encryption" before it). Pairing is accepted only while the
  pairing window is open: 120 s after `PAIR_OPEN` over USB, and 5 min after
  power-up while the node has no bond; it closes after one new bond.
  Outside it the node connects only to its bonds (filter accept list); scan
  requests stay open, so scanners still see it. USB needs no pairing.
- The preview is sent over BLE only, while a central is subscribed to
  Preview and the mode is not off. USB carries no preview in v1.
- Flow control: at most 8 notifications are queued in the stack. Preview
  events that find no room are dropped (the receiver sees the `seq` gap);
  bulk events wait for room.
- A BLE download uses chunks of 495 − 7 − 6 = **482 bytes**, so a 4096-byte
  block takes 9 `BULK_DATA` events. If the central stops taking them (link
  lost, notifications off), the 5 s stall rule below cancels the download.

Measured on the DK with a Windows 11 PC (MediaTek adapter, `tools/sismo_dl.py
--ble`), step 8:

| What | Result |
| --- | --- |
| Link | 2M PHY both ways, data length 251 bytes, ATT MTU 498 |
| Connection interval | Windows takes 15 ms, then 30 ms after the node's update request; 15 ms during a download (it does not grant 7.5 ms) |
| Download, 1.2 MB session | **131–142 kB/s**, every block CRC good (25 MB in about 3 min) |
| Download at a 30 ms interval (first build, no fast request) | 89 kB/s |
| FFT preview, 3 axes at 3200 Hz | one frame per axis every 0.621 s, one event per axis, 1.42–1.52 kB/s, none lost |
| Raw preview, 200 Hz | 206.0 Hz real, 40 samples per event, 1.44 kB/s, none lost |
| Recording 25 s with the FFT preview on | 123 blocks, no `GAP`, every sample; block jitter 19.5 µs (13.5 µs without BLE) |
| USB while BLE is connected | USB class check 5/5, 635–663 kB/s |

## 4. Status codes

| Code | Name | Meaning |
| --- | --- | --- |
| 0x00 | `OK` | |
| 0x01 | `UNKNOWN_CMD` | Unknown `id` |
| 0x02 | `BAD_LENGTH` | Payload length wrong for this command |
| 0x03 | `BAD_PARAM` | Value out of range (e.g. rate 1000 Hz) |
| 0x04 | `RECORDING` | Refused while recording (rate, range, erase, read) |
| 0x05 | `NOT_RECORDING` | Stop while idle |
| 0x06 | `NOT_FOUND` | Unknown session |
| 0x07 | `EXISTS` | Session ID already on the node |
| 0x08 | `FLASH_FULL` | No room to start, or to continue |
| 0x09 | `FLASH_ERROR` | Flash read, program or erase failed |
| 0x0A | `SENSOR_ERROR` | ADXL313 or I2C sensor did not answer |
| 0x0B | `UNSUPPORTED` | Not available on this hardware (battery before a gauge exists) |
| 0x0C | `BAD_CONFIRM` | Erase-all confirmation wrong or expired |
| 0x0D | `BUSY` | Another long operation is running (download, erase); also `ENTER_DFU` while recording, waiting or downloading, a start in DFU mode, `DFU_SMP` outside DFU mode or with no SMP buffer free (protocol 4) |
| 0x0E | `NOT_SYNCED` | Needs a locked clock: a start while not locked without `allow_unsynced`, or Start all with a start time (step 9c) |
| 0x0F | `INTERNAL` | Anything else; details in the node log |
| 0x10 | `USB_ONLY` | Accepted on USB only: `PAIR_OPEN` and `UNPAIR` over BLE (protocol 3) |

## 5. Commands

| ID | Name | Group |
| --- | --- | --- |
| 0x10 | `GET_VERSION` | Health |
| 0x11 | `GET_BATTERY` | Health |
| 0x12 | `GET_ENVIRONMENT` | Health |
| 0x13 | `SELF_TEST` | Health |
| 0x20 | `REC_START` | Recording |
| 0x21 | `REC_START_ALL` | Recording |
| 0x22 | `REC_STOP` | Recording |
| 0x23 | `REC_STATUS` | Recording |
| 0x30 | `SESS_LIST` | Sessions |
| 0x31 | `SESS_READ` | Sessions |
| 0x32 | `SESS_READ_ABORT` | Sessions |
| 0x33 | `SESS_ERASE` | Sessions |
| 0x34 | `ERASE_ALL_PREPARE` | Sessions |
| 0x35 | `ERASE_ALL_CONFIRM` | Sessions |
| 0x40 | `GET_RATE` | Config |
| 0x41 | `SET_RATE` | Config |
| 0x42 | `GET_RANGE` | Config |
| 0x43 | `SET_RANGE` | Config |
| 0x44 | `GET_PREVIEW` | Config |
| 0x45 | `SET_PREVIEW` | Config |
| 0x46 | `GET_IDENTITY` | Config |
| 0x47 | `SET_IDENTITY` | Config |
| 0x50 | `SYNC_BEACON` | Sync |
| 0x51 | `GET_TIME` | Sync |
| 0x60 | `REBOOT` | Maintenance |
| 0x61 | `ENTER_DFU` | Maintenance |
| 0x62 | `DFU_SMP` | Maintenance |
| 0x70 | `PAIR_OPEN` | Security |
| 0x71 | `BOND_LIST` | Security |
| 0x72 | `UNPAIR` | Security |
| 0xE0 | `PREVIEW_FFT` | Event |
| 0xE1 | `PREVIEW_RAW` | Event |
| 0xE2 | `BULK_DATA` | Event |
| 0xE3 | `BULK_END` | Event |

Payloads below list fields in order, with no padding. "Response" is the
payload after `status`, present only when `status` is `OK` unless stated
otherwise.

### 5.1 Health

**`GET_VERSION` (0x10)**: request empty.

Response:

| Type | Field | Notes |
| --- | --- | --- |
| u8 | `major` | |
| u8 | `minor` | |
| u8 | `patch` | |
| u8 | `protocol_version` | 4 (step 10b: DFU mode and `DFU_SMP`, section 5.6); 3 from step 10a (bonding, section 5.8); 2 from step 9b (20-byte `SYNC_BEACON`, `start_flags`); 1 before |
| char[8] | `extra` | e.g. `dev` |
| char[8] | `git_hash` | |
| u16 | `max_frame_len` | For the transport that asked |

**`GET_BATTERY` (0x11)**: request empty.
- Until a fuel gauge exists the status is `UNSUPPORTED`, with no payload.
- Later the response will be: u16 `mv`, u8 `percent`, u8 `charging`.

**`GET_ENVIRONMENT` (0x12)**: request empty. The TMP1075 is woken for one
one-shot conversion, about 5–7 ms, then goes back to shutdown.

Response:

| Type | Field | Notes |
| --- | --- | --- |
| u8 | `temp_source` | 0 none, 1 TMP1075, 2 nRF die sensor (fallback) |
| i16 | `temp_centi_c` | °C × 100 from `temp_source` |
| i16 | `die_centi_c` | nRF die temperature; -32768 (INT16_MIN) = not available. On the nRF5340 the TEMP peripheral belongs to the network core, so the app core reports -32768 (step 7) |
| u8 | `humidity_state` | 0 OK, 1 not present, 2 error |
| u16 | `rh_centi_pct` | %RH × 100, valid only if `humidity_state` = 0 |

The status is `OK` whenever some temperature is available. A missing SHT40 is
normal (`humidity_state` = 1), not an error.

**`SELF_TEST` (0x13)**: request empty. The response is always `OK` if the test
ran. Results are in the payload:

| Type | Field | Notes |
| --- | --- | --- |
| u16 | `failed_mask` | bit 0 ADXL313 IDs, bit 1 ADXL313 data, bit 2 flash ID, bit 3 flash read-back, bit 4 TMP1075, bit 5 index valid |
| u8 | `adxl_devid_ad` | As read |
| u8 | `adxl_devid_mst` | As read |
| u8 | `adxl_partid` | As read |
| u8[3] | `flash_jedec_id` | As read |
| u8 | `humidity_present` | |

### 5.2 Recording

**`REC_START` (0x20)**

Request:

| Type | Field | Notes |
| --- | --- | --- |
| u32 | `session_id` | 0 = node picks highest + 1 |
| u32 | `duration_s` | 0 = until Stop |
| char[12] | `name` | Optional |
| u8 | `start_flags` | Protocol 2. Bit 0 `allow_unsynced`: start even if the node is not locked to the receiver clock. Other bits 0 (`BAD_PARAM` otherwise) |

- The protocol 1 form (20 bytes, no `start_flags`) is still accepted and read
  as `start_flags` 0.
- A node that is not locked (`GET_TIME` `sync_state` below 2) answers
  `NOT_SYNCED` and starts nothing, unless bit 0 is set (step 9c). The host
  warns ("not locked to the receiver clock") and asks the user, then sends
  again with bit 0. A session started unsynced keeps local time to its end
  (`TIME_SYNCED` clear in every block); one started locked keeps receiver
  time to its end, bit 0 or not (handoff §11).

Response: u32 `session_id`, u32 `first_block`.

Possible errors: `RECORDING`, `EXISTS`, `FLASH_FULL`, `SENSOR_ERROR`, `BUSY`,
`BAD_PARAM`, `NOT_SYNCED`.

**`REC_START_ALL` (0x21)**: the same request as `REC_START` (with or without
`start_flags`), followed by i64 `start_at_us` (29 bytes, or 28 in the
protocol 1 form).
- `start_at_us` = 0 means start now.
- Otherwise the node starts when its synced clock reaches that time, so the 4
  nodes start on the same sample period (receiver step R7):
  - It needs a locked clock, else `NOT_SYNCED`, whatever `start_flags` says.
  - `session_id` must not be 0 (every node gets the same ID), and
    `start_at_us` must be 10 ms to 60 s ahead of the node's clock when the
    request arrives; else `BAD_PARAM`. Nothing starts.
  - The session is created at once and the response gives its ID and first
    block. `REC_STATUS` says 2 (waiting) until `start_at_us`, then 1. The
    session's `start_us` is `start_at_us`; its first sample is the first one
    timed at or after `start_at_us` (samples before it are dropped), so it
    lies less than one sample period after it.
  - The session keeps the receiver time base from the request (slew only).
    If the lock drops while waiting, the node still starts at `start_at_us`
    on its clock in holdover.
  - `duration_s` counts from `start_at_us`.
  - `REC_STOP` while waiting cancels: the empty session is erased and the
    response gives 0 blocks and 0 samples. The ID stays used (IDs are never
    reused), so a new start takes a new ID.
  - A node before R7 answers `UNSUPPORTED` to a future start time when locked.
- The ZUBoard sends it to each node over its own connection, with the same
  ID and start time (**P-1**).

Response: as for `REC_START`.

**`REC_STOP` (0x22)**: request empty.
- Response: u32 `session_id`, u32 `block_count`, u32 `sample_count`.
- Possible error: `NOT_RECORDING`.

**`REC_STATUS` (0x23)**: request empty.

Response:

| Type | Field | Notes |
| --- | --- | --- |
| u8 | `state` | 0 idle, 1 recording, 2 waiting for `start_at_us`, 3 downloading, 4 DFU mode (protocol 4) |
| u32 | `session_id` | 0 if idle |
| u32 | `blocks_written` | This session |
| u32 | `gap_count` | Number of `GAP` blocks this session |
| u32 | `free_blocks` | Erased or reusable blocks ahead of the write pointer |
| u32 | `total_blocks` | Log size |
| u16 | `rate_hz` | |
| u8 | `range` | |
| u8 | `time_synced` | |

### 5.3 Sessions

**`SESS_LIST` (0x30)**: request u8 `start_index`.

Response: u8 `total`, u8 `count`, then `count` entries of 44 bytes. The node
puts as many entries as fit in the frame; the host asks again from
`start_index + count`.

| Type | Field |
| --- | --- |
| u32 | `session_id` |
| u32 | `first_block` |
| u32 | `block_count` |
| u32 | `sample_count` |
| i64 | `start_us` |
| u16 | `rate_hz` |
| u8 | `range` |
| u8 | `flags`: bit 0 open, 1 recovered, 2 time synced |
| u8 | `node_id` |
| u8 | `wheel` |
| u16 | reserved |
| char[12] | `name` |

**`SESS_READ` (0x31)**: bulk download.

Request:

| Type | Field | Notes |
| --- | --- | --- |
| u8 | `mode` | 0 = by session, 1 = raw block range |
| u32 | `a` | Mode 0: `session_id`. Mode 1: first log block |
| u32 | `b` | Mode 0: first `seq`. Mode 1: unused (0) |
| u32 | `count` | Number of blocks; 0xFFFFFFFF = to the end |

- Response: u32 `blocks_to_send`, u16 `chunk_len`.
- Then the node streams `BULK_DATA` events and ends with one `BULK_END`.
- Refused while recording (`RECORDING`) in v1 (**P-3**).

**`BULK_DATA` (0xE2)** event: u32 `block` (log block number), u16 `offset`,
then up to `chunk_len` bytes copied straight from flash.
- Over USB a chunk is a whole block (offset 0, 4096 bytes).
- Over BLE a block takes several chunks.
- The host checks each block's CRC itself, against log_format.md.

**`BULK_END` (0xE3)** event: u32 `blocks_sent`, u8 `reason` (0 done, 1
aborted, 2 flash error).

To retry a bad block, the host sends a new `SESS_READ` with mode 1 for just
that block. There is no windowed ACK: USB and BLE notifications are already
reliable and ordered at link level, and the CRC catches the rest.

Target throughput: about 100 kB/s over BLE (25 MB in about 4 min, as in the
spec). Over USB, more than 420 kB/s is needed for "25 MB in under a minute".
Measured over BLE in step 8: 131–142 kB/s to a Windows PC (section 3.2).

Measured over USB (step 7, DK to a Windows 11 PC, `tools/sismo_dl.py`):
**637–647 kB/s**, every block CRC good (25 MB in about 40 s; the DK's 8 MB
log in 13 s). Getting there took two changes:

| Build | USB download |
| --- | --- |
| App core at 64 MHz, Zephyr CDC ACM class | 110 kB/s |
| 128 MHz, Zephyr class | 187 kB/s |
| 128 MHz, SISMO copy of the class (4 KB bulk IN transfers) | 640 kB/s |

- The startup code leaves the app core at 64 MHz (nRF5340 errata 42
  workaround); `CONFIG_SISMO_CPU_CLOCK_128MHZ` sets it to 128 MHz.
- Zephyr's CDC ACM class sends one 64-byte packet per transfer, and each
  packet goes through the work queue and two USB threads: about 145 µs of
  CPU per packet at 128 MHz. The SISMO copy (`sismo_cdc_acm.c`) hands the
  UDC driver 4 KB buffers, which it splits into packets in its interrupt
  handler.
- The PC side is not the limit: in the slow builds the tool spent 97 % of
  its time waiting in `serial.read`.

**`SESS_READ_ABORT` (0x32)**: request empty. The node stops after the current
chunk and sends `BULK_END` with `reason` 1.

**Stalled download** (decided 2026-12-23, after step 7): if the transport
takes no chunk for **5 s** (the host stopped reading: tool killed, port
closed, PC hung), the node cancels the download by itself.
- No `BULK_END` is sent, since nobody is reading it. A host that wakes up
  later sees no more events, times out, and re-reads what it misses.
- The node is then idle again: a new `SESS_READ` or `REC_START` works, with
  no `BUSY`. Before the 5 s, a new `SESS_READ` gets `BUSY`; the PC tool then
  sends `SESS_READ_ABORT` and retries.
- 5 s lets a PC pause for a while without losing the download.
- Same rule on BLE (step 8): it lives in the transport-independent core
  (`proto_tick`).

**`SESS_ERASE` (0x33)**: request u32 `session_id`.
- It marks the session deleted (log_format.md section 6, rule 6). Instant.
- Possible errors: `NOT_FOUND`, `RECORDING`.

**`ERASE_ALL_PREPARE` (0x34)**: request empty.
- Response: u32 `nonce`, random and valid for 10 s.
- Possible error: `RECORDING`.

**`ERASE_ALL_CONFIRM` (0x35)**: request u32 `nonce`, u32 `code` = 0x45524153
(its hex digits spell `ERAS` in ASCII; sent little-endian like every field,
so the bytes on the wire are `53 41 52 45`).
- The node erases only if `nonce` matches the last `PREPARE` and the code
  matches. Otherwise it returns `BAD_CONFIRM` and invalidates the nonce.
- A single stray frame can never wipe the log: it takes two commands, a
  fresh random value and a constant.

### 5.4 Config

All config is persisted with Zephyr settings (internal flash), not in the
log. Rate and range changes are refused while recording (`RECORDING`).

| Command | Request | Response |
| --- | --- | --- |
| `GET_RATE` 0x40 | — | u16 `rate_hz` |
| `SET_RATE` 0x41 | u16 `rate_hz`: 1600 or 3200, else `BAD_PARAM` | — |
| `GET_RANGE` 0x42 | — | u8 `range` (0–3, as in the log) |
| `SET_RANGE` 0x43 | u8 `range` | — |
| `GET_PREVIEW` 0x44 | — | as `SET_PREVIEW` request |
| `SET_PREVIEW` 0x45 | see below | — |
| `GET_IDENTITY` 0x46 | — | u8 `node_id`, u8 `wheel` |
| `SET_IDENTITY` 0x47 | u8 `node_id` (1–254), u8 `wheel` (1 FL, 2 FR, 3 RL, 4 RR; same codes as the log) | — |

`SET_PREVIEW` request:

| Type | Field | Notes |
| --- | --- | --- |
| u8 | `mode` | 0 off, 1 FFT, 2 decimated raw |
| u8 | `axis_mask` | bit 0 x, 1 y, 2 z |
| u16 | `fft_max_hz` | Upper edge of the band sent, 1–200, default 200 |
| u8 | `fft_scale` | 0 linear, 1 log |
| u16 | `raw_rate_hz` | Decimated rate: 100, 200 (default, the rate SISMO_web shows) or 400; other values `BAD_PARAM` |

### 5.5 Sync

**`SYNC_BEACON` (0x50)**, sent by the receiver to each node once a second
(protocol 2, sync method D, RD-4 amendment of 2026-12-29). It says "event
`event_counter` of this link was at receiver time `central_time_us`": both
radios see a connection event's anchor point at the same instant and number
the events the same way, so how long the beacon takes to arrive does not
matter. The node finds its own anchor time of that event (a ring of the last
few seconds) and gets an exact pair (node time, receiver time).

| Type | Field | Notes |
| --- | --- | --- |
| i64 | `central_time_us` | Receiver UTC (µs since 1970) at the anchor of event `event_counter` |
| u32 | `beacon_seq` | Counts per link from 0 |
| u16 | `event_counter` | The connection event of this link the time is for |
| u8 | `epoch` | Steps of the receiver clock; a new value means "drop your sync and acquire again" |
| u8 | `flags` | Bit 0 time source GPS (else host clock); bit 1 receiver holding; bit 7 queue-time stamp (method B, `event_counter` unused). Bits 0–1 for the node log only |
| u32 | `boot_id` | Random, drawn by the receiver at each boot: names the receiver clock |

- **No response** (**P-6**), to save airtime.
- The protocol 1 form (12 bytes: `central_time_us`, `beacon_seq`) and any
  other length are ignored.
- A queue-time beacon (bit 7) is ignored: the node pairs anchor beacons only.
- What the node does with the pairs (step 9c, `src/timesync/sync_clock.c`;
  handoff §11, TS-3 starting values):
  - **Fit:** a line over the last 16 pairs of one receiver clock (`boot_id`,
    `epoch`). Another clock, time going back, or 60 s without a pair starts
    the fit again.
  - **Acquire** (not recording, not locked): from the third pair, every
    beacon steps the clock onto the fit. Until the first step, node times
    stay local (`TIME_SYNCED` clear).
  - **Lock** (not recording): 16 pairs, residual under 20 µs rms, rate moved
    under 0.5 ppm over the last 8 beacons, clock within 20 µs of the fit.
    Once locked, it stays locked while the residual and the clock error stay
    under 20 µs (hysteresis: the rate test is for gaining the lock only, as a
    receiver still steering its rate made the lock flap on the bench),
    checked at each beacon.
  - **Track** (locked, or recording synced): slew only, the rate set to the
    fit's plus the error over 60 s, that correction capped at 20 ppm. A
    change applies from the time the beacon is handled; earlier times keep
    the previous rate, so no converted time moves.
  - **Holdover:** no beacon, the clock goes on at its last rate; "locked"
    clears 60 s after the last beacon.
  - **Recording:** a session started unsynced only fills the fit; one started
    locked slews only, never steps or locks again until it stops; its blocks
    begun 5 min after the last beacon are `SYNC_DEGRADED` to its end
    (log_format.md 3.2).
  - **Another receiver clock** (`boot_id` or `epoch`): while recording,
    measured only, the session holds on the old clock; otherwise the clock is
    dropped (local times) and acquired again from the third pair.

**`GET_TIME` (0x51)**: request empty.

Response:

| Type | Field | Notes |
| --- | --- | --- |
| i64 | `now_us` | Receiver UTC µs once the clock is acquired (and not in a session started unsynced), else µs since boot |
| u8 | `sync_state` | 0 none (no beacon yet), 1 acquiring (or holdover past 60 s), 2 locked. Starts need 2 or `allow_unsynced` |
| i32 | `last_correction_us` | Clock error at the last beacon used (fit minus clock, before the slew), or the last step; clamped to i32 (the first step is the whole UTC offset) |
| u32 | `ms_since_sync` | Since the last beacon of the clock's receiver; `0xFFFFFFFF` if none |

**The node's rate and slew in `GET_TIME`** (2027-01-01, decided by Denis the same day: both
fields, no new `protocol_version`; built). Two fields appended to the response (17 → 25 bytes):

| Type | Field | Notes |
| --- | --- | --- |
| i32 | `rate_ppb` | The rate the node applies to follow the receiver clock, `r` of `sync_clock.h` × 10⁹: how much faster (+) or slower (−) the receiver clock runs than the node's crystal. About the two crystals' difference (the DK against the XIAO: about +30,000 ppb). `0x80000000` before the clock is acquired |
| i32 | `slew_ppb` | The tracking correction in it, (`r` − `b`) × 10⁹: the rate added on top of the fit's rate to bring the clock back onto the fit, `err / SC_TRACK_TAU_S` capped at ±20,000 ppb (20 ppm). + when the clock was behind the fit (sped up). 0 right after a step (the clock is put on the fit); `0x80000000` before the clock is acquired |

- **Why:** `last_correction_us` is the error in whole µs. Once locked the error is well under
  1 µs, so it reads 0 at every beacon (600 readings out of 600 in 10 min, SISMO_web diagnostics
  page, 2027-01-01) although the node keeps slewing. With `SC_TRACK_TAU_S` 60 s, an error of
  0.1 µs gives a slew of about 1.7 ppb: `slew_ppb` shows the loop working at 1 ppb resolution, and
  its sign and size say whether a node is drifting away (the cap, ±20,000, is reached only far
  off). `rate_ppb` follows the crystals over hours and with temperature (handoff 9, not yet
  measured): a node whose crystal moves fast shows it there first.
- **Nothing else changes in the loop:** `rate_ppb` is the clock's `r`, already kept; `slew_ppb`
  needs one value more in `sync_clock_t`, the correction `prv_slew()` computes (`corr`), kept
  beside `last_err_us` and read under the same spinlock. Both hold their values between beacons,
  as `last_correction_us`.
- **Hosts:** the fields are found by the response length (25 bytes), so no new
  `protocol_version` (as for R7's scheduled start, same version). Today's readers: the receiver
  (`nt_parse_get_time`, length at least 17: unchanged) and SISMO_web (`struct.unpack_from`:
  unchanged) accept the longer answer; `sismo_dl.py` unpacks exactly 17 bytes and is updated in
  the same step (prints both when present).
- **Then, in SISMO_web:** `slew_ppb` and `rate_ppb` in the diagnostics nodes table, and the chart
  "Node clock corrections" in ppb from `slew_ppb` (contract minor version).
- **Measured (DK node 1 through the receiver, locked, 6 reads over 50 s):** `rate_ppb` +34,101 to
  +34,254 (the DK crystal against the XIAO's), `slew_ppb` −9 to +10 (a clock error of about
  ±0.6 µs at 60 s), `last_correction_us` 0 each time.

`now_us` is on the same time base as the sample timestamps (TIMER2 on the HFXO, through
`timebase_from_local()`), and so is a session's `start_us`. Before 2026-12-25 it read the
uptime clock (LFXO), which drifts from the sample times by about 15 ppm (2.0 s after 38 h
measured); see handoff.md section 11.

### 5.6 Maintenance

**`REBOOT` (0x60)**: request empty. The node answers `OK`, closes any
session properly, then reboots after about 100 ms.

**`ENTER_DFU` (0x61)**: request empty (protocol 4, step 10b, [dfu.md](dfu.md) 5).
- Refused with `BUSY` while recording, waiting for a scheduled start or
  downloading (stop first); `UNSUPPORTED` on a node without MCUmgr.
- Otherwise `OK` and the node is in **DFU mode**: the preview stops,
  `REC_START` and `REC_START_ALL` answer `BUSY`, `DFU_SMP` is accepted.
  `REC_STATUS` reports state 4. Sent again in DFU mode: `OK`, restarts the
  idle time.
- Over BLE the node asks for the short connection interval (7.5–15 ms) while
  in DFU mode, as during a download (step 10b-3).
- DFU mode ends on a reset (`REBOOT`, or the reset that installs an update),
  or 10 min after the last `ENTER_DFU` or `DFU_SMP`.
- Accepted over USB and BLE (the link is encrypted and bonded; MCUboot only
  installs images signed with the SISMO key).

**`DFU_SMP` (0x62)**: request one SMP packet (MCUmgr, 8-byte SMP header and
CBOR body, 1 to 2,048 bytes). Response: the SMP reply packet.
- Only in DFU mode, else `BUSY`; empty or over 2,048 bytes `BAD_LENGTH`;
  `BUSY` if no SMP buffer is free; `INTERNAL` if MCUmgr did not answer
  within 5 s or its reply did not fit the frame.
- An SMP error is not a protocol error: the status is `OK` and the error is
  in the SMP reply (`rc`, or `err` with SMP version 2).
- The node runs MCUmgr's image group only (upload, image state: list, mark
  for install). The host resets the node with `REBOOT`; MCUboot then checks
  the signature and installs (overwrite-only, the app and network core images
  in one operation, dfu.md 3).
- Over BLE a request is at most 495 bytes and the ATT MTU − 3 (step 10b-3;
  64 before), so an SMP packet of at most 489 bytes. Through the SISMO
  receiver the same (its relay limit, SISMO_receiver `relay_protocol.md` 2.2).

### 5.7 Preview events

Both preview events start with this header:

| Type | Field | Notes |
| --- | --- | --- |
| u32 | `frame` | Frame counter |
| i64 | `t_us` | Time of the first sample in the window |
| u16 | `rate_hz` | Nominal rate: 1600 or 3200 |
| u32 | `rate_mhz` | Measured ADXL313 rate in mHz (RD-5), e.g. 3296171 for 3296.171 Hz; 0 = not measured yet, use `rate_hz` |
| u8 | `axis` | 0 x, 1 y, 2 z, 3 all (raw) |

The ADXL313 runs about 3 % away from its nominal rate, differently on each
node (review point 5). `rate_mhz` is the rate the node measures from the
hardware-timestamped INT1 edges, so each frame describes itself and the
receiver needs no other state.

**`PREVIEW_FFT` (0xE0)**: after the header:

| Type | Field | Notes |
| --- | --- | --- |
| u16 | `n_fft` | 2048 |
| u16 | `first_bin` | |
| u16 | `n_bins` | |
| u8 | `scale` | |
| u16 or u8 | magnitudes | `n_bins` values |

- One event per axis. A spectrum that does not fit in one frame is sent as
  several events, each with its own `first_bin` (at ATT MTU 247: 105 + 24
  bins at 3200 Hz; at MTU 498 one event).
- Built by `src/preview/preview_engine.c` (host-tested on native_sim), fed
  from the sampling thread through a queue to a low-priority thread.
- Bin k is at k × `rate_mhz` / 1000 / `n_fft` Hz (k × `rate_hz` / `n_fft`
  if `rate_mhz` is 0).
- Linear scale: u16, amplitude in 0.1 mg units, so a sine of amplitude A mg
  reads A. This is the same convention as SISMO_web's `mag_mg` (Hann window,
  mean removed).
- Log scale: u8, 0.5 dB steps from 0.01 mg (value = 40 × log10(A / 0.01 mg),
  0 at or below 0.01 mg, 255 at or above about 23.7 g).
- Computed exactly as SISMO_web: mean removed, symmetric Hann window
  (`numpy.hanning(2048)`), magnitude 2 × |X_k| / sum(window). Windows do not
  overlap. A sine between two bins reads up to 15 % low (Hann scalloping).

**`PREVIEW_RAW` (0xE1)**: after the header:

| Type | Field |
| --- | --- |
| u16 | `lsb_per_g` |
| u16 | `n` |
| i16[3] × `n` | Samples, low-pass filtered then decimated |

- Two FIR stages through 800 Hz: 3200 Hz ÷ 4 or 1600 Hz ÷ 2, then ÷ 2, 4
  or 8 to 400, 200 or 100 Hz. The low-pass runs before each decimation.
- Response at both recording rates: flat within 0.1 dB from 0 to
  0.4 × `raw_rate_hz`, at least 60 dB down from 0.5 × `raw_rate_hz`. Only
  0 to 0.4 × `raw_rate_hz` is clean (0–80 Hz at 200 Hz).
- The real output rate is `raw_rate_hz` × `rate_mhz` / (1000 × `rate_hz`)
  (about 3 % off the nominal 100, 200 or 400 Hz).
- `t_us` is the time the first sample stands for: the filter delay
  (about 105 ms at 200 Hz) is already subtracted, scaled to the measured
  rate. Output m stands for input m × D (D = rate_hz / raw_rate_hz), as
  CMSIS `arm_fir_decimate_f32` computes it (checked with an impulse, step 8).
  Host test: a 20 Hz sine comes out within 0.64 counts of 500 at the times
  the headers give.
- After the preview starts, or after a gap, the filters start from zero:
  the first ~0.2 s ramp up from 0 (z reads low for a moment).
- Coefficients: `src/dsp/dsp_fir_tables.c`, generated by
  `tools/gen_fir.py`.

Preview bandwidth (frame overhead included):

| Mode | Per axis | Total |
| --- | --- | --- |
| FFT at 3200 Hz | 129 bins (1.5625 Hz each) every 0.64 s | about 1.4 KB/s for 3 axes |
| FFT at 1600 Hz | 257 bins (0.78 Hz each) every 1.28 s | about 1.3 KB/s for 3 axes |
| Raw at 200 Hz | — | about 1.3 KB/s for 3 axes |

All three are under the ~2 KB/s per node budget.

### 5.8 Security

Protocol 3 (step 10a, [security.md](security.md) section 4). `PAIR_OPEN` and `UNPAIR` change the
node's security, so they are accepted on USB only (`USB_ONLY` over BLE, SEC-6) and are retry-safe
like every changing command.

**`PAIR_OPEN` (0x70)**: u16 `window_s`, 0 closes the window, else 1 to 600 (`BAD_PARAM` above);
the PC tool sends 120. The window replaces any time left. Response: u16 `window_s_left`.

**`BOND_LIST` (0x71)**: request empty, any transport (read only). Response:

| Type | Field | Notes |
| --- | --- | --- |
| u8 | `count` | Bonds kept |
| u8 | `max_bonds` | 3 |
| u16 | `window_s_left` | 0: the pairing window is closed |
| u8 | `link_security` | Of the BLE link now: 0 none or no link, 1 encrypted, 2 encrypted and bonded |
| `count` × (u8[6], u8) | `bt_addr`, `bt_addr_type` | The bonds' identity addresses, little-endian, type 0 public, 1 random |

**`UNPAIR` (0x72)**: u8[6] `bt_addr`, u8 `bt_addr_type`; type 0xFF deletes every bond. A central
connected with that bond is disconnected, and advertising restarts with the new accept list.
Response: u8 `bonds_left`. An address with no bond: `NOT_FOUND`. With no bond left and the window
closed, no central can connect over BLE until `PAIR_OPEN` (or a reboot, which opens the 5 min
window).

PC tool: `sismo_dl.py pair --open [S]`, `pair --close`, `bonds`, `unpair ADDR` or
`unpair --all` (USB). Over `--ble` the PC pairs when it connects.
## 6. Example

`REC_STATUS` request with `seq` = 7. The CRC is shown as `cc cc`; the real
value is computed in the step 3 tests.

```
06 00  23  07  cc cc
```

The node answers with the same `id` and `seq`, then `status` 00 and 25
payload bytes, so `len` = 32 (0x20):

```
20 00  23  07  00  <25 payload bytes>  cc cc
```

## 7. Decisions (accepted 2026-12-19)

| # | Question | Decision |
| --- | --- | --- |
| P-1 | "Start all" as a broadcast | v1: the ZUBoard sends `REC_START_ALL` to each connected node with the same ID and a common future `start_at_us`. A true radio broadcast (advertising) only if that proves too slow |
| P-2 | Clock setting over the protocol | `SYNC_BEACON` gives a coarse time only; fine sync is step 9 and stays open in the handoff |
| P-3 | Download while recording | Refuse in v1 (flash and radio bandwidth go to recording) |
| P-4 | Preview during download | Paused automatically, resumed after `BULK_END` |
| P-5 | USB framing | COBS + 0x00 delimiter (robust resync) rather than a start byte + length |
| P-6 | Response to `SYNC_BEACON` | None |
| P-7 | FFT magnitude units | 0.1 mg linear (u16), or 0.5 dB log (u8), selectable |
