# Handoff — SISMO sensor node firmware (nRF5340)

Handoff for Claude Code in VS Code. Read this file fully before writing any code.
Living spec (French, source of truth for decisions): "Spec — Plateforme ZUBoard : Vibrations (Phase 1) et Sonar (Phase 2)", https://claude.ai/artifact/FpecySwMNStNasRP8cnCbr, section "Étape B — 4 capteurs sans fil".
Review decisions RD-1 to RD-4 (RD-4 amended 2026-12-22): `docs/review_2026-12-20.md`.

Prepared 2026-12-14. The nRF5340 DK is ordered but may not have arrived yet: anything that can be built and tested on `native_sim` should be.

## 1. Context

SISMO is Phase 1 of a ZUBoard 1CG project: measure vibrations on a Hyundai Ioniq 5 (recurring vibration around 118 km/h) to find which wheel is out of balance. Four wireless sensor nodes, one near each wheel, each with an ADXL313 accelerometer, record full-rate data to local flash and stream a live spectrum preview to the ZUBoard over Bluetooth LE. The ZUBoard (backend, simulator and web page already working, repo `C:\git\SISMO_web`) displays results on a phone.

This repo is the **node firmware only**. The receiver (Seeed XIAO nRF52840 on the ZUBoard, Zephyr board `xiao_ble`) is a separate, later project.

## 2. Hardware

| Item | Choice | Notes |
| --- | --- | --- |
| MCU | nRF5340 (Nordic) | App core: Cortex-M33 at 128 MHz, FPU, 1 MB flash, 512 KB RAM. Network core runs the BLE controller. |
| Dev board | nRF5340 DK (onboard J-Link) | Board target `nrf5340dk/nrf5340/cpuapp`. The DK has an onboard 64 Mbit QSPI flash (MX25R64): use it for logging until the external flash is wired. |
| Accelerometer | ADXL313 on EVAL-ADXL313-Z | 4-wire SPI only (no 3-wire), INT1 only (INT2 not connected on the eval board). |
| Log flash (target) | Winbond W25Q512JV, 512 Mbit / 64 MB | SPI NOR, **4-byte addressing** required. 4 KB erase sectors. |
| Receiver | Seeed XIAO nRF52840 (DigiKey 1597-102010448-ND) on the ZUBoard over USB-C (BLE central) | Out of scope here. Replaces the out-of-stock Nordic nRF52840 Dongle. Zephyr board `xiao_ble`; no onboard debugger (UF2 bootloader, or SWD through the DK's Debug out header). |
| Power (later) | Single-cell protected LiPo, 200–500 mAh | Charger not chosen yet (nPM1100 / nPM1300 / BQ25180 / BQ24074 / MCP73833). Battery level command must exist; return "unsupported" until a gauge exists. |
| Temperature sensor | TI TMP1075DGKR (VSSOP-8, 0.65 mm pitch) on I2C, on an adapter board | 3.3 V rail only. A0/A1/A2 to GND (address 0x48), 4.7–5 kΩ pull-ups on SDA/SCL, 0.01–0.1 µF bypass. ALERT unused for now. Zephyr driver: `ti,tmp1075` (NCS v3.4.3), used with `shutdown-mode` for one-shot readings. Datasheet: https://www.ti.com/lit/ds/symlink/tmp1075.pdf |
| Humidity sensor (optional, later) | e.g. Sensirion SHT40 with PTFE membrane, same I2C bus (address 0x44) | For enclosure leak detection. Not fitted yet: code must work without it and report "not present". |
| Final module (later) | Raytac MDBT53-DB-40, Fanstel BT40F, or factory-assembled board | Keep board-specific code in devicetree overlays so changing module is an overlay change. |

Environment: on the node, near the wheel, outside the car. Must operate down to −15 °C. Never charges below 0 °C (hardware charger thermistor handles this, not firmware).

## 3. Requirements

| Area | Requirement |
| --- | --- |
| Sampling | ADXL313 at 3200 Hz, 3 axes, 16-bit per axis = 19.2 KB/s. Rate configurable by command (at least 1600 and 3200 Hz), **only between sessions**. |
| Range | Configurable ±0.5 / ±1 / ±2 / ±4 g. |
| Recording | Every sample logged to flash. Target ~20 min per drive (~23 MB raw, ~25 MB with headers). |
| Live preview | 2048-point real FFT per axis on the node (a new frame every 0.64 s at 3200 Hz). Send only the 0–200 Hz band as 16-bit or log-scaled magnitudes. Alternative mode: low-pass filtered, decimated raw samples (100, 200 or 400 Hz). **Always low-pass before decimating.** Filter coefficients from a small per-rate lookup table. The preview is for seeing a wheel peak while driving; analysis is done offline from the full-rate flash data (RD-1). The receiver or SISMO_web turns the node's FFT frames into SISMO_web `spectrum` messages. |
| Radio | BLE peripheral, 2M PHY, max MTU and data length extension. Preview bandwidth ~2 KB/s per node. |
| Download | Same command protocol over BLE and USB. USB = CDC-ACM serial port (nRF5340 native USB), **not** a mass-storage/FAT drive. |
| Time sync | Each block header carries a synced timestamp. Method (RD-4): the central sends `SYNC_BEACON` over GATT; the node filters them (keeps the least-delayed ones) and corrects its local clock. Target: about 1 ms between nodes (about 6° at 15 Hz). The diagnostic compares amplitude per wheel; phase between wheels is not required. Nodes are lined up by time, never by block count: each ADXL313 runs on its own oscillator, whose rate also wanders by 50–110 ppm within a session (step 6), so the PC tool times each sample from the block timestamps (RD-4 amendment) and reports the fitted rate only as a diagnostic. The DPPI radio-beacon sync (a few µs) is not built; it stays an option if phase turns out to matter. |
| RAM budget | FFT working set ≤ ~100 KB (3 axes, double-buffered, float). |
| Power | Target average ≤ 10 mA total while recording. |
| Updates | MCUboot, DFU over BLE and USB (Zephyr MCUmgr). |

## 4. Flash log format

Raw append-only log, no filesystem.

- Flash split into 4 KB blocks (erase sector size).
- Reserved area at the start: session index (session ID, start time, first block, block count, node ID). Keep it small and rewritable; the log must still be recoverable by scanning block headers if the index is lost or stale.
- Each block = header + packed samples (x, y, z as int16, little-endian), filling the rest of the block.

Header fields (exact sizes to be designed; propose them in `docs/log_format.md` before coding):

| Field | Purpose |
| --- | --- |
| Magic number | Identify a valid block |
| Format version | Allow the format to evolve |
| Session ID | Tie the block to its recording |
| Sequence number | Order blocks within a session |
| Timestamp of first sample | Synced time base shared by the 4 nodes |
| Sample rate (and range) | Rebuild each sample's time; logs stay self-describing when the rate changes |
| Sample count | Last block of a session may be partial |
| CRC (CRC-32 over header + payload) | Detect incomplete or corrupted blocks |

Behaviour: writing is append-only. If power fails mid-drive, only the last partial block is lost. Erase is done ahead of the write pointer, never in the sampling path.

## 5. Command protocol

One binary protocol, one parser, two transports (a BLE GATT characteristic pair and USB CDC-ACM). Propose the framing in `docs/protocol.md` before coding; suggested: `[length][command ID][request seq][payload][CRC-16]`, with a response carrying the same seq and a status code.

| Group | Command | Detail |
| --- | --- | --- |
| Recording | Start | Optional duration or session name |
| Recording | Stop | Closes the current session |
| Recording | Status | Recording or not, current session, free flash |
| Recording | Start all | Broadcast by the ZUBoard so all 4 nodes start the same session |
| Sessions | List | Sessions in the index |
| Sessions | Read | One session or a range of blocks (bulk transfer) |
| Sessions | Erase session | Erase one session's blocks |
| Sessions | Erase all | Requires a confirmation code, so a stray packet cannot wipe the logs |
| Config | Sample rate | Get/set, e.g. 1600 or 3200 Hz; refused while recording |
| Config | ADXL313 range | ±0.5, ±1, ±2, ±4 g |
| Config | Preview mode | Decimated raw or FFT; FFT band |
| Config | Node identity | Node ID and wheel position (e.g. front left); persisted (Zephyr settings) |
| Sync | Sync beacon | Sent by the central |
| Sync | Get time | Check clock offset |
| Health | Battery | Level and voltage ("unsupported" until hardware exists) |
| Health | Temperature | Enclosure temperature from the TMP1075 (one-shot reading, sensor kept in shutdown otherwise), plus humidity when the optional sensor is present. nRF internal TEMP sensor only as a fallback: it reads the die, warmer than the enclosure. |
| Health | Version | Firmware version |
| Health | Self-test | Reads ADXL313 IDs, checks flash |
| Maintenance | Reboot | |
| Maintenance | Firmware update | Enter DFU mode (MCUboot / MCUmgr) |

## 6. Software stack and conventions

- nRF Connect SDK (Zephyr RTOS), built with sysbuild so the network core image (BLE controller) is included. Use the NCS version installed by the nRF Connect for VS Code extension; record the exact version in `README.md` and pin it (west manifest or documented version).
- Devicetree overlays for all pins and buses; Kconfig fragments for features (`prj.conf`, plus overlays such as `usb.conf`, `debug.conf`).
- CMSIS-DSP for filtering and FFT (`arm_rfft_fast_f32`, `arm_fir_decimate_f32` or biquads).
- Coding standard: **BARR-C style plus a MISRA-inspired subset** (same as the existing ADXL313 driver). Fixed-width integer types, no dynamic allocation after init, every return code checked.
- Unit tests with Zephyr `ztest`, runnable on `native_sim` (log format, CRC, protocol parser, DSP chain with synthetic sines). Hardware-dependent code behind small interfaces so it can be faked.
- Keep the sampling path (ADXL313 FIFO read → ring buffer) at the highest priority; flash writes, DSP and BLE run in lower-priority threads fed by queues. The sampling path must never block on flash or radio.

## 7. Existing code to reuse: ADXL313 driver

A C driver for the ADXL313 already exists and works on the ZUBoard ARM core (Vitis). It is bus-agnostic (SPI/I2C transport layer), with optional FIFO, configurable init (bandwidth, resolution, sensitivity, activity detection, no inactivity), offset calibration via the OFS registers (board flat, Z = +1 g), output in mg.

It has already been copied unchanged into `lib/adxl313/` from `C:\git\vitis_wsp_2025\hello_world\src\adxl313` (the original stays the reference). The core is bus-agnostic through `adxl313_bus_t` (`read`/`write` callbacks with a `ctx`, see `adxl313.h`). `adxl313_port_xspi.*` is the Xilinx AXI Quad SPI port and `main_probe.*` the Vitis probe app: keep them as references only, do not build them. The datasheet and eval-board schematic are in `docs/datasheets/`. Port by replacing only the transport layer with Zephyr's SPI API (`spi_dt_spec`, SPI mode 3) and INT1 with a Zephyr GPIO interrupt. Register logic, FIFO handling and motion detection must stay the same. Zephyr has an ADXL345 driver but may not have an ADXL313 one: do not switch to a different driver without asking.

## 8. Suggested repo layout

```
SISMO_node/
  CMakeLists.txt  prj.conf  sysbuild.conf  Kconfig
  boards/nrf5340dk_nrf5340_cpuapp.overlay
  lib/adxl313/            # existing driver (copied) + new adxl313_port_zephyr.c
  src/
    main.c
    sampling/             # FIFO read thread, ring buffer, timestamps
    log/                  # block log, session index, flash backend
    dsp/                  # filter, decimation, FFT, band extraction
    protocol/             # framing, parser, command handlers
    transport/ble/        # GATT service, preview notify, bulk read
    transport/usb/        # CDC-ACM
    timesync/
  tests/                  # ztest suites for native_sim
  docs/handoff.md  docs/log_format.md  docs/protocol.md  docs/wiring.md
  docs/datasheets/        # ADXL313 datasheet, EVAL-ADXL313-Z schematic
  README.md
```

## 9. Plan (do in order, one step at a time; stop and report after each)

1. **Toolchain and skeleton.** Create the repo, build a minimal app for `nrf5340dk/nrf5340/cpuapp` with sysbuild, logging over the DK's J-Link virtual COM port. Also build the test suite for `native_sim`. Done when both build and a test passes.
2. **Design docs.** Write `docs/log_format.md` (exact header layout, sizes, samples per block, index layout) and `docs/protocol.md` (framing, command IDs, status codes, bulk transfer). Show them to Denis before implementing.
3. **Log format + protocol parser, host-tested.** Implement both against an in-memory flash fake, with ztest coverage: append, power-loss recovery by header scan, CRC failures, erase-all confirmation, rate change refused while recording.
4. **DSP chain, host-tested.** Low-pass + decimation and 2048-point FFT with 0–200 Hz band extraction. Test with synthetic sines (e.g. 15 Hz, a typical wheel frequency at 118 km/h, plus out-of-band noise) at 1600 and 3200 Hz.
5. **ADXL313 on the DK.** Wire the EVAL-ADXL313-Z to the DK over SPI (document pins in `docs/wiring.md`), read the device and part IDs (check expected values against the datasheet), then FIFO streaming at 3200 Hz with an INT1 watermark interrupt. Capture the INT1 time in a hardware timer (GPIOTE → DPPI → TIMER) to timestamp the FIFO reads (RD-4). Done when no samples are lost over 10 s and the real rate is measured and reported (the datasheet gives no rate tolerance). Then add the TMP1075 on the DK's Arduino I2C pins (devicetree overlay, document pins in `docs/wiring.md`): done when a one-shot reading matches room temperature within about 1 °C.
6. **Logging to the DK's onboard QSPI flash** (MX25R64, 8 MB: 7.2 min at 3200 Hz). Full sessions, recovery after a reset mid-recording. Skip erasing blocks that already read blank, erase in 64 KB blocks where possible, erase ahead while idle, and measure erase times (RD-2). Add the never-reused session ID counter to the index header and update `docs/log_format.md` 5.1 (RD-3). Keep the flash backend swappable for the W25Q512JV (4-byte addressing) later.
7. **USB CDC-ACM transport.** Commands and bulk session download from a small Python PC tool (`tools/sismo_dl.py`) that checks CRCs, gives each sample its own time by interpolating between block timestamps (not from one fitted rate: the sensor rate wanders, RD-4 amendment), resamples nodes onto a common time grid, reports each node's fitted rate as a diagnostic, and exports CSV and the SISMO_web replay format (RD-4).
8. **BLE transport.** GATT service: command write, response notify, preview notify, bulk read; 2M PHY, large MTU. Test with nRF Connect for Mobile or a Python `bleak` script.
9. **Time sync.** Filtered `SYNC_BEACON` over GATT (RD-4, amended 2026-12-29: method D, anchor points; spike TS-8 passed 2026-12-29, §11), only after a central exists (XIAO nRF52840 receiver project). Measure the real GATT delay and decide the node's behaviour when beacons are missed. Slew the clock correction, never step it, so block timestamps never jump (RD-4 amendment). Tune the clocks before recording, not during it (proposal in §11, receiver step R6). Until then, stub the timestamp source behind an interface so it can be swapped.
10. Split by Denis 2026-12-30 (SEC-5, `docs/security.md`):
    - **10a. BLE security (RD-6), with receiver step R8:** LE Secure Connections bonding with an accept list. Pairing happens only in a pairing window (a USB command opens it for 120 s; also the first 5 min after power-up while the node has no bond); after that, only bonded centrals can connect, writes and subscriptions need an encrypted link, and unpairing is a USB command, never BLE. Up to 3 bonds (receiver, bench PC, a spare), one connection at a time. Measure the effect on throughput and reconnect time. Design proposed in `docs/security.md` (node protocol 3).
      **Node side done (2026-12-30, DK, with the PC as central; the receiver's side is R8):** pairing window logic in `src/security/pair_window.c` (host-tested), the SMP hooks, the accept list and the bond commands in `src/transport/ble/ble_security.c`; `PAIR_OPEN`, `BOND_LIST`, `UNPAIR` and `USB_ONLY` in node protocol 3 (`protocol.md` 5.8). Advertising now restarts only after a disconnection (no longer on every recycled connection object: stopping connectable advertising recycles one too, which made a restart loop every ~16 ms). `sismo_dl.py` pairs after connecting, and if the PC holds a bond the node has dropped, it removes its own bond and pairs again, once; new `pair`, `bonds`, `unpair` commands.
      **Measured:** first pairing of the PC in the boot window, 5.0 s for the whole command; the window closed after that bond. A bonded reconnect with the window closed: 2.2–5.6 s for the whole command (5 runs, mostly the Windows scan). `PAIR_OPEN` and `UNPAIR` over BLE answer `USB_ONLY`. A central without SMP (receiver build before R8) connects in the window, but its subscriptions are refused (ATT 0x05); with the window closed it never gets a connection (its link fails with 0x3E). After `UNPAIR` all, the PC is refused until the window opens, then re-pairs in 4.6 s. Download of a 1.2 MB session over the encrypted link: 143 kB/s, all blocks good (131–142 kB/s before encryption). Build: app flash 412,132 B (+34,020), RAM 308,984 B (+1,272); network core unchanged. Host tests: 114 (was 104); PC tool 26 (was 24).
      **Receiver side done (2026-12-30, SISMO_receiver R8 `c2e2bf3`, relay protocol 4; this tool `f5d2660`):** the receiver encrypts first and bonds (up to 8 bonds), backs a refused node off for 60 s, re-pairs after key missing; `receiver --bonds`, `--unpair`. With this node: first pairing 0.52 s to bonded; bonded reconnect after a node reset 1.81–2.12 s from the loss to ready (encryption 181 ms of it); download through the receiver 143 kB/s; preview 0 lost in 60 s; wire check locked 3.87 µs rms (3 min), so sync is unchanged. Two node-side behaviours seen from the receiver, as designed: a closed window refuses even a central the node is still bonded with (after `R_UNPAIR` on the receiver it pairs again only once `pair --open` runs), and the central sees that refusal as error 9 (unspecified), not 6. Windows uses its public address, so there is no resolvable address to resolve (security.md 7, item 7). SISMO_web's `--source ble` pairs the same way (SISMO_web handoff §10).
    - **10b. MCUboot + DFU** over USB and BLE, with signed images. Design approved by Denis (2026-12-31) in `docs/dfu.md` (DFU-1 to DFU-6: secondary slots at the end of the QSPI, overwrite-only with app and network core in one operation, SMP tunnelled in the SISMO protocol, updates only in DFU mode, ECDSA P-256 keys kept outside the repo, downgrades allowed). Four sub-steps, 10b-1 to 10b-4.
      **10b-1 done (2026-12-31, DK):** MCUboot (PSA Crypto ECDSA check, not the deprecated TinyCrypt) and b0n under sysbuild; devicetree partitions (`boards/sismo_partitions_nrf5340dk_cpuapp.dtsi`, `..._cpunet.dtsi`), shared by the app, MCUboot, b0n and `ipc_radio`; the settings partition kept at 0xF8000. Keys from `SISMO_KEY_DIR` (`Kconfig.sysbuild`); `sysbuild.cmake` stops the build if a key is missing or comes from the SDK (both checked). No DFU in the app yet.
      **Measured:** flashed by SWD over the step 10a image: the settings, both bonds and the BLE identity kept; the receiver reconnected bonded and encrypted; the log now 1,748 blocks (was 2,044), all 12 sessions kept (they ended at block 1,031). Test images written to the QSPI slot by SWD: one signed with another key and one with a byte changed were refused ("Image in the secondary slot is not valid!"), the old app kept; a correctly signed v0.1.1 was installed in 15.0 s (check 0.57 s, erasing the whole 928 KB primary 8.9 s, copying 412 KB 5.3 s). A reset 2.3 s into the copy: the next boot found the image still pending, erased and copied again, and booted it (dfu.md 3.1). MCUboot adds 0.53–0.59 s to every boot (it checks the app's hash and signature). `bench_r7.py` all checks passed after the change (lock, scheduled start, first sample 79 µs after `start_at`). Build: MCUboot 44,828 B (64 KB partition), b0n 20,312 B (34,176 B), `ipc_radio` 150,924 B (222 KB), app 412,660 B (928 KB slot), app RAM 308,984 B (unchanged). Host tests 114, unchanged.
      **10b-2 done (2026-12-31, DK, USB):** node protocol 4 (`protocol.md` 5.6): `ENTER_DFU` puts the node in DFU mode (refused with `BUSY` while recording, waiting or downloading; `REC_STATUS` state 4; preview off; left after 10 min without a `DFU_SMP` or by `REBOOT`), and `DFU_SMP` (0x62) carries one MCUmgr SMP request of up to 2,048 bytes and returns its reply (not cached; `BUSY` outside DFU mode). MCUmgr image group behind a custom transport (`src/dfu/dfu_smp.c`, 5 s timeout, a late reply dropped by its tag), progressive erase. The USB receive ring went from 1 KB to 4 KB (a 2 KB chunk overflowed it). `sismo_dl.py dfu FILE [--app-only] [--no-reboot]` (new `tools/sismo_smp.py`: CBOR, SMP, images from `dfu_application.zip` or a `.bin`): uploads, checks the slot hash, marks it, reboots, waits for the node and checks the running hash; resumes at the node's offset after a lost reply or an interrupted upload. Fixed on the way: after a `REBOOT` from DFU mode a DPPI channel was still published by an IPC event from the last boot, and the anchor's RTC mirror failed (-22); `anchor.c` now clears such a leftover before connecting (log WRN). Source of that channel not fully traced.
      **Measured:** upload of the 426 KB app 11.0–11.3 s (37.7–38.2 kB/s); reset to the new app answering 16.5–16.7 s (MCUboot erase and copy included); node clock locked again 20.7 s after the new boot. Signed with another key: uploaded, refused by MCUboot, the tool reports "not installed", old app back after 12.6 s. Downgrade 0.1.1 → 0.1.0 from the zip with `--app-only`: installed. Refusals: `DFU_SMP` outside DFU mode `BUSY`, `ENTER_DFU` while recording `BUSY`, the tool refuses while recording. Host stopped at 100 kB: the node stays in DFU mode on the old app, the next upload resumed (8.5 s) and installed. SWD reset in the middle of an upload: the node is back idle on the old app, a full update then installed. Stack use during an upload: MCUmgr work queue 1,112 of 4,608 B, protocol thread 760 of 3,072 B. Build: app flash 425,744 B (+13,084), RAM 325,640 B (+16,656, of which 3 KB the USB ring and 4.5 KB the SMP stack). Host tests 117 (was 114); PC tool 52 (was 29). Not tested on the board: the 10 min idle exit (host-tested). Harmless log: MCUboot's nRF53 hook logs "Failed to open flash area ID 3: -2" on each image list (no network-core image in slot 3 yet). The bench left test session 41 (`dfu-test`, 4 blocks) on the DK.
      **10b-3 done (2026-12-31, DK, with the receiver `c2e2bf3` plus its 10b-3 change):** the Command characteristic takes requests up to 495 bytes (was 64; `protocol.md` 3.2 and 5.6), so `DFU_SMP` carries SMP packets up to 489 bytes over BLE. The receiver relays node requests up to 495 bytes (its `relay_protocol.md` 2.2; `R_GET_VERSION` reports a 496-byte envelope, relay protocol still 4) and refuses one longer than the link's ATT MTU allows. `sismo_dl.py dfu` works over `--ble` and `--receiver`: the SMP packet size comes from the link (2,048 USB, 489 BLE and the receiver, less with a smaller MTU or an older receiver, which it names); the first chunk carries 408 bytes of image and the later ones 452; after the reset it reconnects over BLE, or waits until the receiver has the node ready again. Fixed on the way: a failed BLE connect raised `SystemExit` inside bleak's loop thread, which ended that thread.
      **Measured (426 KB app, 3 runs through the receiver, 2 over BLE from the PC):** through the receiver upload 62.1–62.3 s (6.8–6.9 kB/s, one chunk per round trip at the 30 ms interval the receiver keeps), reset to back 17.8 s; once 77.9 s, because a connection attempt after the reset failed to establish (0x3E) and the receiver backed off 60 s (R8 policy). Straight over BLE from Windows: upload 147.6–147.7 s (2.9 kB/s), back 19.7 s (44.0 s before the fix above). Through the receiver on the board: a 495-byte request reaches the node, a 496-byte one gets `RELAY_REFUSED`, `ENTER_DFU` to every node `RELAY_REFUSED`, `DFU_SMP` outside DFU mode `BUSY`; no link loss during an upload. Over USB unchanged (11.0 s, 38.8 kB/s). Build: app flash 425,932 B (+188), RAM 329,528 B (+3,888, the BLE receive queue of 8 requests). Host tests 117 (unchanged); PC tool 56 (was 52).
      **Short interval in DFU mode (decided by Denis 2026-12-31, option 1 of two):** while in DFU mode with the last ENTER_DFU or DFU_SMP over BLE, the node asks for 7.5–15 ms, as for a BLE download (dfu_transport in the protocol context; the normal interval comes back when DFU mode ends, and a new connection starts at the normal one). Both centrals gave 15 ms. **Measured:** through the receiver upload 35.3 s (12.1 kB/s, was 62 s), back 17.8 s; over BLE from Windows 78.7 s (5.4 kB/s, was 148 s), back 18.5 s. The receiver does not slow its other links during an update (it does during a download); to look at with 4 nodes. Option 2 (several chunks in flight) not done. Build: app flash 425,948 B (+16).
      **10b-4 done (2026-12-31, DK): the network core updated through the same path.** `dfu_application.zip` already carries `ipc_radio.bin` as MCUmgr image 1 (slot 3 on the QSPI); MCUboot checks it and hands it to b0n (PCD), which writes it. No rollback counter on the network core (`SB_MONOTONIC_COUNTER_ROLLBACK_PROTECTION` off), so going back works too (DFU-6). The app cannot read the network core's version (that PCD command serves MCUboot), and image 1 is not listed as running, so the check is by behaviour: test images with the controller at −8 dBm (`ipc_radio` extra conf, bench only). `sismo_dl.py dfu` now skips an image whose hash is already running (MCUmgr refuses to mark the active image, SMP rc 33): a zip whose app is unchanged sends only the network core.
      **Measured:** over USB, app and network core: upload 14.5–14.9 s (network image 151 KB in 3.9–4.0 s), install 26.2 s from reset to back (MCUboot: app erase 9.2 s, copy 5.0 s, network image 9.7 s through PCD). Through the receiver, the network image alone: upload 17.2 s (8.8 kB/s, on a controller without the SISMO settings, see below), back 12.3 s. RSSI at the receiver −29 dBm before, −37 to −39 dBm on the −8 dBm image, −28 dBm after going back: each install changed the controller. After the update the node reconnected encrypted and bonded (bond and identity kept), anchor reports on, and `bench_r7.py` passed every check (locked 108 s after the clock was set, first sample 261 µs after `start_at`). **Reset during the network-core copy** (SWD system reset 4.7 s into it, not a real power cut): at the next boot the app was done (swap type none), image 1 was still marked test, MCUboot erased and copied it again from the start and booted; the node locked as usual (dfu.md 3.1). Seen on the way: a network image built with `-Dipc_radio_EXTRA_CONF_FILE` alone loses `sysbuild/ipc_radio.conf` (the option replaces it): that controller refused anchor reports (`anchor point reports not enabled (-5)`, so no sync), had 3 ACL buffers and refused data length 251, yet the app ran and the bond held; a test image must list both files. The DPPI channel left from the last boot (10b-2) is the anchor's own IPC RECEIVE 4 event (IPC channel 4 from `ipc_radio.conf`), configured by the previous boot. Not tested: a real power cut (USB pulled) during an install; the network image by SWD flash read-back (reading the network core by debugger can halt it).

## 10. Rules for working on this repo

- Change code only when asked; propose design choices and wait for approval on anything listed as open below.
- Never hard-code pins: devicetree only.
- Measure, don't assume: report real numbers (sample rate, RAM use from the build map, flash throughput, current if measured).
- Keep the spec in sync: at the end of each step, summarize what changed so Denis can update the spec.

## 11. Open questions (do not decide alone)

- Exact block header layout and protocol framing (step 2).
- Clock discipline and missed beacons; decide in step 9 with receiver step R6. The DPPI beacon sync is deferred (RD-4). Proposal (Denis, 2026-12-23): tune each clock like a PLL before recording, so only tiny corrections remain while data is captured and the loop cannot oscillate:
  - **Acquire** (after connecting or losing sync, about 30 s): keep the least-delayed beacons, fit the rate error (ppm) and the offset, correct both at once. A step is allowed here: nothing is recorded.
  - **Lock:** slow, damped loop (PI). Locked once the remaining error stays under about 200 µs over several windows and the rate estimate moves less than about 1 ppm.
  - **Track** (locked, and while recording): the same loop with a slower response (about 1 min) and a capped correction rate (about 20 ppm, at most about 4 µs per 205 ms block).
  - `REC_START_ALL` with a start time is accepted only when the node is locked (`NOT_SYNCED` otherwise). `GET_TIME` `sync_state` becomes 0 none, 1 acquiring, 2 locked.
  - Missed beacons: holdover at the last corrected rate; "locked" is cleared after a timeout.
  - The receiver locks to GPS before the drive and stops correcting from GPS while a recording runs, so two loops never run on top of each other.
  - Optional, decide after measuring drift: in track, the node logs its beacon pairs (local time, receiver time) so the PC tool can refine the timing over the whole drive (small log format addition).
  - All numbers are starting values, to measure in R6.
- **Proposed by SISMO_receiver R6 (2026-12-28), for step 9.** Details in SISMO_receiver
  `docs/timesync.md` (TS-1 to TS-8) and `docs/clocks.md` §3 and §6 (receiver commits `1e71a61` to
  `2fb95a7`). Nothing is changed in this repo yet: `protocol.md` and `log_format.md` change only
  when step 9 builds them.
  - **Amendment of RD-4 (TS-1), decided by Denis 2026-12-29: sync method D instead of B**
    (recorded in `docs/review_2026-12-20.md`). Details in SISMO_receiver `docs/timesync.md` §2 and §9 (TS-8) and
    `docs/clocks.md` §5, §6 and §9.
    - **The idea.** Every connection event starts at an anchor point that both radios see at the
      same instant, and both ends number the events the same way. The SoftDevice Controller
      reports, for each event, its counter and its anchor time on the controller clock (about
      1 µs). So the beacon describes the past: "event N was at receiver time T". The node looks up
      its own anchor time of event N and gets an exact pair. How long the beacon took to arrive
      (queue, next event 0–30 ms, retries, IPC, GATT) no longer matters. B stamps the beacon when
      the receiver queues it, so all of that delay looks like clock error.
    - **Why.**

      | | B: stamp at queue (RD-4) | D: stamp the anchor |
      | --- | --- | --- |
      | Error per beacon | 0–30 ms (interval) + IPC | About 1–2 µs |
      | Between two nodes | About 1 ms (RD-4 estimate, never measured) | About 10–20 µs expected; under 100 µs after 60 s without beacons |
      | Filter on the node | Lower envelope over a long window | Plain line fit; lock in seconds |
      | Download or interval change | Changes the delay statistics | No effect: matched by event number |
      | Phase between wheels at 15 Hz | 1 ms = 5.4° | 20 µs = 0.1°: usable if ever wanted |

      Nordic's NCS v3.4.3 sample `conn_time_sync` (nRF52840 and nRF5340 app core) does this and
      reaches a few µs between a central and its peripherals.
    - **What it needs on the node.** RD-4 rejected radio beacons (option A) because they needed
      network-core firmware of our own; D does not:
      1. the stock `ipc_radio` image with `BT_CTLR_SDC_CONN_ANCHOR_POINT_REPORT` and
         `MPSL_TRIGGER_IPC_TASK_ON_RTC_START`;
      2. on the app core, an RTC started with the net core's RTC0 (as the sample's
         `controller_time_nrf53_app.c`) and a ring of the last few seconds of `(counter,
         anchor_us)`;
      3. the tie between the anchor clock (LFXO) and the sample timer TIMER2 (HFXO): an app RTC
         COMPARE event captures TIMER2 through DPPI, and a line fit over recent pairs (clocks.md
         §6 (a)). This is the new part: the sample has nothing for it.
      `SYNC_BEACON` already carries `event_counter` in the decided 20-byte form. The receiver
      side is small (anchor reports of its links, converted to its UTC clock).
    - **Proposed order:** a spike first (TS-8, about a day) as the first part of step 9, before
      building either method. The receiver logs `(counter, anchor_us)` of its link to the DK once
      a second, and the node logs its own; matched offline, the offset must be a straight line
      (the crystal difference) with µs scatter. If it is, build D. If not (for example the anchor
      event does not cross the node's IPC), build B as designed. Either way, measure the result
      with the wire (TS-6).
    - **Spike result (TS-8, 2026-12-29): passed, D is built.** DK node 1 and the XIAO receiver,
      296 s, 305 events matched by counter (one in 32, 30 ms interval). Receiver anchor minus node
      anchor is a straight line: residual rms 0.64 µs, worst 1.66 µs (the 1 µs resolution of the
      reports). The two crystals are 19.52 ppm apart, steady within ±0.02 ppm in 30 s windows,
      with no measurable curvature over 5 min. The node's RTC0 mirror (cleared over IPC channel 4)
      reads 558 µs to 2.7 ms after each anchor, never before it, so the mirror works. Code:
      `src/timesync/anchor.{h,c}`; log option `SISMO_ANCHOR_SPIKE_LOG`, off by default. Not
      covered, still a risk for step 9: the tie between the mirror (LFXO) and TIMER2 (HFXO).
    - **Tie result (step 9a, 2026-12-29): the LFXO–HFXO tie works, risk closed.** Once a second
      the mirror's RTC0 COMPARE[0] event captures TIMER2 (CAPTURE[2]) through DPPI; a line fit
      over the last 16 pairs (`src/timesync/tie_fit.c`, host-tested) maps anchor times onto the
      sample clock (`anchor_to_local()`). DK, 15 min, 899 pairs, none missed: a 16-pair fit
      predicts the next pair (1 s ahead) to 0.34 µs rms, worst 1.04 µs (8 pairs: 0.39 / 1.21;
      64 pairs: 0.31 / 0.74; the floor is TIMER2's 1 µs step). HFXO runs 14.32 ppm slow against
      LFXO, moving +34 ppb over the 15 min (warming); 20 s after boot it was −13.3 ppm, so a
      node's tie settles within about a minute of power-up. One straight line over the whole run
      is off by 1.58 µs rms, hence the rolling fit.
    - **Pair result (step 9b, 2026-12-30): every beacon becomes a pair.** The node keeps its
      last 256 anchors (`src/timesync/anchor_ring.c`, host-tested; 7.7 s at 30 ms, cleared on
      disconnect), finds the beacon's `event_counter` there and maps that anchor onto the sample
      clock: the pair (node local µs, receiver `central_time_us`). `SYNC_BEACON` is read in the
      20-byte form only; `REC_START`/`REC_START_ALL` take `start_flags` (stored, not yet
      enforced: 9c); `protocol_version` 2. Bench: DK node 1, XIAO receiver (`91a66ac`) locked on
      the PC clock as GPS, about 5 min: 285 beacons, `beacon_seq` 0–284 with no gap, 0 unmatched;
      delivery 30.7–61 ms after the anchor (median 31 ms), which method D makes irrelevant.
      Receiver minus node is a straight line at 32.7 ppm: residual 2.04 µs rms, worst 6.75 µs; a
      16-pair fit predicts the next beacon to 1.54 µs rms, worst 4.5 µs. The extra µs over the
      spike come mostly from the receiver's own loop steering its rate in track (−2.1 to
      −0.3 ppm), the same for every node. Build (normal): app flash 373,460 B, RAM 307,168 B.
    - **Node clock (step 9c, 2026-12-30): acquire, lock, track, holdover built.**
      `src/timesync/sync_clock.c` (host-tested, `tests/sync_clock`, 14 tests) behind
      `timebase.c`; rules in `protocol.md` §5.5. TS-3 values as approved, plus choices made
      while building it: track time constant 60 s (the offset error over 60 s added to the
      fit's rate, capped at 20 ppm); a gap of 60 s restarts the pair fit; the lock also needs
      the clock within 20 µs of the fit; a rate change applies from the time the beacon is
      handled, earlier times keep the previous rate, so no converted time moves. Starts need
      the lock or `allow_unsynced` (`NOT_SYNCED`); `GET_TIME` gives `sync_state` 0 none,
      1 acquiring, 2 locked, the last correction and the time since the last beacon;
      `SYNC_DEGRADED` is block flag bit 3 (log_format.md 3.2).
      **Lock hysteresis (decided by Denis 2026-12-30):** the first bench run flapped (locked,
      unlocked, relocked twice in a minute, each drop then stepping the clock about 5 µs)
      because the rate test (spread under 0.5 ppm over 8 beacons) was re-checked while
      locked, and the receiver was still steering its own rate after locking (31.2 to
      32.5 ppm against the node in a minute; the spread sat at 0.49–0.60). Now the full test
      gains the lock; once locked, the node stays locked while the residual and the clock
      error stay under 20 µs and beacons keep coming.
      Bench (DK node 1, XIAO `91a66ac` on the PC clock as GPS, 7 min, run 2 with hysteresis):
      start with flags 0 before the lock `NOT_SYNCED`, after it OK; locked 94 s after the
      receiver was set (the receiver beacons only once locked itself, about 77 s), then 0
      unlocks and 0 steps in 147 beacons, spread up to 0.72 ppm; error before each correction
      2.6 µs rms, worst 8.0 µs. Session 27 (20 s, downloaded through the receiver): 98 blocks,
      all `TIME_SYNCED`, none `SYNC_DEGRADED`, 0 gaps; in run 1 the first block of session 26
      was at the UTC second the start was sent. Receiver rebooted: still locked 35 s later,
      acquiring at 71 s (limit 60 s). New `epoch` (receiver stepped) and new `boot_id`
      (receiver rebooted), not recording: dropped and locked again on the new clock.
      Not tested on the board: `SYNC_DEGRADED` (5 min without a beacon while recording) and
      a new receiver clock while recording (host tests only). Build (normal): app flash
      377,744 B, RAM 307,688 B. SISMO_web's `REC_START_ALL` has no `allow_unsynced`, so it
      now gets `NOT_SYNCED` from a node that is not locked (always, over the PC's Bluetooth).
    - **Wire measurement (step 9d, TS-6, 2026-12-30): 2.7 µs rms, worst 9.5 µs locked over
      30 min.** The receiver toggles XIAO D0 once a second at an exact RTC1 tick (PPI → GPIOTE)
      and logs its UTC of it; the node captures each edge on Arduino D3 (P1.05) with TIMER2
      CAPTURE[3] (GPIOTE → DPPI, as INT1) and logs its own UTC (`src/timesync/pulse_in.c`).
      Bench only: `pulse.conf` (`CONFIG_SISMO_SYNC_PULSE`) on both sides, wires D0 → D3 and GND;
      scripts `tools/bench/` (`bench_9d.py`, `wire_check.py`). Node UTC minus receiver UTC of
      each edge, 44 min, PC clock as GPS: locked 1,801 edges, mean +0.99 µs, rms 2.73 µs, worst
      9.5 µs; during 5 downloads (40 s) 1.36 µs rms, worst 2.5 µs; acquiring 5.9 µs rms; 5 min
      without beacons (node off the receiver's list) up to 56.5 µs, an upper bound because the
      receiver was still steered by the PC clock (it moved up to about 145 µs from its own
      starting rate in that time); relocked 18 s after reconnecting. No edge lost. About 100
      times under the RD-4 target (about 1 ms between nodes). Details: SISMO_receiver
      `docs/timesync.md` §8. Build (pulse image): app flash 378,608 B.
      **Node holdover drift, both crystals free (same day):** no beacons and no GPS samples
      (`bench_9d.py --free-hold`): 9 µs after 5 min, 23 µs after 10 min, a straight line at
      0.040 ppm (the node's held rate error) with 0.84 µs scatter; the crystals' relative rate
      moved 0.028 ppm in 10 min. So the 56.5 µs above came mostly from the receiver's own
      steering. About 1 µs at the 60 s "locked" timeout and 9 µs at the 5 min `SYNC_DEGRADED`
      limit, about 25 times better than the 1 ppm assumed; the limits stay until a long drift
      run with temperature changes (the car). Still to measure: crystal drift over hours.
    - **Fallback kept:** B stays possible. `SYNC_BEACON` flags bit 7 marks a queue-time (B)
      beacon.
  - **Node clock starting values (TS-3), approved by Denis 2026-12-29:** acquire after 3 beacons
    (fit offset and rate, then step; not recording); lock on a line fit over the last 16 pairs,
    locked when the residuals stay under 20 µs RMS and the rate moves under 0.5 ppm over 8
    beacons; track (and recording) by slew only, capped at 20 ppm; holdover at the last rate,
    "locked" cleared after 60 s without a beacon; `SYNC_DEGRADED` after 5 min without a beacon in
    a synced session. All to measure in step 9 (SISMO_receiver `docs/timesync.md` §5).
  - **Decided by Denis, node changes:**
    - `SYNC_BEACON` grows from 12 to 20 bytes: i64 `central_time_us`, u32 `beacon_seq`, u16
      `event_counter`, u8 `epoch` (incremented at each receiver step: drop the sync and acquire
      again), u8 `flags` (bit 0 time source GPS, bit 1 receiver holding, bit 7 queue-time stamp
      for B), u32 `boot_id` (random, drawn by the receiver at each boot). The 12-byte form is
      ignored; the `protocol` version goes up (timesync.md §6).
    - `REC_START` and `REC_START_ALL` get u8 `start_flags` after `name` (before `start_at_us`):
      bit 0 `allow_unsynced`. Node not locked and bit 0 clear: `NOT_SYNCED`, nothing started;
      the host warns and asks the user, then resends with the bit. A future `start_at_us` needs a
      lock whatever the bit. Today's form is read as bit 0 clear.
    - **A session keeps the time base it started on, to its end; it never locks while
      recording.** Started unsynced: every block `TIME_SYNCED` clear, beacons measured (pairs
      fitted) but never applied, so the node is locked as soon as it stops. Started synced:
      slew only, `TIME_SYNCED` set in every block, also in holdover.
    - New block flag **`SYNC_DEGRADED`** (log_format.md 3.2, bit 3): a synced session past the
      holdover limit (starting value 5 min without a beacon) is still on receiver time, but its
      accuracy is no longer guaranteed. Once set, it stays set to the end of the session.
    - A beacon with another `boot_id` than the clock the node locked to (the receiver rebooted):
      ignored while recording (measured only; the session stays in holdover on the old clock),
      drop the sync and acquire again otherwise.
    - The receiver reads every node's `GET_TIME` every 2 s for `sync_state`, and sends
      `REC_START_ALL` to every node only when all are locked (SISMO_receiver
      `relay_protocol.md` RP-14). No node change, but `GET_TIME` `sync_state` must be right.
  - **PC tool (`tools/sismo_dl.py`), done 2026-12-28:** `R_NODE_STATE` grows to 6 bytes (u8
    `sync_state` added, relay protocol version 2 from R6). `parse_node_state()` now reads both
    forms (`sync_state` None in the 5-byte one) and ignores later bytes; the event line shows the
    sync state, and `receiver` status shows each node's `sync_state` from the `R_GET_STATUS`
    node entry (the byte reserved in protocol 1). Host test `test_receiver_node_state_5_and_6_bytes`.
- **One clock for every node time (decided and corrected 2026-12-25).** `GET_TIME` used to
  read the node's uptime clock (`k_uptime_ticks`, LFXO), while every sample timestamp (flash
  blocks, preview) comes from TIMER2 on the HFXO, started from the uptime at boot. The two drift
  apart: measured 2026-12-25 on SISMO-1 through SISMO_web, `GET_TIME` was 2.0 s ahead of the
  sample times after 38 h of uptime (about 15 ppm, in line with the 14 ppm LFXO↔HFXO figure in
  SISMO_receiver `docs/clocks.md` §1).
  - Decision: `GET_TIME`, session start times and the sync code (`SYNC_BEACON`, step 9) use the
    sample clock, through `timebase_from_local()`, so every node time the central sees is on the
    same base as the data. The LFXO↔HFXO tie of `docs/clocks.md` §6 (a) stays the way BLE anchor
    times reach that base.
  - Corrected: `sampling_local_us()` (`src/sampling/sampling.c`) reads TIMER2 and uses the
    uptime only to pick its 71.6 min wrap (`timebase_extend_us()`, host-tested in
    `tests/timebase`); `prv_now_us()` in `src/protocol/proto_service.c` calls it.
  - Measured after the fix (DK, SISMO_web, 4 readings): `GET_TIME` round trip 31–60 ms; it now
    differs from the preview-based offset by only the preview's own delay, −100 to −125 ms
    (filtering, batching, BLE). So `GET_TIME` (± half its round trip) is the reference for
    putting flash data on UTC; the preview offset is late by that delay.
- ~~`GET_TIME` rate and slew~~ decided by Denis 2027-01-01 (both fields, no version bump) and
  built: `rate_ppb` and `slew_ppb` appended (25 bytes), because `last_correction_us` reads 0 once
  locked (the error is under 1 µs). `protocol.md` section 5.5. Measured on the DK through the
  receiver: rate +34,101 to +34,254 ppb, slew −9 to +10 ppb. App flash 426,188 B (+256 against
  10b-4), RAM 329,536 B (+8). Host tests 120 (was 117), PC tool 57 with `test_sismo_smp.py`.
- Charger chip (affects battery commands and power management). Bench setup uses the Adafruit 4755 (BQ24074) breakout.
- Whether to fit the optional humidity sensor (SHT40) for leak detection.
- Final module (MDBT53-DB-40, BT40F or assembled board): affects the board overlay only.
- Enclosure IP67 and the sealed USB-C connector or cap model.
- ~~BLE security details (RD-6, decide in step 10)~~ decided by Denis 2026-12-30 (`docs/security.md` SEC-2 to SEC-4): the receiver and the bench PC bond (up to 3 bonds); the window opens by USB command or for 5 min after power-up while unbonded; one connection.
