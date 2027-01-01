# Firmware update (node step 10b): MCUboot and signed DFU

**Status: approved by Denis (2026-12-31), DFU-1 to DFU-6 as proposed.
10b-1 to 10b-4 done (2026-12-31, measurements in `handoff.md` step 10b): step 10b done.**

Requirement (handoff section 3): "MCUboot, DFU over BLE and USB (Zephyr
MCUmgr)". RD-6: images are signed whatever the BLE option, so a foreign image
is refused even over a bonded link. SEC-5: step 10 split, 10a bonding done,
10b is this document. Reference configuration: the NCS v3.4.3 sample
`nrf/samples/dfu/smp_svr`, file suffix `nrf5340_bt` (nRF5340 DK, secondary
slots on the MX25R64, network-core update). NCS v3.4.3 uses devicetree
partitions; Partition Manager is deprecated and stays off.

Sizes today (node `786576a`, measured from the build):

| Image | Size | Runs from |
| --- | --- | --- |
| App core (`SISMO_node`) | 412,132 B | flash0 at 0x10000 (`slot0_partition`, the board default; nothing at 0 yet) |
| Network core (`ipc_radio`) | 150,204 B | flash1 |

## 1. Decisions to take (proposals)

| # | Question | Proposed | Alternative |
| --- | --- | --- | --- |
| DFU-1 | Where the update slots go | **Secondary slots on the QSPI flash, at its end**; the log keeps the start | Secondary on the internal flash: two slots of about 460 KB, the app (412 KB) leaves 45 KB of margin, and no room for a network-core slot |
| DFU-2 | MCUboot mode | **Overwrite-only, app and network core in one operation** (Nordic's reference for nRF5340 with an external secondary) | Swap with revert (test, then confirm): the app goes back on its own if the new one does not confirm, but with a network-core update in the same operation a revert leaves the old app on the new network core (the NCS option's own warning: "can result in a bricked device upon firmware reverts") |
| DFU-3 | How SMP reaches the node | **SMP tunnelled in the SISMO protocol** (new `DFU_SMP` request), on the existing USB port and GATT service | The standard SMP GATT service plus a second CDC-ACM port for SMP: standard tools (`mcumgr`, `smpmgr`, the nRF Device Manager app) work, but the receiver cannot relay it, and USB gets a second port |
| DFU-4 | When an update is allowed | **Only in DFU mode** (`ENTER_DFU`), refused while recording or waiting to start | SMP accepted at any time |
| DFU-5 | Signing key | **ECDSA P-256, generated on Denis's PC, kept outside the repo; the build fails without it** | The NCS default key: public, so anyone could sign an image the node accepts |
| DFU-6 | Downgrades | **Allowed** (bench); the PC tool warns | MCUboot downgrade prevention (overwrite-only supports it): safer in the field, but going back means a new version number |

The sections below explain each one.

## 2. Flash layout (DFU-1)

Internal flash (app core, 1 MB, 4 KB pages):

| Partition | Address | Size | Note |
| --- | --- | --- | --- |
| `boot_partition` (MCUboot) | 0x00000 | 64 KB | Reference sample size; MCUboot measured 44,828 B (10b-1) |
| `slot0_partition` (app, primary) | 0x10000 | 928 KB (0xE8000) | Same start as today |
| `storage_partition` (settings, NVS) | 0xF8000 | 32 KB | **Unchanged**, so the bonds, the node ID and the rate survive the first MCUboot flash (to check, not assumed) |

The reference sample moves the storage to 0xF0000 with 64 KB; keeping it in
place costs nothing and keeps the settings.

Network core flash (256 KB): b0n (the network-core bootloader, 0x8580),
its provisioning data (0x280), then the network image `s0` (222 KB) as in the
reference. `ipc_radio` (150 KB) fits with 72 KB of margin.

QSPI MX25R64 (8 MB, DK):

| Partition | Offset | Size | Note |
| --- | --- | --- | --- |
| `sismo_log` | 0x000000 | 7,008 KB | Was 8 MB. Still starts on a 64 KB boundary (RD-2) |
| `slot1_partition` (app, secondary) | 0x6D8000 | 928 KB | Same size as `slot0` |
| `slot3_partition` (network core, secondary) | 0x7C0000 | 256 KB | As the reference |

Log capacity on the DK: 2,044 log blocks to 1,748 (7.2 min to 6.2 min at
3200 Hz). On the W25Q512JV (64 MB): 16,380 to 16,084 log blocks (57.7 to
56.6 min). The log shrinks from its end, so block numbers do not move, but
sessions in the last 1.15 MB are lost: an erase-all first on the DK.
`log_format.md` section 2 gets the new numbers.

## 3. MCUboot mode (DFU-2)

Overwrite-only with `SB_CONFIG_MCUBOOT_NRF53_MULTI_IMAGE_UPDATE`: MCUboot
checks the signature of each new image in the secondary slots, then copies
the app into `slot0` and hands the network image to the network core (PCD,
through shared RAM; b0n checks it again and writes it). An image that fails
its signature check is never installed; the old one keeps running.

What overwrite-only does not protect against: a correctly signed image that
crashes at boot or breaks USB and BLE. No automatic revert. The way back is
SWD (the DK's debugger; **the final board must keep SWD pads**). To keep this
rare: every image runs on the DK bench before it goes to a node, and the PC
tool refuses an image built for another board.

### 3.1 A power cut during an update

The node does not have to detect a corrupted slot: MCUboot checks every
image before it installs it, and an install starts only after a complete
upload. From MCUboot's overwrite-only code in NCS v3.4.3
(`bootloader/mcuboot/boot/bootutil/src/loader.c`):

- **During the upload** (the new image written to the secondary slot on the
  QSPI): the running app in `slot0` is not touched. The slot is marked for
  install (its trailer) only by a separate SMP "image test" request after
  the last chunk. Cut before that: half an image, not marked; MCUboot boots
  the old app as before, and the PC tool uploads again.
- **During the install** (MCUboot erasing `slot0` and copying the new image
  into it): `slot0` is incomplete, but MCUboot erases the secondary's header
  and trailer only after the whole copy (`boot_copy_image`). At the next
  boot the new image is still complete and marked; MCUboot checks it again
  and restarts the copy from the beginning. The secondary is only read
  during the copy, so this can repeat.
- **The check:** each image carries a SHA-256 of its header and content and
  an ECDSA P-256 signature over it (TLVs). MCUboot checks both before an
  install; a partial, damaged or foreign image fails and is never installed.
  With `BOOT_VALIDATE_SLOT0` (on by default) it also checks `slot0` at every
  boot, so a damaged app is never started.
- **Not covered:** both images bad at once (for example an install cut and
  the QSPI failing): MCUboot stays in the bootloader, recovery by SWD.
- **Network core:** the image goes to it through shared RAM (PCD), and b0n
  checks it before starting it. MCUboot erases the secondary's header and
  trailer only after that hand-over, so the same restart is expected.
  **Tested in 10b-4** (an SWD system reset 4.7 s into the network-core copy):
  the next boot found the app done and image 1 still marked, erased the
  network core's slot and copied it again from the start, then booted.

If Denis prefers the revert: swap-using-offset for the app alone, the
network core updated on its own, rarely (only when NCS or `ipc_radio.conf`
changes). To be designed then; not proposed now.

## 4. Transport (DFU-3)

MCUmgr runs on the node with the image and OS groups (upload, image list,
test, reset). Its packets reach it inside the SISMO protocol:

- **`DFU_SMP` (0x62)**, new: the request payload is one SMP packet; the
  response payload is the SMP reply, status `OK`. MCUmgr gets them through a
  custom SMP transport (Zephyr `smp_transport` with its own output function).
- Over **USB**: requests up to 2,048 bytes (the node's request buffer goes
  from 256 bytes to 2 KB), so an upload chunk of about 2,000 bytes.
- Over **BLE**: the Command characteristic takes up to 495 bytes (was 64),
  the same limit as the other direction. Chunks of about 440 bytes.
- **Through the receiver**: the relay passes node frames as they are; only
  its request limit (`RELAY_REQ_MAX` 64) goes to 495 (done with 10b-3).

Why the tunnel: one port, one GATT service, one security policy (the
encrypted link and the bonds of 10a apply as they are), and the receiver and
SISMO_web can update a node with no extra path. The cost: the PC tool speaks
SMP itself (a small CBOR subset: image upload, image state, reset), and the
standard tools and the phone app do not work (no phone bonds, SEC-2).

Rate estimates: over BLE one chunk per round trip, about
30–60 ms at a 15–30 ms interval, so 7–15 kB/s and 40–80 s for app plus
network image; over USB a few seconds. **Measured (10b-3, 426 KB app):** USB
38.8 kB/s (11 s); through the receiver 6.9 kB/s (62 s, 30 ms interval); over
BLE from Windows 2.9 kB/s (148 s). With the short interval in DFU mode
(7.5–15 ms asked, 15 ms given): through the receiver 12.1 kB/s (35 s), over
BLE from Windows 5.4 kB/s (79 s).

## 5. DFU mode and the protocol (DFU-4), node protocol 4

- **`ENTER_DFU` (0x61)**, existing ID, now defined: refused with `BUSY`
  while recording or waiting to start. Otherwise `OK`, and the node is in DFU
  mode: preview stopped, `REC_START` and `REC_START_ALL` refused (`BUSY`),
  `DFU_SMP` accepted. It leaves DFU mode on reset, or after 10 min with no
  `DFU_SMP`. Allowed over USB and over BLE (the link is already encrypted and
  bonded; the image is signed).
- **`DFU_SMP` (0x62)** outside DFU mode: refused (`BUSY`, or a new status if
  Denis prefers).
- `GET_STATUS` (or `REC_STATUS`) tells DFU mode; field to place in the
  protocol text.
- `GET_VERSION` already reports major, minor, patch and `extra` from
  `VERSION`; MCUboot's image version is made from the same file, so the PC
  tool checks the version after the update.
- Protocol version 4 (was 3). The receiver's `proto_defs.h` copy follows.

## 6. Keys (DFU-5)

- MCUboot: ECDSA P-256, generated with `imgtool keygen`. b0n (network core):
  its own P-256 key, as NCS asks.
- The private keys live outside the repo, e.g. `%USERPROFILE%\.sismo\keys\`.
  The build gets their path from a gitignored file (`sysbuild/keys.conf`,
  setting `SB_CONFIG_BOOT_SIGNATURE_KEY_FILE` and the b0n key), and a check
  in the build fails if the path is the NCS default key, so no image is
  ever signed with a public key.
- Denis keeps a backup of the keys in a second place. A lost key means every
  node is re-flashed by SWD.
- Only the public keys end up in the nodes (inside MCUboot and b0n).

## 7. PC tool

`sismo_dl.py dfu BUILD_DIR/dfu_application.zip` (made by sysbuild: app and
network images, with a manifest naming the board), over `--port`, `--ble` or
`--receiver`: check the board, `ENTER_DFU`, upload the app to image 0 and
the network image to image 1, mark them for install, reset, wait for the
node, `GET_VERSION`, print the version and the times. Host tests for the SMP
encoding.

## 8. Sub-steps (stop and report after each)

1. **10b-1 MCUboot and the layout.** MCUboot, b0n, the partitions above,
   signed images with Denis's keys, flashed by SWD; nothing else changes.
   Check: the node runs as before (USB, BLE, bonds kept, sync locks), an
   unsigned or wrongly signed image put in the secondary slot by SWD is
   refused. Measure: MCUboot and b0n sizes, flash and RAM, boot time added.
2. **10b-2 DFU over USB.** `ENTER_DFU`, `DFU_SMP`, MCUmgr, the PC tool.
   Measure: upload rate and time, install time, refusals (recording,
   outside DFU mode, foreign image).
3. **10b-3 DFU over BLE and through the receiver.** Command up to 495 bytes;
   receiver relay limit raised (receiver step). Measure the rates.
4. **10b-4 Network core update** through the same path, with a changed
   `ipc_radio` image. Check: BLE, bonds and the sync after it.

## 9. Tests on the bench

- Settings and bonds kept across the first MCUboot flash and across an
  update.
- A power cut during the upload: the node keeps running the old image, the
  upload starts again.
- A power cut during the install (MCUboot copying): what happens, measured.
- Sync locks again after an update; a recording after it is normal.

## 10. Open after this step

- Downgrade prevention in the field (DFU-6).
- DFU from SISMO_web (the backend sends the image through the receiver).
- The revert option (section 3) if a field update ever goes wrong.
