# BLE security: bonding with an accept list (node step 10a, receiver R8)

Status: **approved by Denis** (2026-12-30). Decisions from
RD-6 (`review_2026-12-20.md`) and Denis's answers of 2026-12-30 are marked **SEC-n**. The node
protocol change (protocol 3, section 4) was proposed here first; the receiver's relay protocol 4
(section 5) goes into SISMO_receiver `docs/relay_protocol.md` once approved.

## 1. Decisions

| ID | Decision | Source |
| --- | --- | --- |
| SEC-1 | LE Secure Connections bonding, "Just Works" (no passkey). Links are encrypted, not authenticated (Zephyr security level 2) | RD-6 option B |
| SEC-2 | Who bonds: the receiver and the bench PC. Up to **3 bonds** on a node: the receiver, the PC, and a spare for a replacement receiver. No phone | Denis 2026-12-30 |
| SEC-3 | Pairing window: a USB command opens it for 120 s; it is also open for the first 5 min after power-up while the node has **no bond at all** | Denis 2026-12-30 |
| SEC-4 | One BLE connection at a time, as today | Denis 2026-12-30 |
| SEC-5 | Node step 10 split: **10a** bonding now, with receiver R8; **10b** MCUboot and signed DFU later (images are signed whatever the BLE option, RD-6) | Denis 2026-12-30 |
| SEC-6 | Outside the window only bonded centrals connect; writes and subscriptions need an encrypted link; unpairing is a USB command, never BLE | RD-6 |

## 2. Threat model, what this does and does not stop

| Risk (RD-6) | With 10a |
| --- | --- |
| A stranger takes the node's only connection | Stopped outside the window: the node connects only to the addresses of its bonds (accept list). See the spoofing note below |
| A stranger sends commands | Stopped: Command writes and subscriptions need an encrypted link, so a bond's keys |
| A stranger listens to preview or downloads | Stopped: the link is encrypted (AES-CCM in the radio) |
| Pairing in the window by someone else in range | Not stopped (Just Works has no MITM protection); the window is short and closes after one new bond |
| A foreign firmware image | Step 10b: signed images |

**Spoofing note:** the accept list checks the central's address, which is visible on air. A
device that copies the receiver's address can still connect and hold the link (denial of
service), but without the bond's keys it cannot encrypt, so it cannot write a command or
subscribe. Outside the window the node also refuses any pairing, so it cannot replace the bond.

## 3. Node (step 10a)

- **Stack:** `CONFIG_BT_SMP`, `CONFIG_BT_SMP_SC_PAIR_ONLY` (LE Secure Connections only, Just
  Works allowed; not `SC_ONLY`, which demands authentication), `CONFIG_BT_BONDABLE`,
  `CONFIG_BT_MAX_PAIRED=3`, bonds in settings (NVS, already used for the identity and config).
  `CONFIG_BT_SMP_ALLOW_UNAUTH_OVERWRITE` so a central that lost its keys can pair again, which
  the window rule below allows only while the window is open. `CONFIG_BT_SMP_APP_PAIRING_ACCEPT`
  for the `pairing_accept` callback that enforces the window.
- **GATT permissions:** Command `BT_GATT_PERM_WRITE_ENCRYPT`; the three CCCs (Response,
  Preview, Bulk) `READ | WRITE_ENCRYPT`. A write before encryption gets "insufficient
  encryption"; the central then encrypts (the receiver does it first, section 5; Windows pairs on
  that error, or with bleak's `pair()`).
- **Pairing window** (`src/transport/ble/pair_window.c`, host-tested logic):
  - Opens for 120 s on `PAIR_OPEN` (USB only), or for 5 min after boot when the node has no
    bond. `PAIR_OPEN` with 0 closes it.
  - Closes after one new bond (re-pairing a bonded central does not count), when it times out,
    or on `PAIR_OPEN` 0.
  - Inside: the node advertises open to all; any central may pair (bond table not full).
  - Outside: pairing requests are refused (`pairing_accept` answers "pairing not allowed"), and
    the node advertises with the accept-list filter for connections
    (`BT_LE_ADV_OPT_FILTER_CONN`, the filter accept list filled from the bonds). Scan requests
    are not filtered, so `R_SCAN` and the receiver's scan still see the node.
  - With no bond and the window closed, nobody can connect over BLE: USB `PAIR_OPEN` is the way
    back.
  - Bond table full (3) in the window: the pairing is refused and the node log says so; free one
    with `UNPAIR` first. No bond is ever dropped on its own.
- **Address:** the node keeps its static random address (no BLE privacy), so the receiver's
  name and UUID scan works as today. A central's resolvable private address (Windows may use
  one) is resolved by the controller's resolving list, filled from the bonds' IRKs: to check on
  the bench with the PC (section 7).
- **Advertising** restarts when the window opens or closes, or a bond is added or removed, since
  the filter accept list can change only while advertising is stopped.
- Nothing changes on USB: every command still works there without pairing.

## 4. Node protocol 3

`GET_VERSION` `protocol_version` 3. Frames and every existing command are unchanged.

New status code:

| Code | Name | Meaning |
| --- | --- | --- |
| 0x10 | `USB_ONLY` | The command is accepted on USB only (pairing and unpairing, SEC-6) |

New commands (group Security, 0x70):

**`PAIR_OPEN` (0x70)**, USB only: u16 `window_s` (0 closes; 1 to 600, the PC tool sends 120).
Response: u16 `window_s_left`. Over BLE: `USB_ONLY`.

**`BOND_LIST` (0x71)**, any transport (read only). Response: u8 `count`, u8 `max_bonds` (3),
u16 `window_s_left` (0 closed), u8 `link_security` (of the BLE link now: 0 none or not
connected, 1 encrypted, 2 encrypted and bonded), then `count` × (u8[6] `bt_addr`, u8
`bt_addr_type`), the bonds' identity addresses.

**`UNPAIR` (0x72)**, USB only: u8[6] `bt_addr`, u8 `bt_addr_type`; type 0xFF means every bond.
The bond is deleted, a connected central with that bond is disconnected, and advertising
restarts with the new accept list. Response: u8 `bonds_left`. Unknown address: `NOT_FOUND`.
Over BLE: `USB_ONLY`.

`USB_ONLY` and the three commands are retry-safe like every changing command (section 2 of
protocol.md: `PAIR_OPEN` and `UNPAIR` keep their last `(id, seq)`).

PC tool (`tools/sismo_dl.py`, USB): `pair --open [S]`, `pair --close`, `bonds`, `unpair ADDR` /
`unpair --all`. Over `--ble`: the PC pairs on first connect (bleak `pair()`); SISMO_web's
`--source ble` connector needs the same (a SISMO_web change, after this step).

## 5. Receiver (R8) and relay protocol 4

- **Stack:** `CONFIG_BT_SMP`, `CONFIG_BT_SMP_SC_PAIR_ONLY`, `CONFIG_BT_BONDABLE`,
  `CONFIG_BT_MAX_PAIRED=8` (4 nodes, replacements, room to spare), bonds in the settings area
  the node list already uses (kept across UF2 updates). The receiver's own address is its static
  random address, the same at every boot.
- **Link set-up:** encryption comes first. Right after the connection the receiver asks for
  security level 2 (`bt_conn_set_security`): a bonded node encrypts with the stored key; a new
  one pairs. Only then MTU, PHY, data length, discovery and subscriptions, as today.
- **Which nodes it pairs with:** listed nodes only, or any SISMO node while the list is empty
  (as for connecting, RP-4). With a bond, the bond replaces the name check (relay protocol
  section 6): the receiver pairs once, then trusts the keys.
- **Failures** (each shown to the host, section below):
  - Pairing refused (the node's window is closed and it has no bond with the receiver): the
    receiver disconnects and does not try that node again for 60 s.
  - Connection never established (the node filters the receiver out: it has no bond with it):
    same 60 s back-off.
  - Key missing (the node was unpaired over USB, the receiver still has its old bond): the
    receiver deletes its own bond for that node and pairs again once; that works only if the
    node's window is open, else the 60 s back-off.
  - Receiver bond table full (8): pairing refused, `R_UNPAIR` frees one.
- **Relay protocol 4** (fields appended, so a host checks `relay_protocol_version`):
  - `R_NODE_STATE` gains u8 `security` (0 none, 1 encrypted, 2 encrypted and bonded) and u8
    `pair_error` (0 none, else the Zephyr `bt_security_err` value; 0xFE no connection, 60 s
    back-off).
  - `R_GET_STATUS` node entries gain u8 `security`; after the last start-all comes u8
    `refused_count` and that many entries of 9 bytes (u8 `node_id`, u8[6] `bt_addr`, u8
    `bt_addr_type`, u8 `pair_error`): the nodes in their 60 s back-off.
  - New `R_GET_BONDS` (0x87): u8 `count`, u8 `max` (8), then `count` × (u8[6] `bt_addr`, u8
    `bt_addr_type`, u8 `node_id` last seen, 0 unknown).
  - New `R_UNPAIR` (0x88): u8[6] `bt_addr`, u8 `bt_addr_type` (0xFF: every bond). Deletes the
    receiver's bond and disconnects that node. The receiver's own bonds, so on its USB port.
  - PC tool: `--receiver receiver --bonds`, `--unpair ADDR|--all`; `R_NODE_STATE` and the status
    print the security state.
- **To replace a receiver:** on each node, `unpair` the old one over USB (or let the spare bond
  take the new one), then `pair --open`; the new receiver pairs at its next connection.
  **To replace a node:** `R_UNPAIR` its old address on the receiver (optional, frees a bond),
  list the new node's ID, power it up (no bond: the window is open 5 min).

## 6. What it costs

- Encryption adds a 4-byte MIC to each data packet on air (251-byte data length: under 2%);
  AES-CCM runs in the radio, so no CPU cost. Download expected within a few % of today's
  132–135 kB/s; preview unchanged. Sync method D uses the connection anchors, which encryption
  does not move.
- Reconnect: one encryption start (a few connection events, tens of ms) on top of R5's 1.4 s
  to ready. First pairing: an ECDH key exchange, a few hundred ms, once.
- Build: SMP, ECC (PSA/Oberon on the node and the receiver) and bond storage, some tens of kB
  of flash and a few kB of RAM on each; measured, not assumed.

## 7. Measurements to report (bench, DK node and XIAO)

1. First pairing in the boot window: time from connection to ready, bonds on both sides.
2. Reconnect after a node reset and after a receiver reboot, bonded: time to ready, against
   R5's 1.43–1.47 s.
3. Refusals: a fresh receiver (bonds removed) outside the window gets no connection and backs
   off; after `pair --open` it pairs. `unpair` on the node, then the receiver sees key missing
   and pairs again in a window. A write over BLE before encryption is refused.
4. Download of the 1.2 MB session through the receiver: kB/s, against 132–135 kB/s.
5. Preview 60 s: loss, against 0.
6. A short wire check (TS-6 set-up) that sync is unchanged (2.7 µs rms locked).
7. The PC over BLE (`sismo_dl.py --ble`): pairs in a window, reconnects bonded; whether Windows
   uses a resolvable address and the node resolves it.
8. Build: flash and RAM of both, against today (receiver 256,540 / 95,348 B; node app
   378,112 / 307,712 B).

## 8. Order of work

1. Node 10a: stack, permissions, window, accept list, protocol 3 commands, host tests for the
   window logic; `sismo_dl.py` pair commands; protocol.md and handoff updates.
2. Receiver R8: security first in the link set-up, failure handling, relay protocol 4, host
   tests (bond bookkeeping, back-off); PC tool receiver options; relay_protocol.md.
3. Bench: section 7, both boards; report; then SISMO_web's `--source ble` pairing and the
   relay protocol 4 fields in its handoff.
