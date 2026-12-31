# SISMO node

Firmware for the SISMO wireless vibration sensor node: nRF5340 + ADXL313,
full-rate logging to flash, live spectrum preview over BLE. Project brief and
plan: [docs/handoff.md](docs/handoff.md).

## SDK version (pinned)

| Item | Version |
| --- | --- |
| nRF Connect SDK | **v3.4.3** (Zephyr `ncs-v3.4.3`) |
| Toolchain bundle | NCS v3.4.3 toolchain (Windows id `5f5ef0cea0`, Linux id `197d1ad490`) |
| Installer | `nrfutil sdk-manager` (the one bundled with nRF Connect for VS Code) |

Install locations used so far:

- Windows: `C:\ncs` (SDK in `C:\ncs\v3.4.3`). This is what the nRF Connect for
  VS Code extension uses; it lists v3.4.3 under Manage SDKs / Manage toolchains.
- WSL Ubuntu-24.04: `~/ncs` (SDK in `~/ncs/v3.4.3`), for host tests only.

Upgrading the SDK is a deliberate change: update this table and re-run both
builds below.

## Build for the nRF5340 DK (Windows)

From VS Code: nRF Connect > Add build configuration, board target
`nrf5340dk/nrf5340/cpuapp`, sysbuild enabled.

From a shell (nRF Connect toolchain environment):

```powershell
$env:ZEPHYR_BASE = "C:\ncs\v3.4.3\zephyr"
nrfutil sdk-manager toolchain launch --ncs-version v3.4.3 --chdir C:\ncs\v3.4.3 -- `
    west build --sysbuild -p always -b nrf5340dk/nrf5340/cpuapp -d C:\git\SISMO_node\build C:\git\SISMO_node
```

The images are signed (step 10b, `docs/dfu.md`): set the environment variable
`SISMO_KEY_DIR` to the folder holding `sismo_mcuboot_p256.pem` and
`sismo_b0n_p256.pem` (on the bench PC `C:/Users/denis/.sismo/keys`, never in
the repo). Without them, or with a key from the SDK, the build stops. VS Code
must be restarted after setting the variable.

Sysbuild builds four images: MCUboot (`build/mcuboot`) and the application
(`build/SISMO_node`) on the app core, b0n (`build/b0n`, the network core's
bootloader) and `ipc_radio` (`build/ipc_radio`, BLE controller over IPC) on
the network core. `west flash -d build` programs all four by SWD; the
settings partition is not erased. `build/dfu_application.zip` holds the
signed app and network images for an update.

Logs come out on the DK's J-Link virtual COM port (uart0, 115200 8N1).

## Host tests (WSL, native_sim)

Zephyr's `native_sim` only builds on Linux, so tests run in WSL. They use
`native_sim/native/64`, which needs no 32-bit host libraries (plain
`native_sim` would need `gcc-multilib`).

```bash
export ZEPHYR_BASE=~/ncs/v3.4.3/zephyr
cd ~/ncs/v3.4.3
nrfutil sdk-manager toolchain launch --ncs-version v3.4.3 --install-dir ~/ncs -- \
    west twister -T /mnt/c/git/SISMO_node/tests -p native_sim/native/64 \
    -O ~/sismo-twister-out --inline-logs
```

## PC tool (USB or BLE)

`tools/sismo_dl.py` sends commands and downloads sessions over the node's
USB serial port (protocol in [docs/protocol.md](docs/protocol.md)). On the
DK, plug the **nRF5340 USB** connector into the PC; the tool finds the node
by its USB IDs (or give `--port COMx`). It runs with
[uv](https://docs.astral.sh/uv/), which installs Python, pyserial and numpy
on first use:

```powershell
uv run tools/sismo_dl.py info                    # firmware, state, config, temperature
uv run tools/sismo_dl.py selftest
uv run tools/sismo_dl.py config --rate 1600 --range 4 --node 1 --wheel FL
uv run tools/sismo_dl.py start --duration 60 --name test
uv run tools/sismo_dl.py list
uv run tools/sismo_dl.py download 6 --out downloads [--resample 3200]
uv run tools/sismo_dl.py export downloads/session_6.bin   # again, offline
```

`download` checks every block's CRC (re-reads bad ones), and writes:

- `session_N.bin`: the raw log blocks, as on the node's flash.
- `session_N.csv`: `t_s,x_mg,y_mg,z_mg`. Each sample is timed by
  interpolation between block timestamps (RD-4 amendment). With
  `--resample HZ` the CSV is on a uniform grid instead, to line up several
  nodes; going to a lower rate low-passes first, and grid points inside a
  missing block are `nan`.
- `session_N.jsonl`: the SISMO_web replay format (one `accel` message per
  block; `--sensor`, `--epoch` when the node was not synced).

It also prints the timing diagnostics: one fitted rate, how far that single
rate would be off, the block-to-block jitter and the rate per quarter.

Tool tests (no node needed):

```powershell
uv run --with pytest --with numpy --with pyserial pytest tools -q
```

Over BLE (step 8), add `--ble`: the tool finds the first node advertising
the SISMO service (or `--ble-name SISMO-1`). Every command and `download`
work the same way; the live preview is BLE only:

```powershell
uv run tools/sismo_dl.py --ble info
uv run tools/sismo_dl.py --ble download 6
uv run tools/sismo_dl.py --ble preview --mode fft --seconds 20     # peak per axis
uv run tools/sismo_dl.py --ble preview --mode raw --raw-rate 200 --out pv.jsonl
```

`preview --mode ...` also saves the mode on the node. A phone should work
too (not tried yet):
nRF Connect for Mobile shows the service (UUIDs in
[docs/protocol.md](docs/protocol.md) 3.2); write a request frame to Command
and enable notifications on Response.

USB class check on the DK (whole-flash read, abort, port closed
mid-download, command bursts, zero-length packets). Run it after any change
in `src/transport/usb/` and after an SDK upgrade, when the copied CDC ACM
class (`sismo_cdc_acm.c`) must also be compared with Zephyr's:

```powershell
uv run tools/usb_class_check.py --shell COM5
```

## Layout

```
CMakeLists.txt  prj.conf  sysbuild.conf  Kconfig  VERSION
sysbuild/       network-core (ipc_radio) Kconfig additions for BLE
boards/         devicetree overlays (all pins live here)
lib/adxl313/    existing ADXL313 driver (Zephyr transport added in step 5)
src/            application sources
tests/          ztest suites (native_sim)
tools/          PC tool (sismo_dl.py) and its tests
dts/bindings/   devicetree binding for the SISMO CDC ACM class
docs/           handoff, design docs, datasheets
```
