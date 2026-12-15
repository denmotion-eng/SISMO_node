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

Sysbuild builds two images: the application (`build/SISMO_node`, app core)
and `ipc_radio` (`build/ipc_radio`, network core, BLE controller over IPC).
`west flash -d build` programs both.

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

## Layout

```
CMakeLists.txt  prj.conf  sysbuild.conf  Kconfig  VERSION
boards/         devicetree overlays (all pins live here)
lib/adxl313/    existing ADXL313 driver (Zephyr transport added in step 5)
src/            application sources
tests/          ztest suites (native_sim)
docs/           handoff, design docs, datasheets
```
