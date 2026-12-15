# SISMO node

Firmware for the SISMO wireless vibration sensor node (nRF5340, Zephyr / nRF Connect SDK).

Project brief (context, hardware, requirements, log format, commands, plan): @docs/handoff.md

- Board target: `nrf5340dk/nrf5340/cpuapp`, built with sysbuild.
- Host tests: Zephyr ztest on `native_sim`.
- `lib/adxl313/` holds the existing ADXL313 driver copied from `C:\git\vitis_wsp_2025\hello_world\src\adxl313`: port only its transport layer.
- Coding standard: BARR-C style plus a MISRA-inspired subset.
- Change code only when asked; follow the plan in docs/handoff.md one step at a time and report after each.
