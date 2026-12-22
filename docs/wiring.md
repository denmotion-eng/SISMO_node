# Wiring — nRF5340 DK bench setup

Status: tested on the DK (step 5): ADXL313 on 2026-12-21, TMP1075 on
2026-12-22.

Everything connects to the DK's Arduino header. The devicetree overlay
`boards/nrf5340dk_nrf5340_cpuapp.overlay` describes the same wiring; the
firmware only uses its node names (`accel0`, `temp0`), never pin numbers.

## Before wiring: check VDD

With the nRF power source switch **SW9 in its default "VDD" position**, the
DK's VDD should be **3.0 V**. Nordic's DK guide implies this but does not
state it for this switch position, so measure VDD to GND with a multimeter
first.

Measured on 2026-12-21: **3.0 V** on P1 (SW9 in "VDD").

| Part | Allowed supply | At 3.0 V |
| --- | --- | --- |
| ADXL313, VS | 2.0–3.6 V | OK |
| ADXL313, VDDIO | 1.7 V – VS | OK |
| TMP1075 | 1.7–5.5 V | OK |

## ADXL313: EVAL-ADXL313-Z connector P1 → DK

4-wire SPI, mode 3 (CPOL = 1, CPHA = 1), 4 MHz (datasheet maximum 5 MHz).

| P1 pin | Signal | DK header label | nRF5340 pin | Devicetree |
| --- | --- | --- | --- | --- |
| 1 | VS (supply) | VDD | — | — |
| 2 | VDDIO (I/O supply) | VDD | — | — |
| 3 | Not connected | — | — | — |
| 4 | Not connected | — | — | — |
| 5 | SDO (sensor → nRF) | D12 (MISO) | P1.14 | `arduino_spi` (SPIM4) |
| 6 | SDI (nRF → sensor) | D11 (MOSI) | P1.13 | `arduino_spi` |
| 7 | SCLK | D13 (SCK) | P1.15 | `arduino_spi` |
| 8 | CS (active low) | D10 | P1.12 | `arduino_spi` `cs-gpios` |
| 9 | GND | GND | — | — |
| 10 | INT1 (active high) | D2 | P1.04 | `adxl313` `int1-gpios` |

- P1 pin numbers come from the EVAL-ADXL313-Z schematic
  (`docs/datasheets/eval-adxl313z-schematic.pdf`). INT2 is not on P1.
- The P1 pitch is still to be confirmed (open question in the spec).
- Keep the SPI wires short (about 10–15 cm) and run a GND wire with them.
- D2 is free on the DK: the buttons are on P0.23, P0.24, P0.08 and P0.09,
  the LEDs on P0.28–P0.31.

## TMP1075 breakout → DK

I2C at 100 kHz, address 0x48.

| TMP1075 pin | DK header label | nRF5340 pin | Devicetree |
| --- | --- | --- | --- |
| VCC | VDD | — | — |
| GND | GND | — | — |
| SDA | SDA (D14) | P1.02 | `arduino_i2c` (TWIM1) |
| SCL | SCL (D15) | P1.03 | `arduino_i2c` |
| A0, A1, A2 | GND | — | address 0x48 |
| ALERT | Not connected | — | — |

- 4.7 kΩ pull-ups from SDA and from SCL to VDD, if the breakout does not
  already have them.
- 0.1 µF capacitor next to the TMP1075's VCC pin.
- The sensor stays in shutdown; each reading triggers one conversion
  (`shutdown-mode` in the overlay).
- Tested 2026-12-22 with 4.7 kΩ pull-ups on SDA and SCL (the firmware does
  not enable the nRF internal pull-ups): 22.4 °C against 22.2 °C on a room
  thermometer. One reading takes about 29 ms.

## Already on the DK

| Function | Part | nRF5340 pins | Devicetree |
| --- | --- | --- | --- |
| Log flash (step 6) | MX25R64, 8 MB, on QSPI | P0.13–P0.18 | `mx25r64` |
| Console and logs | J-Link virtual COM port | P0.19–P0.22 | `uart0` |

- Console port: the J-Link shows two COM ports. The app core log is on the
  one with USB interface **MI_02** (`USB\VID_1366&PID_1061&MI_02...`),
  **COM5** on Denis's PC, at 115200 baud. The MI_00 port (COM6) stays silent.

## Sources

- DK pin mapping: NCS v3.4.3,
  `zephyr/boards/nordic/nrf5340dk/` (`nrf5340dk_common.dtsi`,
  `nrf5340_cpuapp_common.dtsi`, `nrf5340_cpuapp_common-pinctrl.dtsi`).
- DK power: [nRF5340 DK, VDD power sources](https://docs.nordicsemi.com/r/bundle/ug_nrf5340_dk/page/ug/dk/vdd_power_sources.html),
  [nRF5340 power source](https://docs.nordicsemi.com/r/bundle/ug_nrf5340_dk/page/ug/dk/power_source.html).
- ADXL313 supply, SPI mode and speed: `docs/datasheets/adxl313.pdf`.
- TMP1075 supply: [TMP1075 datasheet](https://www.ti.com/lit/ds/symlink/tmp1075.pdf).
