# Power measurement — SISMO node

Template to fill in when the node is portable (battery powered, SISMO_web
running on the ZUBoard under Yocto). Decided in review point 4 / RD-7
(`docs/review_2026-12-20.md`): current is measured with external lab
equipment, before any current-reduction work, so the first pass is a baseline
of the firmware as it is.

Target (handoff §3): **≤ 10 mA average, whole node, while recording.**

## 1. Equipment

Fill one row per instrument used.

| Instrument | Make and model | Range used | Resolution | Bandwidth | Calibration date | Notes |
| --- | --- | --- | --- | --- | --- | --- |
| Current probe | Tektronix | | | | | |
| Probe amplifier (if separate) | | | | | | |
| Oscilloscope | | | | | | Record length and sample rate: |
| Multimeter (cross-check of the average) | | | | | | |
| Power supply or battery | | | | | | Voltage: |

Notes on the probe:

- A clamp-on current probe is good for peaks and waveform shape (radio
  bursts, flash programs, CPU wake-ups). Check its noise floor against the
  expected average (a few mA): if it is close, pass the supply wire through
  the probe several times (N turns read N times the current) and divide.
- Degauss and zero the probe before each series, with the node unpowered.
- For the average, use the scope's mean over a long window (at least 10 s,
  covering several preview frames and flash writes), and cross-check with the
  multimeter on its mA range.

## 2. Setup

Fill in before measuring.

| Item | Value |
| --- | --- |
| Date | |
| Hardware | (DK, or portable node: board, battery, charger) |
| Where the current is measured | (battery lead, or 3.3 V rail after the regulator; say which) |
| Supply voltage | |
| Firmware commit | |
| Build | (debug build with shell and UART log, or field build) |
| Sample rate and range | (e.g. 3200 Hz, ±2 g) |
| Preview mode | (off, FFT 0–200 Hz, raw 200 Hz) |
| BLE central | (XIAO receiver on the ZUBoard, PC, phone) |
| Connection interval seen in the node log | |
| Ambient temperature | |

On the DK, the current of the nRF5340 alone can be measured on the
"nRF current measurement" header (see the DK hardware guide for the solder
bridge to cut). It leaves out the ADXL313, the TMP1075 and the QSPI flash:
note which parts are included in every row.

## 3. Test cases

Let each case settle for at least 10 s before reading. "Average" is over
at least 10 s; "peak" is the highest short peak seen, with its duration.

| # | Case | How to get there | Average (mA) | Peak (mA) | Peak duration | Window (s) | Notes |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | Idle, advertising, not connected | Power up, no central | | | | | |
| 2 | Connected, idle | Central connected, no preview subscribed, not recording | | | | | |
| 3 | Recording, no preview | `sismo_dl.py start`, preview off or not subscribed | | | | | Main target: ≤ 10 mA |
| 4 | Recording with FFT preview | `sismo_dl.py --ble preview --mode fft --seconds 60` while recording | | | | | Typical drive |
| 5 | Recording with raw preview | `sismo_dl.py --ble preview --mode raw --raw-rate 200 --seconds 60` while recording | | | | | |
| 6 | BLE download | `sismo_dl.py --ble download <session>` | | | | | |
| 7 | USB download | `sismo_dl.py download <session>` over USB | | | | | USB powered: may not be measurable on the battery lead |
| 8 | Recording at 1600 Hz, FFT preview | `sismo_dl.py config --rate 1600`, then case 4 | | | | | |
| 9 | Temperature reading | `sismo_dl.py info` during case 2 | | | | | One-shot TMP1075 reading |

## 4. Battery life estimate

From case 4 (or case 3), for the battery sizes in handoff §2.

| Battery (mAh) | Average current, case 4 (mA) | Estimated hours (capacity ÷ current × 0.8) |
| --- | --- | --- |
| 200 | | |
| 500 | | |

The 0.8 factor allows for cold (down to −15 °C), ageing and the protection
cutoff; replace it with the battery datasheet figure at −15 °C if known.

## 5. After the first pass

Current reductions to consider once the baseline is known (not done yet,
RD-7):

- field build without the shell and the UART log;
- QSPI flash in deep power-down between writes;
- higher ADXL313 FIFO watermark, so fewer wake-ups;
- 64 MHz CPU clock when no preview or download runs;
- longer BLE connection interval when no preview is subscribed.

Measure each one against the same case and setup, one change at a time.
