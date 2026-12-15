/**
 * @file    main_probe.h
 * @brief   ADXL313 bring-up: ID sanity check, then live data on the UART.
 */

#ifndef MAIN_PROBE_H
#define MAIN_PROBE_H

#include <stdint.h>

/**
 * Initialise the AXI Quad SPI port, print its measured FIFO depth, attach
 * the driver, read and print the device ID, then check it.
 *
 * @return 0 if an ADXL313 was found, -1 otherwise.
 */
int32_t adxl313_probe_run(void);

/**
 * Configure the sensor (100 Hz, +/-4 g, full resolution) and print X, Y, Z
 * in mg every period_ms. Call after adxl313_probe_run() succeeded.
 * Never returns unless init or a read fails.
 *
 * @return -1 on failure.
 */
int32_t adxl313_stream_run(uint32_t period_ms);

/**
 * Configure the sensor FIFO in stream mode (100 Hz, +/-4 g, full res,
 * watermark 16), poll INT_SOURCE every poll_ms and, on WATERMARK or
 * OVERRUN, drain the FIFO and print every sample with a sequence number.
 * Call after adxl313_probe_run() succeeded. Returns only on failure.
 *
 * @return -1 on failure.
 */
int32_t adxl313_fifo_run(uint32_t poll_ms);

/** Largest capture adxl313_capture_run() accepts (static buffer, 24 KB). */
#define ADXL313_CAP_MAX_SAMPLES  (4096U)

/**
 * Capture n_samples at 800 Hz (+/-4 g, full res, FIFO stream, watermark
 * 16) into RAM with no UART output, then dump them as CSV between
 * BEGIN_CSV and END_CSV lines (see tools/plot_fft.py). The capture is
 * discarded if the FIFO overruns, so the data has no gaps.
 * Call after adxl313_probe_run() succeeded.
 *
 * @return 0 on success, -1 on failure (bad size, init, overrun, timeout).
 */
int32_t adxl313_capture_run(uint32_t n_samples);

#endif /* MAIN_PROBE_H */
