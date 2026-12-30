/**
 * @file    ts_capture.h
 * @brief   Hardware timestamp of the ADXL313 INT1 edge (RD-4).
 *
 * The GPIOTE IN event of the INT1 pin triggers a TIMER CAPTURE task
 * through DPPI, so the edge time is latched by hardware with no
 * interrupt latency. The timer runs at 1 MHz from the HFXO crystal.
 * The timer instance is the devicetree chosen node "sismo,ts-timer".
 *
 * nRF53 specific (GPIOTE, DPPI, TIMER).
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#ifndef TS_CAPTURE_H
#define TS_CAPTURE_H

#include <stdint.h>

#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Timer tick rate: 1 tick = 1 us. 32-bit counter wraps after 71.6 min. */
#define TS_CAPTURE_HZ   (1000000U)

/**
 * Start the HFXO, the timer and the GPIOTE -> DPPI -> TIMER link.
 *
 * Call after the INT1 edge interrupt has been enabled: the GPIO driver
 * allocates the pin's GPIOTE IN channel at that point.
 *
 * @param gpio_port GPIO port device of the INT1 pin.
 * @param abs_pin   Absolute pin number (port * 32 + pin).
 * @return 0 on success, negative errno otherwise.
 */
int32_t ts_capture_init(const struct device *gpio_port, uint32_t abs_pin);

/** Timer value latched at the last INT1 edge. Safe in an ISR. */
uint32_t ts_capture_edge(void);

/** Current timer value (software capture on a second channel). */
uint32_t ts_capture_now(void);

/** DPPI task address of the tie capture (CAPTURE[2]), for the app RTC0
 *  COMPARE event (step 9a, src/timesync/anchor.c). */
uint32_t ts_capture_tie_task(void);

/** Timer value latched by the last tie capture. */
uint32_t ts_capture_tie(void);

/**
 * Bench sync pulse (step 9d, TS-6): link the GPIOTE IN event of abs_pin
 * (whose interrupt is already configured) to CAPTURE[3]. After
 * ts_capture_init().
 */
int32_t ts_capture_pulse_init(const struct device *gpio_port,
                              uint32_t abs_pin);

/** Timer value latched at the last sync pulse edge. Safe in an ISR. */
uint32_t ts_capture_pulse(void);

/**
 * Time reference taken at init: a timer value and the system uptime (us)
 * at the same moment, to express edge times as microseconds since boot.
 * The two are read back to back, a few microseconds apart.
 */
void ts_capture_ref(uint32_t *timer, int64_t *uptime_us);

#ifdef __cplusplus
}
#endif

#endif /* TS_CAPTURE_H */
