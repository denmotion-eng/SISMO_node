/**
 * @file    pulse_in.h
 * @brief   Bench sync pulse input (step 9d, TS-6): the receiver toggles a
 *          pin once a second at an exact tick and logs its UTC of it; the
 *          node captures each edge with TIMER2 (GPIOTE -> DPPI, as INT1)
 *          and logs its own UTC of it. The difference is the real sync
 *          error, everything included.
 *
 * Bench only: CONFIG_SISMO_SYNC_PULSE (pulse.conf). Pin in devicetree
 * (zephyr,user sync-pulse-gpios).
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#ifndef PULSE_IN_H
#define PULSE_IN_H

#include <stdint.h>

/** Start capturing. After sampling_start() (the timer). */
int32_t pulse_in_init(void);

#endif /* PULSE_IN_H */
