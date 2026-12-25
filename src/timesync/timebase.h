/**
 * @file    timebase.h
 * @brief   Time base of block timestamps (log_format.md 3.3).
 *
 * Local time is microseconds since boot, from the INT1 hardware timestamps
 * (HFXO timer). Step 9 replaces the body of timebase_from_local() with the
 * correction from the filtered SYNC_BEACONs (RD-4); callers do not change.
 *
 * Every node time the central sees (block and preview times, GET_TIME) is on
 * this one base: the HFXO timer, never the uptime clock (LFXO), which drifts
 * from it by about 15 ppm (handoff.md section 11, decided 2026-12-25).
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#ifndef TIMEBASE_H
#define TIMEBASE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Map a local time to the log time base.
 *
 * @param local_us Microseconds since boot.
 * @param synced   Set true when the result is on the shared (UTC) base.
 * @return The time to store in t0_us.
 */
int64_t timebase_from_local(int64_t local_us, bool *synced);

/**
 * Extend a 32-bit timer count to 64 bits, using a coarse estimate of the
 * same count to pick the wrap.
 *
 * @param guess_us Estimate of the full count (e.g. from the uptime clock),
 *                 within +-35 min of the truth.
 * @param low32    The exact count modulo 2^32 (the timer value).
 * @return The full count: low32 exactly, in the wrap nearest guess_us.
 */
int64_t timebase_extend_us(int64_t guess_us, uint32_t low32);

#ifdef __cplusplus
}
#endif

#endif /* TIMEBASE_H */
