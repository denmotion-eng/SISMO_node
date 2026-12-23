/**
 * @file    timebase.h
 * @brief   Time base of block timestamps (log_format.md 3.3).
 *
 * Local time is microseconds since boot, from the INT1 hardware timestamps
 * (HFXO timer). Step 9 replaces the body of timebase_from_local() with the
 * correction from the filtered SYNC_BEACONs (RD-4); callers do not change.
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

#ifdef __cplusplus
}
#endif

#endif /* TIMEBASE_H */
