/**
 * @file    timebase.h
 * @brief   Time base of block timestamps (log_format.md 3.3) and the node
 *          clock on the receiver's time (step 9c).
 *
 * Local time is microseconds since boot, from the INT1 hardware timestamps
 * (HFXO timer). timebase_from_local() maps it onto the receiver's UTC once
 * the node clock is acquired from SYNC_BEACON pairs (sync_clock.h, RD-4
 * amendment: method D), except in a session started unsynced, which keeps
 * local time to its end.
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

#include "sync_clock.h"

#ifdef __cplusplus
extern "C" {
#endif

/** What a beacon did, for the log. */
typedef struct
{
    sc_result_t result;
    uint8_t     state;     /**< SC_STATE_* after it                     */
    uint32_t    n;         /**< Pairs in the fit                        */
    double      err_us;    /**< Fit minus clock (slew), or the step     */
    double      rms_us;    /**< Fit residual                            */
    double      rate;      /**< Receiver against node (fit)             */
    double      spread;    /**< Rate spread over the last fits          */
} timebase_info_t;

/** GET_TIME fields. */
typedef struct
{
    uint8_t  state;              /**< 0 none, 1 acquiring, 2 locked        */
    int32_t  last_correction_us; /**< Last step or slew error, us           */
    uint32_t ms_since_sync;      /**< Since the last beacon used; UINT32_MAX never */
    int32_t  rate_ppb;           /**< Rate applied (r), ppb; TIMEBASE_PPB_NONE before acquire */
    int32_t  slew_ppb;           /**< Its tracking slew (r - b), ppb; TIMEBASE_PPB_NONE too  */
} timebase_status_t;

/** rate_ppb and slew_ppb before the clock is acquired (GET_TIME 0x80000000). */
#define TIMEBASE_PPB_NONE INT32_MIN

/**
 * Map a local time to the log time base.
 *
 * @param local_us Microseconds since boot.
 * @param synced   Set true when the result is on the shared (UTC) base.
 * @return The time to store in t0_us.
 */
int64_t timebase_from_local(int64_t local_us, bool *synced);

/**
 * A beacon pair: the node's local time of event N and the receiver's time
 * of it, handled at local time now_us (read just before the call, so no
 * time already converted is later). Call from one thread only (the beacon
 * handler).
 */
void timebase_beacon(int64_t local_us, int64_t central_us, uint8_t epoch,
                     uint32_t boot_id, int64_t now_us, timebase_info_t *info);

/** A session started (synced: the node was locked) or stopped. */
void timebase_session(bool recording, bool synced);

/** The running synced session is past the holdover limit (sticky). */
bool timebase_session_degraded(void);

/** Clock state at local time now_local_us, for GET_TIME. */
void timebase_status(int64_t now_local_us, timebase_status_t *st);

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
