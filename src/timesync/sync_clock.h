/**
 * @file    sync_clock.h
 * @brief   Node clock on the receiver's time (step 9c): beacon pair fit and
 *          the acquire / lock / track / holdover rules (handoff.md
 *          section 11, TS-3 values approved 2026-12-29).
 *
 * Pairs come from step 9b: (node local us of event N, receiver
 * central_time_us of event N). Two parts:
 *
 * - sync_fit_t: a line fit over the last SF_N pairs of one receiver clock
 *   (boot_id, epoch), on d = central - local:
 *       d(t) = d0 + a + b * (t - x0)
 *   with d0 the newest pair's d (an integer, so the doubles stay small),
 *   x0 its local time, b the rate of the receiver clock against the node's
 *   (about 3e-5). Owned by the beacon handler alone.
 *
 * - sync_clock_t: the node's clock, the offset the node applies:
 *       central(t) = t + base + frac + r * (t - l0)
 *   continuous at every update. Acquire steps it onto the fit; track moves
 *   it only by its rate, r = b + clamp(err / SC_TRACK_TAU_S, +-SC_SLEW_MAX),
 *   so a time never jumps. Cheap to update and read: the firmware keeps it
 *   under a spinlock.
 *
 * Rules (all times local us):
 * - Not recording, not locked: once the fit has SC_ACQUIRE_N pairs, every
 *   beacon steps the clock onto it (acquire).
 * - Locked when not recording and the fit has SF_N pairs, residual under
 *   SC_LOCK_RMS_US, its rate moved under SC_LOCK_RATE_SPREAD over the last
 *   SF_RATE_N beacons, and the clock is within SC_LOCK_RMS_US of the fit.
 *   Once locked, it stays locked while the residual and the clock error
 *   stay under SC_LOCK_RMS_US (hysteresis: the rate test is for gaining the
 *   lock only), checked at each beacon while not recording.
 * - Locked or recording synced: slew only.
 * - "Locked" clears SC_LOCK_TIMEOUT_US after the last beacon of the clock's
 *   receiver; the clock goes on at its last rate (holdover).
 * - A session keeps the base it started on: started unsynced, the clock is
 *   not used (local time) and beacons only fill the fit; started synced,
 *   slew only, never locks again until it stops, and blocks begun
 *   SC_DEGRADED_US after the last beacon are SYNC_DEGRADED, sticky.
 * - Another receiver clock (boot_id or epoch): fit restarted. While
 *   recording the clock holds; otherwise the clock is dropped (local time
 *   until acquired again).
 *
 * Pure code (host-tested, tests/sync_clock).
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#ifndef SYNC_CLOCK_H
#define SYNC_CLOCK_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Starting values (TS-3), to measure in step 9 ---------------------- */

/** Pairs in the fit (one a second: 16 s). */
#define SF_N                (16U)
/** Fits over which the rate must hold still to lock. */
#define SF_RATE_N           (8U)
/** Pairs before the first step. */
#define SC_ACQUIRE_N        (3U)
/** Lock: residual rms and clock error under this (us). */
#define SC_LOCK_RMS_US      (20.0)
/** Lock: rate spread (max - min) over SF_RATE_N fits under this. */
#define SC_LOCK_RATE_SPREAD (0.5e-6)
/** Track: the rate correction is at most this (20 ppm). */
#define SC_SLEW_MAX         (20.0e-6)
/** Track: time constant of the offset correction (s). */
#define SC_TRACK_TAU_S      (60.0)
/** "Locked" clears after this long without a beacon (us). */
#define SC_LOCK_TIMEOUT_US  (60000000LL)
/** Synced session: SYNC_DEGRADED after this long without a beacon (us). */
#define SC_DEGRADED_US      (300000000LL)
/** A gap this long between pairs restarts the fit (us). */
#define SF_GAP_US           (SC_LOCK_TIMEOUT_US)

/** GET_TIME sync_state. */
#define SC_STATE_NONE       (0U)
#define SC_STATE_ACQUIRING  (1U)
#define SC_STATE_LOCKED     (2U)

/** What a beacon did to the clock (for the log and tests). */
typedef enum
{
    SC_RES_FILLING  = 0,  /**< Fit too short, clock unchanged              */
    SC_RES_STEP     = 1,  /**< Acquire: clock stepped onto the fit          */
    SC_RES_SLEW     = 2,  /**< Track: rate corrected                        */
    SC_RES_MEASURED = 3,  /**< Fit only (unsynced session, other receiver)  */
    SC_RES_DROPPED  = 4   /**< Other receiver, not recording: clock dropped */
} sc_result_t;

typedef struct
{
    int64_t  local_us[SF_N];
    int64_t  d_us[SF_N];       /* central - local                         */
    uint32_t n;
    uint32_t next;
    bool     have_id;
    uint32_t boot_id;
    uint8_t  epoch;
    bool     ok;               /* n >= 2 and a valid line                 */
    int64_t  x0_us;            /* newest pair's local time                */
    int64_t  d0_us;            /* newest pair's d                         */
    double   a_us;
    double   b;
    double   rms_us;
    double   rates[SF_RATE_N]; /* b of the last fits                      */
    uint32_t rate_n;
    uint32_t rate_next;
} sync_fit_t;

typedef struct
{
    bool     have_model;
    uint32_t boot_id;          /* receiver clock the model is on          */
    uint8_t  epoch;
    int64_t  base_us;          /* integer part of the offset at l0        */
    double   frac_us;          /* fraction of the offset at l0            */
    int64_t  l0_us;
    double   r;                /* rate applied since l0                   */
    bool     have_prev;        /* the segment before l0 (since a slew)    */
    int64_t  p_base_us;
    double   p_frac_us;
    int64_t  p_l0_us;
    double   p_r;
    bool     locked;
    bool     have_pairs;       /* a beacon was paired since the last drop */
    bool     have_beacon;
    int64_t  last_beacon_us;   /* last beacon of the model's receiver     */
    double   last_err_us;      /* fit - clock at the last beacon (or the step) */
    double   last_slew;        /* r - b at the last beacon; 0 after a step  */

    bool     recording;
    bool     session_synced;
    bool     degraded;         /* sticky for the session                  */
} sync_clock_t;

/* ---- Fit ---------------------------------------------------------------- */

void sf_init(sync_fit_t *f);

/**
 * Add a pair. The fit restarts first when the receiver clock (boot_id,
 * epoch) differs, when time does not move forward, or after a gap of
 * SF_GAP_US.
 * @return true if it restarted.
 */
bool sf_add(sync_fit_t *f, int64_t local_us, int64_t central_us,
            uint8_t epoch, uint32_t boot_id);

/** Rate spread (max - min) of the last SF_RATE_N fits; 1.0 if fewer. */
double sf_rate_spread(const sync_fit_t *f);

/* ---- Clock -------------------------------------------------------------- */

void sc_init(sync_clock_t *c);

/**
 * Apply the fit after a beacon. now_us is the local time it is handled,
 * after the pair's own time and at or after every time already converted:
 * the clock changes from there on, and times before it keep the previous
 * segment, so every converted time stays where it was.
 * @return What it did.
 */
sc_result_t sc_beacon(sync_clock_t *c, const sync_fit_t *f, int64_t now_us);

/**
 * Local time to the clock's time.
 * @param synced true when the result is receiver time: the clock is
 *               acquired, and not in a session started unsynced.
 * Also marks a synced session degraded past SC_DEGRADED_US.
 */
int64_t sc_to_central(sync_clock_t *c, int64_t local_us, bool *synced);

/** Session started (synced: the node was locked) or stopped. */
void sc_session(sync_clock_t *c, bool recording, bool synced);

/** GET_TIME sync_state at local time now_us. */
uint8_t sc_state(const sync_clock_t *c, int64_t now_us);

/** The running synced session is SYNC_DEGRADED (sticky). */
bool sc_degraded(const sync_clock_t *c);

#ifdef __cplusplus
}
#endif

#endif /* SYNC_CLOCK_H */
