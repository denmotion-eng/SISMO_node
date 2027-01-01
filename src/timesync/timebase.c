/**
 * @file    timebase.c
 * @brief   Time base of block timestamps: the node clock of step 9c
 *          (sync_clock.c) behind a spinlock. See timebase.h.
 *
 * The fit is touched by the beacon handler only (one thread), outside the
 * lock; the clock is read by the sampling path and updated by beacons and
 * session start and stop, under the lock (a few floating-point operations).
 */

#include <math.h>
#include <stddef.h>

#include <zephyr/kernel.h>

#include "timebase.h"

static sync_fit_t        s_fit;
static sync_clock_t      s_clock;
static struct k_spinlock s_lock;

int64_t timebase_extend_us(int64_t guess_us, uint32_t low32)
{
    /* Signed difference of the low 32 bits: in -2^31..2^31-1 us (+-35.8 min). */
    const uint32_t diff = low32 - (uint32_t)((uint64_t)guess_us & 0xFFFFFFFFU);

    return guess_us + (int64_t)(int32_t)diff;
}

int64_t timebase_from_local(int64_t local_us, bool *synced)
{
    k_spinlock_key_t key = k_spin_lock(&s_lock);
    int64_t          t   = sc_to_central(&s_clock, local_us, synced);

    k_spin_unlock(&s_lock, key);
    return t;
}

void timebase_beacon(int64_t local_us, int64_t central_us, uint8_t epoch,
                     uint32_t boot_id, int64_t now_us, timebase_info_t *info)
{
    k_spinlock_key_t key;
    sc_result_t      res;
    uint8_t          state;
    double           err;

    (void)sf_add(&s_fit, local_us, central_us, epoch, boot_id);
    key   = k_spin_lock(&s_lock);
    res   = sc_beacon(&s_clock, &s_fit, now_us);
    state = sc_state(&s_clock, now_us);
    err   = s_clock.last_err_us;
    k_spin_unlock(&s_lock, key);

    if (info != NULL)
    {
        info->result   = res;
        info->state    = state;
        info->n        = s_fit.n;
        info->err_us   = err;
        info->rms_us   = s_fit.rms_us;
        info->rate     = s_fit.b;
        info->spread   = sf_rate_spread(&s_fit);
    }
}

void timebase_session(bool recording, bool synced)
{
    k_spinlock_key_t key = k_spin_lock(&s_lock);

    sc_session(&s_clock, recording, synced);
    k_spin_unlock(&s_lock, key);
}

bool timebase_session_degraded(void)
{
    k_spinlock_key_t key = k_spin_lock(&s_lock);
    bool             d   = sc_degraded(&s_clock);

    k_spin_unlock(&s_lock, key);
    return d;
}

/* A rate (s/s) in ppb, clamped to i32 (never TIMEBASE_PPB_NONE itself). */
static int32_t prv_ppb(double rate)
{
    double ppb = rate * 1.0e9;

    if (ppb >= (double)INT32_MAX)
    {
        return INT32_MAX;
    }
    if (ppb <= (double)(INT32_MIN + 1))
    {
        return INT32_MIN + 1;
    }
    return (int32_t)floor(ppb + 0.5);
}

void timebase_status(int64_t now_local_us, timebase_status_t *st)
{
    k_spinlock_key_t key;
    double           err;
    int64_t          since;
    bool             model;
    double           rate;
    double           slew;

    if (st == NULL)
    {
        return;
    }
    key       = k_spin_lock(&s_lock);
    st->state = sc_state(&s_clock, now_local_us);
    err       = s_clock.last_err_us;
    since     = s_clock.have_beacon ? (now_local_us - s_clock.last_beacon_us)
                                    : -1;
    model     = s_clock.have_model;
    rate      = s_clock.r;
    slew      = s_clock.last_slew;
    k_spin_unlock(&s_lock, key);

    st->rate_ppb = model ? prv_ppb(rate) : TIMEBASE_PPB_NONE;
    st->slew_ppb = model ? prv_ppb(slew) : TIMEBASE_PPB_NONE;

    if (err > (double)INT32_MAX)
    {
        st->last_correction_us = INT32_MAX;
    }
    else if (err < (double)INT32_MIN)
    {
        st->last_correction_us = INT32_MIN;
    }
    else
    {
        st->last_correction_us = (int32_t)err;
    }
    if ((since < 0) || ((since / 1000) > (int64_t)UINT32_MAX))
    {
        st->ms_since_sync = UINT32_MAX;
    }
    else
    {
        st->ms_since_sync = (uint32_t)(since / 1000);
    }
}
