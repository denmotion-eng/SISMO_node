/**
 * @file    test_sync_clock.c
 * @brief   Node clock on receiver time (sync_clock.c), step 9c.
 *
 * Simulation: one beacon a second; the receiver's time of a node local
 * time t is T0 + t * (1 + rate) + an offset the tests can move, plus an
 * optional noise pattern (a fixed sequence, so runs repeat).
 */

#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#include <zephyr/ztest.h>

#include "sync_clock.h"

#define SIM_T0_US    (1798675200000000LL)  /* 2027-01-01 UTC, us        */
#define SIM_RATE     (32.7e-6)             /* bench 9b                  */
#define SIM_BOOT     (0x11C10F9AU)
#define S_US         (1000000LL)

typedef struct
{
    sync_fit_t   f;
    sync_clock_t c;
    int64_t      t;          /* local time of the next beacon */
    int64_t      shift_us;   /* moves the receiver clock      */
    double       noise_us;   /* amplitude of the noise        */
    uint32_t     k;
    uint32_t     boot_id;
    uint8_t      epoch;
} sim_t;

static int64_t prv_truth(const sim_t *s, int64_t t)
{
    return SIM_T0_US + t + (int64_t)llround((double)t * SIM_RATE) +
           s->shift_us;
}

static void prv_init(sim_t *s)
{
    sf_init(&s->f);
    sc_init(&s->c);
    s->t        = 20 * S_US + 12345;
    s->shift_us = 0;
    s->noise_us = 0.0;
    s->k        = 0U;
    s->boot_id  = SIM_BOOT;
    s->epoch    = 0U;
}

/* One beacon, then the clock moves one second on. */
static sc_result_t prv_beacon(sim_t *s)
{
    static const double pattern[] = { 0.3, -0.9, 0.6, 1.0, -0.4, -0.7, 0.1,
                                      0.8, -1.0, 0.2 };
    double      n = s->noise_us * pattern[s->k % ARRAY_SIZE(pattern)];
    int64_t     central = prv_truth(s, s->t) + (int64_t)llround(n);
    sc_result_t r;

    (void)sf_add(&s->f, s->t, central, s->epoch, s->boot_id);
    r = sc_beacon(&s->c, &s->f, s->t);
    s->t += S_US;
    s->k++;
    return r;
}

static void prv_beacons(sim_t *s, uint32_t n)
{
    uint32_t i;

    for (i = 0U; i < n; i++)
    {
        (void)prv_beacon(s);
    }
}

static int64_t prv_err(sim_t *s, int64_t t)
{
    bool synced = false;

    return sc_to_central(&s->c, t, &synced) - prv_truth(s, t);
}

ZTEST_SUITE(sync_clock, NULL, NULL, NULL, NULL, NULL);

ZTEST(sync_clock, test_fit_line)
{
    sim_t s;

    prv_init(&s);
    prv_beacons(&s, SF_N + 4U);
    zassert_equal(s.f.n, SF_N);
    zassert_true(fabs(s.f.b - SIM_RATE) < 2e-8, "rate %g", s.f.b);
    zassert_true(s.f.rms_us < 0.5, "rms %g", s.f.rms_us);
    zassert_true(sf_rate_spread(&s.f) < 5e-8, "spread %g", sf_rate_spread(&s.f));
}

ZTEST(sync_clock, test_fit_restarts)
{
    sim_t s;

    prv_init(&s);
    prv_beacons(&s, 5U);
    zassert_true(sf_add(&s.f, s.t, prv_truth(&s, s.t), 0U, SIM_BOOT + 1U),
                 "new boot_id");
    zassert_equal(s.f.n, 1U);
    zassert_false(sf_add(&s.f, s.t + S_US, prv_truth(&s, s.t + S_US), 0U,
                         SIM_BOOT + 1U));
    zassert_true(sf_add(&s.f, s.t + S_US, prv_truth(&s, s.t), 1U,
                        SIM_BOOT + 1U), "new epoch");
    zassert_true(sf_add(&s.f, s.t, prv_truth(&s, s.t), 1U, SIM_BOOT + 1U),
                 "time back");
    zassert_true(sf_add(&s.f, s.t + SF_GAP_US + 1, prv_truth(&s, s.t), 1U,
                        SIM_BOOT + 1U), "gap");
    zassert_equal(sf_rate_spread(&s.f), 1.0, "too few fits");
}

ZTEST(sync_clock, test_acquire_after_three)
{
    sim_t s;
    bool  synced = true;

    prv_init(&s);
    zassert_equal(sc_state(&s.c, s.t), SC_STATE_NONE);
    zassert_equal(prv_beacon(&s), SC_RES_FILLING);
    zassert_equal(prv_beacon(&s), SC_RES_FILLING);
    (void)sc_to_central(&s.c, s.t, &synced);
    zassert_false(synced, "local time until acquired");
    zassert_equal(sc_state(&s.c, s.t), SC_STATE_ACQUIRING);
    zassert_equal(prv_beacon(&s), SC_RES_STEP);
    (void)sc_to_central(&s.c, s.t, &synced);
    zassert_true(synced);
    zassert_true(llabs(prv_err(&s, s.t)) <= 1, "err %lld",
                 (long long)prv_err(&s, s.t));
    zassert_equal(sc_state(&s.c, s.t), SC_STATE_ACQUIRING);
}

ZTEST(sync_clock, test_lock_after_a_full_fit)
{
    sim_t    s;
    uint32_t i;

    prv_init(&s);
    for (i = 1U; i < SF_N; i++)
    {
        (void)prv_beacon(&s);
        zassert_not_equal(sc_state(&s.c, s.t - S_US), SC_STATE_LOCKED,
                          "beacon %u", i);
    }
    (void)prv_beacon(&s);
    zassert_equal(sc_state(&s.c, s.t - S_US), SC_STATE_LOCKED);
    zassert_equal(prv_beacon(&s), SC_RES_SLEW, "locked: slew only");
}

ZTEST(sync_clock, test_lock_with_bench_noise)
{
    sim_t s;

    prv_init(&s);
    s.noise_us = 4.5;   /* bench 9b: worst 6.75 us, 2.04 rms */
    prv_beacons(&s, SF_N + SF_RATE_N);
    zassert_equal(sc_state(&s.c, s.t - S_US), SC_STATE_LOCKED);
    zassert_true(llabs(prv_err(&s, s.t)) < 5, "err %lld",
                 (long long)prv_err(&s, s.t));
}

ZTEST(sync_clock, test_no_lock_when_noisy)
{
    sim_t s;

    prv_init(&s);
    s.noise_us = 60.0;
    prv_beacons(&s, 120U);
    zassert_equal(sc_state(&s.c, s.t - S_US), SC_STATE_ACQUIRING);
}

/* Locked, then recording synced while the receiver clock moves 200 us: the
 * clock never steps, moves at most 20 ppm off its rate, and catches up. */
ZTEST(sync_clock, test_track_slews_never_steps)
{
    sim_t    s;
    bool     synced = false;
    int64_t  prev;
    int64_t  t;
    int64_t  now;
    int64_t  step;
    uint32_t i;
    uint32_t j;

    prv_init(&s);
    prv_beacons(&s, SF_N);
    zassert_equal(sc_state(&s.c, s.t - S_US), SC_STATE_LOCKED);
    sc_session(&s.c, true, true);
    s.shift_us = 200;

    t    = s.t - S_US;
    prev = sc_to_central(&s.c, t, &synced);
    for (i = 0U; i < 600U; i++)
    {
        zassert_equal(prv_beacon(&s), SC_RES_SLEW, "beacon %u", i);
        for (j = 0U; j < 100U; j++)
        {
            t   += 10000;
            now  = sc_to_central(&s.c, t, &synced);
            step = now - prev;
            /* 10 ms (+0.33 us at the receiver rate): the rate moves by tens
             * of ppm at most, 0.3 us in 10 ms; +-1 us rounding. */
            zassert_true(llabs(step - 10000) <= 2,
                         "step %lld at %u", (long long)step, i);
            prev = now;
        }
        zassert_true(synced);
    }
    zassert_true(llabs(prv_err(&s, s.t)) <= 2, "err %lld",
                 (long long)prv_err(&s, s.t));
    zassert_equal(sc_state(&s.c, s.t - S_US), SC_STATE_LOCKED);
    zassert_false(sc_degraded(&s.c));
}

ZTEST(sync_clock, test_holdover_clears_lock_after_60_s)
{
    sim_t   s;
    int64_t last;

    prv_init(&s);
    prv_beacons(&s, SF_N);
    last = s.t - S_US;
    zassert_equal(sc_state(&s.c, last + SC_LOCK_TIMEOUT_US), SC_STATE_LOCKED);
    zassert_equal(sc_state(&s.c, last + SC_LOCK_TIMEOUT_US + 1),
                  SC_STATE_ACQUIRING);
    /* Holdover at the last rate. */
    zassert_true(llabs(prv_err(&s, last + SC_LOCK_TIMEOUT_US)) <= 2, "err %lld",
                 (long long)prv_err(&s, last + SC_LOCK_TIMEOUT_US));
    /* Beacons again, not recording: steps onto the fit, locks again. */
    s.t = last + (120 * S_US);
    zassert_equal(prv_beacon(&s), SC_RES_FILLING, "fit restarted (gap)");
    prv_beacons(&s, SF_N);
    zassert_equal(sc_state(&s.c, s.t - S_US), SC_STATE_LOCKED);
}

ZTEST(sync_clock, test_degraded_after_5_min_sticky)
{
    sim_t   s;
    int64_t last;

    prv_init(&s);
    prv_beacons(&s, SF_N);
    sc_session(&s.c, true, true);
    last = s.t - S_US;
    (void)prv_err(&s, last + SC_DEGRADED_US);
    zassert_false(sc_degraded(&s.c));
    (void)prv_err(&s, last + SC_DEGRADED_US + 1);
    zassert_true(sc_degraded(&s.c));
    s.t = last + SC_DEGRADED_US + (10 * S_US);
    prv_beacons(&s, SF_N);
    zassert_true(sc_degraded(&s.c), "sticky");
    sc_session(&s.c, false, false);
    zassert_false(sc_degraded(&s.c));
    sc_session(&s.c, true, true);
    zassert_false(sc_degraded(&s.c), "new session");
}

/* Started unsynced: local time to the end, beacons only measured; locked
 * at the first beacon after the stop. */
ZTEST(sync_clock, test_unsynced_session_measures_only)
{
    sim_t    s;
    bool     synced = true;
    uint32_t i;

    prv_init(&s);
    prv_beacons(&s, 5U);
    zassert_equal(sc_state(&s.c, s.t), SC_STATE_ACQUIRING);
    sc_session(&s.c, true, false);
    zassert_equal(sc_to_central(&s.c, s.t, &synced), s.t);
    zassert_false(synced);
    for (i = 0U; i < 30U; i++)
    {
        zassert_equal(prv_beacon(&s), SC_RES_MEASURED);
    }
    zassert_equal(sc_to_central(&s.c, s.t, &synced), s.t);
    zassert_false(synced);
    zassert_equal(sc_state(&s.c, s.t), SC_STATE_ACQUIRING, "never locks");
    sc_session(&s.c, false, false);
    zassert_equal(prv_beacon(&s), SC_RES_STEP);
    zassert_equal(sc_state(&s.c, s.t - S_US), SC_STATE_LOCKED);
}

/* Synced session, then the receiver reboots (new boot_id): the session
 * holds on the old clock; the new one is taken after the stop. */
ZTEST(sync_clock, test_new_receiver_ignored_while_recording)
{
    sim_t    s;
    bool     synced = false;
    uint32_t i;

    prv_init(&s);
    prv_beacons(&s, SF_N);
    sc_session(&s.c, true, true);
    s.boot_id  = SIM_BOOT ^ 0xFFFFU;
    s.shift_us = 5000;
    for (i = 0U; i < 20U; i++)
    {
        zassert_equal(prv_beacon(&s), SC_RES_MEASURED);
    }
    (void)sc_to_central(&s.c, s.t, &synced);
    zassert_true(synced, "still on the old receiver time");
    zassert_true(llabs(prv_err(&s, s.t) + 5000) <= 1, "holdover");
    zassert_equal(s.c.boot_id, SIM_BOOT);
    sc_session(&s.c, false, false);
    zassert_equal(prv_beacon(&s), SC_RES_STEP, "new receiver acquired");
    zassert_equal(s.c.boot_id, SIM_BOOT ^ 0xFFFFU);
    zassert_true(llabs(prv_err(&s, s.t)) <= 1);
}

/* Not recording: a new epoch (the receiver stepped) drops the clock. */
ZTEST(sync_clock, test_new_epoch_drops_when_idle)
{
    sim_t s;
    bool  synced = true;

    prv_init(&s);
    prv_beacons(&s, SF_N);
    s.epoch    = 1U;
    s.shift_us = -30000;
    zassert_equal(prv_beacon(&s), SC_RES_DROPPED);
    (void)sc_to_central(&s.c, s.t, &synced);
    zassert_false(synced, "local time until acquired again");
    zassert_equal(sc_state(&s.c, s.t), SC_STATE_ACQUIRING);
    zassert_equal(prv_beacon(&s), SC_RES_FILLING);
    zassert_equal(prv_beacon(&s), SC_RES_STEP);
    zassert_true(llabs(prv_err(&s, s.t)) <= 1);
}

/* Hysteresis (bench 9c, 2026-12-30): once locked, a receiver still steering
 * its rate (bench: 0.6 ppm over 8 beacons; here 0.08 ppm a second for 15 s) does not unlock
 * the node, while the rate test alone would have. */
ZTEST(sync_clock, test_lock_kept_while_rate_moves)
{
    sim_t    s;
    double   extra = 0.0;
    double   shift = 0.0;
    bool     spread_over = false;
    uint32_t i;

    prv_init(&s);
    prv_beacons(&s, SF_N);
    zassert_equal(sc_state(&s.c, s.t - S_US), SC_STATE_LOCKED);
    for (i = 0U; i < 40U; i++)
    {
        if (i < 15U)
        {
            extra += 0.08e-6;
        }
        shift += extra * 1.0e6;   /* us gained in one second */
        s.shift_us = (int64_t)llround(shift);
        (void)prv_beacon(&s);
        spread_over = spread_over ||
                      (sf_rate_spread(&s.f) >= SC_LOCK_RATE_SPREAD);
        zassert_equal(sc_state(&s.c, s.t - S_US), SC_STATE_LOCKED,
                      "beacon %u", i);
    }
    zassert_true(spread_over, "the rate test alone would have unlocked");
}

/* Once locked, a residual over 20 us rms still unlocks. */
ZTEST(sync_clock, test_lock_lost_when_noisy)
{
    sim_t s;

    prv_init(&s);
    prv_beacons(&s, SF_N);
    zassert_equal(sc_state(&s.c, s.t - S_US), SC_STATE_LOCKED);
    s.noise_us = 60.0;
    prv_beacons(&s, SF_N);
    zassert_equal(sc_state(&s.c, s.t - S_US), SC_STATE_ACQUIRING);
}

/* GET_TIME rate_ppb and slew_ppb (2027-01-01): the slew is r - b, 0 after a
 * step, the tracking correction (capped) once locked; r follows the rate. */
ZTEST(sync_clock, test_slew_is_the_correction_on_the_fit_rate)
{
    sim_t    s;
    uint32_t i;

    prv_init(&s);
    prv_beacons(&s, 3U);
    zassert_equal(s.c.last_slew, 0.0, "acquire steps: on the fit");
    zassert_within(s.c.r, SIM_RATE, 1.0e-6, "r %g", s.c.r);
    prv_beacons(&s, SF_N);
    zassert_equal(sc_state(&s.c, s.t - S_US), SC_STATE_LOCKED);
    zassert_true(fabs(s.c.last_slew) < 1.0e-8, "on the fit: tiny slew %g",
                 s.c.last_slew);
    zassert_within(s.c.r - s.f.b, s.c.last_slew, 1.0e-15, "r - b");

    sc_session(&s.c, true, true);  /* recording: slew only, never a step */
    s.shift_us = 200;          /* the receiver jumps ahead: the clock is behind */
    for (i = 0U; i < 5U; i++)
    {
        zassert_equal(prv_beacon(&s), SC_RES_SLEW);
        zassert_true(s.c.last_slew > 0.0, "sped up, beacon %u", i);
        zassert_true(s.c.last_slew <= SC_SLEW_MAX, "capped, beacon %u", i);
    }
}
