/**
 * @file    test_tie_fit.c
 * @brief   LFXO-HFXO tie fit (tie_fit.c), step 9a.
 *
 * Simulation: RTC ticks every second (exact); the TIMER2 capture of the
 * same instant is local = ctrl * (1 + rate) + offset, floored to whole us
 * as the 1 MHz timer reads it.
 */

#include <math.h>
#include <stdint.h>

#include <zephyr/ztest.h>

#include "tie_fit.h"

#define SIM_RATE    (14.2e-6)            /* HFXO against LFXO      */
#define SIM_OFS_US  (-336512.0)
#define DAY_TICKS   (86400LL * TIE_RTC_HZ)

static int64_t prv_local(int64_t ticks, double rate)
{
    double ctrl = tie_ticks_to_us(ticks);

    return (int64_t)floor((ctrl * (1.0 + rate)) + SIM_OFS_US);
}

/* Feed n pairs, one a second (plus a few ticks of jitter in the arming),
 * from tick t0. */
static int64_t prv_feed(tie_fit_t *t, int64_t t0, uint32_t n, double rate)
{
    int64_t  tk = t0;
    uint32_t i;

    for (i = 0U; i < n; i++)
    {
        tk += TIE_RTC_HZ + (int64_t)(i % 3U);
        tie_add(t, tk, prv_local(tk, rate));
    }
    return tk;
}

ZTEST(tie_fit, test_ticks_to_us)
{
    zassert_true(tie_ticks_to_us(TIE_RTC_HZ) == 1000000.0);
    zassert_true(tie_ticks_to_us(1) == 30.517578125);
    zassert_true(tie_ticks_to_us(1LL << 24) == 512000000.0);
}

ZTEST(tie_fit, test_needs_min_pairs)
{
    tie_fit_t t;
    int64_t   l = 0;

    tie_init(&t);
    zassert_false(tie_to_local(&t, 1000ULL, &l));
    (void)prv_feed(&t, 1000, TIE_MIN - 1U, SIM_RATE);
    zassert_false(tie_to_local(&t, 1000ULL, &l));
    (void)prv_feed(&t, 1000 + (10 * TIE_RTC_HZ), 1U, SIM_RATE);
    zassert_true(t.ok);
}

/* Rate found to 0.1 ppm (1 us steps over 16 s: about 0.02 ppm rms), a
 * map within 1 us inside the window and 1 s ahead. */
ZTEST(tie_fit, test_fit_rate_and_map)
{
    static const int64_t starts[] = { 5000LL, 3LL * DAY_TICKS + 17LL };
    size_t   s;

    for (s = 0U; s < ARRAY_SIZE(starts); s++)
    {
        tie_fit_t t;
        int64_t   last;
        int64_t   k;

        tie_init(&t);
        last = prv_feed(&t, starts[s], 40U, SIM_RATE);
        zassert_equal(t.n, TIE_N);
        zassert_true(fabs(t.b - SIM_RATE) < 1e-7, "b %g", t.b);
        zassert_true(t.rms_us < 0.6, "rms %g", t.rms_us);
        for (k = -15 * TIE_RTC_HZ; k <= TIE_RTC_HZ; k += 7919)
        {
            int64_t  tk   = last + k;
            double   want = (tie_ticks_to_us(tk) * (1.0 + SIM_RATE)) +
                            SIM_OFS_US;
            uint64_t c    = (uint64_t)llround(tie_ticks_to_us(tk));
            int64_t  got  = 0;

            /* the controller reports whole us: shift want by its rounding;
             * the timer reads whole us (floor): 0.5 us low on average */
            want += ((double)c - tie_ticks_to_us(tk)) - 0.5;
            zassert_true(tie_to_local(&t, c, &got));
            zassert_true(fabs((double)got - want) <= 1.0,
                         "start %lld k %lld got %lld want %.2f", starts[s],
                         k, got, want);
        }
    }
}

/* The fit follows a rate change within the window. */
ZTEST(tie_fit, test_follows_rate_change)
{
    tie_fit_t t;
    int64_t   tk;
    int64_t   l = 0;

    tie_init(&t);
    tk = prv_feed(&t, 100, 20U, SIM_RATE);
    /* new rate, continuous at tk */
    {
        double   r2  = SIM_RATE + 0.5e-6;
        double   off = (tie_ticks_to_us(tk) * (SIM_RATE - r2));
        uint32_t i;

        for (i = 0U; i < TIE_N; i++)
        {
            double ctrl;

            tk  += TIE_RTC_HZ;
            ctrl = tie_ticks_to_us(tk);
            tie_add(&t, tk, (int64_t)floor((ctrl * (1.0 + r2)) + SIM_OFS_US +
                                           off));
        }
        zassert_true(fabs(t.b - r2) < 1e-7, "b %g", t.b);
    }
    zassert_true(tie_to_local(&t, (uint64_t)tie_ticks_to_us(tk), &l));
}

/* A tick that does not move forward (mirror restarted) clears the fit. */
ZTEST(tie_fit, test_restart_clears)
{
    tie_fit_t t;

    tie_init(&t);
    (void)prv_feed(&t, 10LL * TIE_RTC_HZ, 10U, SIM_RATE);
    zassert_true(t.ok);
    tie_add(&t, 5, prv_local(5, SIM_RATE));
    zassert_equal(t.n, 1U);
    zassert_false(t.ok);
}

ZTEST_SUITE(tie_fit, NULL, NULL, NULL, NULL, NULL);
