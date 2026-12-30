/**
 * @file    test_samp_check.c
 * @brief   samp_check_drain(): samples lost or a time step back, from the
 *          edge time minus the predicted time.
 */

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/ztest.h>

#include "samp_check.h"

/* Measured period around SISMO-1 session 14, block 8 (3288.5 Hz). */
#define P (304087LL)

ZTEST_SUITE(samp_check, NULL, NULL, NULL, NULL, NULL);

static samp_check_t prv_check(int64_t diff_ns, bool overrun)
{
    samp_check_t r;

    r.lost = 99U;
    r.step = true;
    samp_check_drain(diff_ns, P, overrun, true, &r);
    return r;
}

ZTEST(samp_check, test_jitter_records_nothing)
{
    static const int64_t diffs[] = {
        0LL, 1000LL, -1000LL, (4LL * P) / 10LL, -(4LL * P) / 10LL,
        -(P / 2LL), (14LL * P) / 10LL, (3LL * P) / 2LL,
    };
    samp_check_t r;
    uint32_t     i;

    for (i = 0U; i < ARRAY_SIZE(diffs); i++)
    {
        r = prv_check(diffs[i], false);
        zassert_equal(r.lost, 0U, "diff %lld: lost", (long long)diffs[i]);
        zassert_false(r.step, "diff %lld: step", (long long)diffs[i]);
    }
}

ZTEST(samp_check, test_lost_without_overrun)
{
    zassert_equal(prv_check((16LL * P) / 10LL, false).lost, 2U, "1.6 p");
    zassert_equal(prv_check(2LL * P, false).lost, 2U, "2 p");
    zassert_equal(prv_check((7LL * P) + 1000LL, false).lost, 7U, "7 p");
    zassert_false(prv_check(7LL * P, false).step, "no step");
}

ZTEST(samp_check, test_lost_after_overrun)
{
    zassert_equal(prv_check((6LL * P) / 10LL, true).lost, 1U, "0.6 p");
    zassert_equal(prv_check(7LL * P, true).lost, 7U, "7 p");
    zassert_equal(prv_check((P / 2LL), true).lost, 0U, "0.5 p");
}

ZTEST(samp_check, test_step_back_without_overrun)
{
    samp_check_t r;

    r = prv_check(-(6LL * P) / 10LL, false);
    zassert_true(r.step, "0.6 p back");
    zassert_equal(r.lost, 0U, "no loss");

    r = prv_check(-8LL * P, false);  /* session 14, block 7 */
    zassert_true(r.step, "8 p back");
    zassert_equal(r.lost, 0U, "no loss");
}

ZTEST(samp_check, test_overrun_never_steps)
{
    /* After an overrun the time is an estimate: left to the overrun
     * handling, not marked as a step. */
    samp_check_t r = prv_check(-8LL * P, true);

    zassert_false(r.step, "no step");
    zassert_equal(r.lost, 0U, "no loss");
}

ZTEST(samp_check, test_no_step_before_the_period_is_measured)
{
    /* Boot, nominal period 312.5 us: 17 samples predict 155 us late. */
    samp_check_t r;

    r.lost = 5U;
    r.step = true;
    samp_check_drain(-155000LL, 312500LL, false, false, &r);
    zassert_false(r.step, "nominal period: no step");
    zassert_equal(r.lost, 0U, "no loss");
    samp_check_drain(-8LL * P, P, false, false, &r);
    zassert_false(r.step, "not measured: no step");
    samp_check_drain(3LL * P, P, false, false, &r);
    zassert_equal(r.lost, 3U, "losses still counted");
}

/* Step R7: first sample at or after a scheduled start, with the times the
 * recorder stores (t0 + i * period_ns / 1000, truncated). */
ZTEST(samp_check, test_first_at)
{
    const int64_t  t0 = 1000000LL;
    const uint32_t p  = 312500U;   /* 3200 Hz */

    zassert_equal(samp_check_first_at(t0, p, 32U, t0 - 5000LL), 0U,
                  "start before the chunk");
    zassert_equal(samp_check_first_at(t0, p, 32U, t0), 0U, "at sample 0");
    zassert_equal(samp_check_first_at(t0, p, 32U, t0 + 1LL), 1U,
                  "just after sample 0");
    zassert_equal(samp_check_first_at(t0, p, 32U, t0 + 312LL), 1U,
                  "sample 1 at t0 + 312 (truncated)");
    zassert_equal(samp_check_first_at(t0, p, 32U, t0 + 313LL), 2U, "");
    zassert_equal(samp_check_first_at(t0, p, 32U, t0 + 9687LL), 31U,
                  "last sample, t0 + 9687");
    zassert_equal(samp_check_first_at(t0, p, 32U, t0 + 9688LL), 32U,
                  "after the chunk: all dropped");
    zassert_equal(samp_check_first_at(t0, p, 0U, t0), 0U, "empty chunk");
}

ZTEST(samp_check, test_bad_arguments)
{
    samp_check_t r;

    r.lost = 5U;
    r.step = true;
    samp_check_drain(-8LL * P, 0LL, false, true, &r);
    zassert_equal(r.lost, 0U, "period 0: lost");
    zassert_false(r.step, "period 0: step");
    samp_check_drain(0LL, P, false, true, NULL);  /* must not crash */
}
