/**
 * @file    test_timebase.c
 * @brief   timebase_extend_us(): the 32-bit HFXO timer extended with the
 *          uptime clock as a guess (GET_TIME on the sample clock, handoff.md
 *          section 11, 2026-12-25).
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include <zephyr/ztest.h>

#include "timebase.h"

#define WRAP_US   (4294967296LL)       /* 2^32 us = 71.6 min */
#define PPM15_38H (2100000LL)          /* 15 ppm over 38 h, as measured */

ZTEST_SUITE(timebase, NULL, NULL, NULL, NULL, NULL);

static int64_t prv_extend(int64_t truth_us, int64_t guess_error_us)
{
    return timebase_extend_us(truth_us + guess_error_us,
                              (uint32_t)((uint64_t)truth_us & 0xFFFFFFFFU));
}

ZTEST(timebase, test_exact_whatever_the_guess_error)
{
    static const int64_t truths[] = {
        0LL, 1LL, 123456789LL, WRAP_US - 1LL, WRAP_US, WRAP_US + 5LL,
        137391357940LL,  /* SISMO-1 after 38 h */
        30LL * WRAP_US + 77LL,
    };
    static const int64_t errors[] = {
        0LL, PPM15_38H, -PPM15_38H, 2147483647LL, -2147483648LL + 1LL,
    };
    uint32_t i;
    uint32_t j;

    for (i = 0U; i < ARRAY_SIZE(truths); i++)
    {
        for (j = 0U; j < ARRAY_SIZE(errors); j++)
        {
            if ((truths[i] + errors[j]) < 0LL)
            {
                continue;  /* uptime is never negative */
            }
            zassert_equal(prv_extend(truths[i], errors[j]), truths[i],
                          "truth %lld, guess error %lld",
                          (long long)truths[i], (long long)errors[j]);
        }
    }
}

ZTEST(timebase, test_guess_beyond_half_a_wrap_picks_the_neighbour)
{
    /* Documents the limit: an error past 2^31 us lands one wrap off. */
    zassert_equal(prv_extend(10LL * WRAP_US, (WRAP_US / 2LL) + 1LL),
                  11LL * WRAP_US, "one wrap up");
}

ZTEST(timebase, test_from_local_is_identity_until_step_9)
{
    bool synced = true;

    zassert_equal(timebase_from_local(42LL, &synced), 42LL, "identity");
    zassert_false(synced, "not synced before step 9");
}

/* GET_TIME rate_ppb and slew_ppb (2027-01-01): none before the clock is
 * acquired; then the rate applied, about the two crystals' difference. */
ZTEST(timebase, test_status_rate_and_slew_in_ppb)
{
    const int64_t     t0 = 1798675200000000LL;
    const double      rate = 32.7e-6;
    timebase_status_t st;
    int64_t           t;
    uint32_t          i;

    timebase_status(0, &st);
    zassert_equal(st.rate_ppb, TIMEBASE_PPB_NONE);
    zassert_equal(st.slew_ppb, TIMEBASE_PPB_NONE);
    for (i = 0U; i < 5U; i++)
    {
        t = 20000000LL + ((int64_t)i * 1000000LL);
        timebase_beacon(t, t0 + t + (int64_t)llround((double)t * rate), 0U,
                        0x11C10F9AU, t, NULL);
    }
    timebase_status(t, &st);
    zassert_within(st.rate_ppb, 32700, 50, "rate %d ppb", st.rate_ppb);
    zassert_equal(st.slew_ppb, 0, "acquire steps onto the fit");
}
