/**
 * @file    test_anchor_ring.c
 * @brief   Recent anchors by event counter (anchor_ring.c), step 9b.
 */

#include <stdint.h>

#include <zephyr/ztest.h>

#include "anchor_ring.h"

#define IVL_US  (30000ULL)

static anchor_ring_t s_r;

static void prv_fill(uint16_t first, uint32_t n, uint64_t t0)
{
    uint32_t i;

    for (i = 0U; i < n; i++)
    {
        anchor_ring_add(&s_r, (uint16_t)(first + i), t0 + (i * IVL_US));
    }
}

ZTEST(anchor_ring, test_empty)
{
    uint64_t a = 7U;

    anchor_ring_init(&s_r);
    zassert_false(anchor_ring_find(&s_r, 0U, &a));
    zassert_equal(a, 7U);
}

ZTEST(anchor_ring, test_find_recent_and_drop_old)
{
    uint64_t a = 0U;

    anchor_ring_init(&s_r);
    prv_fill(1000U, ANCHOR_RING_N + 10U, 5000000ULL);
    /* newest */
    zassert_true(anchor_ring_find(&s_r, (uint16_t)(1000U + ANCHOR_RING_N + 9U),
                                  &a));
    zassert_equal(a, 5000000ULL + ((ANCHOR_RING_N + 9U) * IVL_US));
    /* oldest kept */
    zassert_true(anchor_ring_find(&s_r, 1010U, &a));
    zassert_equal(a, 5000000ULL + (10U * IVL_US));
    /* overwritten */
    zassert_false(anchor_ring_find(&s_r, 1009U, &a));
}

/* The 16-bit counter wraps: 65535 then 0. */
ZTEST(anchor_ring, test_counter_wrap)
{
    uint64_t a = 0U;

    anchor_ring_init(&s_r);
    prv_fill(65530U, 12U, 0U);
    zassert_true(anchor_ring_find(&s_r, 65535U, &a));
    zassert_equal(a, 5U * IVL_US);
    zassert_true(anchor_ring_find(&s_r, 0U, &a));
    zassert_equal(a, 6U * IVL_US);
    zassert_true(anchor_ring_find(&s_r, 5U, &a));
    zassert_equal(a, 11U * IVL_US);
}

/* Events without a report are missing; the others are still found. */
ZTEST(anchor_ring, test_gaps)
{
    uint64_t a = 0U;

    anchor_ring_init(&s_r);
    anchor_ring_add(&s_r, 10U, 100U);
    anchor_ring_add(&s_r, 12U, 160U);
    zassert_false(anchor_ring_find(&s_r, 11U, &a));
    zassert_true(anchor_ring_find(&s_r, 12U, &a));
    zassert_equal(a, 160U);
}

/* After a reconnection the counter restarts: init clears the old link. */
ZTEST(anchor_ring, test_init_clears)
{
    uint64_t a = 0U;

    anchor_ring_init(&s_r);
    prv_fill(0U, 50U, 0U);
    anchor_ring_init(&s_r);
    zassert_false(anchor_ring_find(&s_r, 3U, &a));
}

ZTEST_SUITE(anchor_ring, NULL, NULL, NULL, NULL, NULL);
