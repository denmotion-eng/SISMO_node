/**
 * @file    test_pair_window.c
 * @brief   BLE pairing window (pair_window.c), step 10a, docs/security.md 3.
 */

#include <stdint.h>

#include <zephyr/ztest.h>

#include "pair_window.h"

#define MAX_BONDS (3U)

ZTEST_SUITE(pair_window, NULL, NULL, NULL, NULL, NULL);

ZTEST(pair_window, test_boot_window_only_without_bonds)
{
    pair_window_t pw;

    pw_init(&pw, 1000U, 0U);
    zassert_true(pw_is_open(&pw, 1000U));
    zassert_equal(pw_left_s(&pw, 1000U), PW_BOOT_S);
    zassert_true(pw_is_open(&pw, 1000U + (PW_BOOT_S * 1000U) - 1U));
    zassert_false(pw_tick(&pw, 1000U + (PW_BOOT_S * 1000U) - 1U));
    zassert_true(pw_tick(&pw, 1000U + (PW_BOOT_S * 1000U)), "closes on time");
    zassert_false(pw_is_open(&pw, 1000U + (PW_BOOT_S * 1000U)));
    zassert_false(pw_tick(&pw, 1000U + (PW_BOOT_S * 1000U) + 5U), "once");

    pw_init(&pw, 1000U, 1U);
    zassert_false(pw_is_open(&pw, 1000U), "a bonded node boots closed");
    zassert_equal(pw_left_s(&pw, 1000U), 0U);
}

ZTEST(pair_window, test_open_close_and_rounding)
{
    pair_window_t pw;

    pw_init(&pw, 0U, 2U);
    pw_open(&pw, 5000U, 120U);
    zassert_true(pw_is_open(&pw, 5000U));
    zassert_equal(pw_left_s(&pw, 5000U), 120U);
    zassert_equal(pw_left_s(&pw, 5001U), 120U, "rounded up");
    zassert_equal(pw_left_s(&pw, 124000U), 1U);
    pw_open(&pw, 10000U, 30U);  /* replaces the time left */
    zassert_equal(pw_left_s(&pw, 10000U), 30U);
    pw_open(&pw, 11000U, 0U);
    zassert_false(pw_is_open(&pw, 11000U), "0 closes");
    zassert_false(pw_tick(&pw, 11000U), "closed by command, not by time");
}

ZTEST(pair_window, test_uptime_wrap)
{
    pair_window_t pw;
    uint32_t      t0 = UINT32_MAX - 10000U;

    pw_init(&pw, t0, 1U);
    pw_open(&pw, t0, 60U);
    zassert_true(pw_is_open(&pw, t0 + 30000U), "across the u32 wrap");
    zassert_equal(pw_left_s(&pw, t0 + 30000U), 30U);
    zassert_true(pw_tick(&pw, t0 + 60000U));
}

ZTEST(pair_window, test_pairing_verdicts)
{
    pair_window_t pw;

    pw_init(&pw, 0U, 1U);
    zassert_equal(pw_pairing(&pw, 0U, false, 1U, MAX_BONDS), PW_REFUSE_CLOSED);
    zassert_equal(pw_pairing(&pw, 0U, true, 1U, MAX_BONDS), PW_REFUSE_CLOSED,
                  "a bonded central cannot pair again outside the window");
    pw_open(&pw, 0U, 120U);
    zassert_equal(pw_pairing(&pw, 10U, false, 1U, MAX_BONDS), PW_ACCEPT);
    zassert_equal(pw_pairing(&pw, 10U, false, 3U, MAX_BONDS), PW_REFUSE_FULL);
    zassert_equal(pw_pairing(&pw, 10U, true, 3U, MAX_BONDS), PW_ACCEPT,
                  "pairing again needs no free slot");
    zassert_equal(pw_pairing(&pw, 120000U, false, 1U, MAX_BONDS),
                  PW_REFUSE_CLOSED, "time up");
}

ZTEST(pair_window, test_a_new_bond_closes_the_window)
{
    pair_window_t pw;

    pw_init(&pw, 0U, 0U);
    zassert_false(pw_bonded(&pw, false), "pairing again keeps it open");
    zassert_true(pw_is_open(&pw, 1000U));
    zassert_true(pw_bonded(&pw, true));
    zassert_false(pw_is_open(&pw, 1000U));
    zassert_false(pw_bonded(&pw, true), "already closed");
}
