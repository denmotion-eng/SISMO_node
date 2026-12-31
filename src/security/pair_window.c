/**
 * @file    pair_window.c
 * @brief   BLE pairing window (step 10a, docs/security.md 3).
 *
 * Times are uptime in ms, compared by difference so the 49-day wrap of a
 * u32 does not matter.
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#include "pair_window.h"

#define PW_MS_PER_S (1000U)

static int32_t prv_left_ms(const pair_window_t *pw, uint32_t now_ms)
{
    return (int32_t)(pw->until_ms - now_ms);
}

void pw_init(pair_window_t *pw, uint32_t now_ms, uint8_t bonds)
{
    pw->open     = false;
    pw->until_ms = 0U;
    if (bonds == 0U)
    {
        pw_open(pw, now_ms, (uint16_t)PW_BOOT_S);
    }
}

void pw_open(pair_window_t *pw, uint32_t now_ms, uint16_t window_s)
{
    if (window_s == 0U)
    {
        pw->open     = false;
        pw->until_ms = 0U;
    }
    else
    {
        pw->open     = true;
        pw->until_ms = now_ms + ((uint32_t)window_s * PW_MS_PER_S);
    }
}

bool pw_tick(pair_window_t *pw, uint32_t now_ms)
{
    bool closed = false;

    if (pw->open && (prv_left_ms(pw, now_ms) <= 0))
    {
        pw->open     = false;
        pw->until_ms = 0U;
        closed       = true;
    }
    return closed;
}

bool pw_is_open(const pair_window_t *pw, uint32_t now_ms)
{
    return pw->open && (prv_left_ms(pw, now_ms) > 0);
}

uint16_t pw_left_s(const pair_window_t *pw, uint32_t now_ms)
{
    int32_t  left;
    uint32_t s;

    if (!pw_is_open(pw, now_ms))
    {
        return 0U;
    }
    left = prv_left_ms(pw, now_ms);
    s    = ((uint32_t)left + (PW_MS_PER_S - 1U)) / PW_MS_PER_S;
    return (s > UINT16_MAX) ? (uint16_t)UINT16_MAX : (uint16_t)s;
}

pw_verdict_t pw_pairing(const pair_window_t *pw, uint32_t now_ms,
                        bool bonded, uint8_t bonds, uint8_t max)
{
    pw_verdict_t v = PW_ACCEPT;

    if (!pw_is_open(pw, now_ms))
    {
        v = PW_REFUSE_CLOSED;
    }
    else if (!bonded && (bonds >= max))
    {
        v = PW_REFUSE_FULL;
    }
    else
    {
        /* open, and room or pairing again */
    }
    return v;
}

bool pw_bonded(pair_window_t *pw, bool was_new)
{
    bool closed = false;

    if (was_new && pw->open)
    {
        pw->open     = false;
        pw->until_ms = 0U;
        closed       = true;
    }
    return closed;
}
