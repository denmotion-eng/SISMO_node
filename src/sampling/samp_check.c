/**
 * @file    samp_check.c
 * @brief   Check a drain's edge time against the predicted time.
 */

#include <stddef.h>

#include "samp_check.h"

void samp_check_drain(int64_t diff_ns, int64_t period_ns, bool overrun,
                      bool measured, samp_check_t *out)
{
    if (out == NULL)
    {
        return;
    }
    out->lost = 0U;
    out->step = false;
    if (period_ns <= 0)
    {
        return;
    }

    if ((overrun && (diff_ns > (period_ns / 2))) ||
        (diff_ns > ((3 * period_ns) / 2)))
    {
        out->lost = (uint32_t)((diff_ns + (period_ns / 2)) / period_ns);
    }
    else if ((!overrun) && measured && (diff_ns < -(period_ns / 2)))
    {
        out->step = true;
    }
    else
    {
        /* jitter: nothing to record */
    }
}

uint32_t samp_check_first_at(int64_t t_first_us, uint32_t period_ns,
                             uint32_t n, int64_t t_us)
{
    uint32_t i = 0U;

    while ((i < n) &&
           ((t_first_us + (((int64_t)i * (int64_t)period_ns) / 1000LL)) <
            t_us))
    {
        i++;
    }
    return i;
}
