/**
 * @file    tie_fit.c
 * @brief   LFXO-HFXO tie: line fit over the last pairs (step 9a). See
 *          tie_fit.h.
 *
 * The fit is on d = local - ctrl (us), which moves only by the rate
 * difference (tens of us over the window), against x = ctrl - x0, both
 * centred, in double: exact enough at any uptime (2^53 us is 285 years).
 * Called once a second; double is software on the M33, a few us.
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "tie_fit.h"

#define TIE_US_PER_S    (1000000.0)

double tie_ticks_to_us(int64_t ticks)
{
    /* 1e6 / 32768 = 15625 / 512: exact in double for any tick count. */
    return ((double)ticks * 15625.0) / 512.0;
}

void tie_init(tie_fit_t *t)
{
    if (t != NULL)
    {
        (void)memset(t, 0, sizeof(*t));
    }
}

static void prv_fit(tie_fit_t *t)
{
    double   sx  = 0.0;
    double   sy  = 0.0;
    double   sxx = 0.0;
    double   sxy = 0.0;
    double   ss  = 0.0;
    double   mx;
    double   my;
    double   den;
    uint32_t newest = (t->next + TIE_N - 1U) % TIE_N;
    uint32_t i;

    t->x0_us = tie_ticks_to_us(t->ticks[newest]);
    for (i = 0U; i < t->n; i++)
    {
        double xu = tie_ticks_to_us(t->ticks[i]);
        double x  = xu - t->x0_us;
        double y  = (double)t->local_us[i] - xu;

        sx += x;
        sy += y;
    }
    mx = sx / (double)t->n;
    my = sy / (double)t->n;
    for (i = 0U; i < t->n; i++)
    {
        double xu = tie_ticks_to_us(t->ticks[i]);
        double x  = (xu - t->x0_us) - mx;
        double y  = ((double)t->local_us[i] - xu) - my;

        sxx += x * x;
        sxy += x * y;
    }
    den  = sxx;
    t->b = (den > 0.0) ? (sxy / den) : 0.0;
    /* offset at x0: my + b * (0 - mx) */
    t->a_us = my - (t->b * mx);
    for (i = 0U; i < t->n; i++)
    {
        double xu = tie_ticks_to_us(t->ticks[i]);
        double x  = xu - t->x0_us;
        double r  = ((double)t->local_us[i] - xu) - (t->a_us + (t->b * x));

        ss += r * r;
    }
    t->rms_us = sqrt(ss / (double)t->n);
    t->ok     = (t->n >= TIE_MIN) && (den > 0.0);
}

void tie_add(tie_fit_t *t, int64_t ticks, int64_t local_us)
{
    uint32_t newest;

    if (t == NULL)
    {
        return;
    }
    if (t->n > 0U)
    {
        newest = (t->next + TIE_N - 1U) % TIE_N;
        if (ticks <= t->ticks[newest])
        {
            tie_init(t);
        }
    }
    t->ticks[t->next]    = ticks;
    t->local_us[t->next] = local_us;
    t->next              = (t->next + 1U) % TIE_N;
    if (t->n < TIE_N)
    {
        t->n++;
    }
    prv_fit(t);
}

bool tie_to_local(const tie_fit_t *t, uint64_t ctrl_us, int64_t *local_us)
{
    double x;
    double d;

    if ((t == NULL) || (local_us == NULL) || !t->ok)
    {
        return false;
    }
    x = (double)ctrl_us - t->x0_us;
    d = t->a_us + (t->b * x);
    *local_us = (int64_t)ctrl_us + (int64_t)llround(d);
    return true;
}
