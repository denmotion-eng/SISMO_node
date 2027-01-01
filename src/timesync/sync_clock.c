/**
 * @file    sync_clock.c
 * @brief   Node clock on the receiver's time (step 9c). See sync_clock.h.
 *
 * Doubles hold only small numbers: the fit works on d - d0 and t - x0, the
 * clock on its offset's fraction and t - l0; the large parts (UTC us, about
 * 2^51) stay in int64.
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "sync_clock.h"

#define SC_US_PER_S     (1000000.0)

/* ---- Fit ---------------------------------------------------------------- */

void sf_init(sync_fit_t *f)
{
    if (f != NULL)
    {
        (void)memset(f, 0, sizeof(*f));
    }
}

static void prv_fit(sync_fit_t *f)
{
    double   sx  = 0.0;
    double   sy  = 0.0;
    double   sxx = 0.0;
    double   sxy = 0.0;
    double   ss  = 0.0;
    double   mx;
    double   my;
    uint32_t newest = (f->next + SF_N - 1U) % SF_N;
    uint32_t i;

    f->x0_us = f->local_us[newest];
    f->d0_us = f->d_us[newest];
    for (i = 0U; i < f->n; i++)
    {
        sx += (double)(f->local_us[i] - f->x0_us);
        sy += (double)(f->d_us[i] - f->d0_us);
    }
    mx = sx / (double)f->n;
    my = sy / (double)f->n;
    for (i = 0U; i < f->n; i++)
    {
        double x = (double)(f->local_us[i] - f->x0_us) - mx;
        double y = (double)(f->d_us[i] - f->d0_us) - my;

        sxx += x * x;
        sxy += x * y;
    }
    f->ok = (f->n >= 2U) && (sxx > 0.0);
    f->b  = f->ok ? (sxy / sxx) : 0.0;
    f->a_us = my - (f->b * mx);
    for (i = 0U; i < f->n; i++)
    {
        double x = (double)(f->local_us[i] - f->x0_us);
        double r = (double)(f->d_us[i] - f->d0_us) - (f->a_us + (f->b * x));

        ss += r * r;
    }
    f->rms_us = sqrt(ss / (double)f->n);
    if (f->ok)
    {
        f->rates[f->rate_next] = f->b;
        f->rate_next = (f->rate_next + 1U) % SF_RATE_N;
        if (f->rate_n < SF_RATE_N)
        {
            f->rate_n++;
        }
    }
}

bool sf_add(sync_fit_t *f, int64_t local_us, int64_t central_us,
            uint8_t epoch, uint32_t boot_id)
{
    bool     restart = false;
    uint32_t newest;

    if (f == NULL)
    {
        return false;
    }
    if (f->have_id && ((f->boot_id != boot_id) || (f->epoch != epoch)))
    {
        restart = true;
    }
    else if (f->n > 0U)
    {
        newest = (f->next + SF_N - 1U) % SF_N;
        if ((local_us <= f->local_us[newest]) ||
            ((local_us - f->local_us[newest]) > SF_GAP_US))
        {
            restart = true;
        }
    }
    else
    {
        /* first pair */
    }
    if (restart)
    {
        sf_init(f);
    }
    f->have_id            = true;
    f->boot_id            = boot_id;
    f->epoch              = epoch;
    f->local_us[f->next]  = local_us;
    f->d_us[f->next]      = central_us - local_us;
    f->next               = (f->next + 1U) % SF_N;
    if (f->n < SF_N)
    {
        f->n++;
    }
    prv_fit(f);
    return restart;
}

double sf_rate_spread(const sync_fit_t *f)
{
    double   lo;
    double   hi;
    uint32_t i;

    if ((f == NULL) || (f->rate_n < SF_RATE_N))
    {
        return 1.0;
    }
    lo = f->rates[0];
    hi = f->rates[0];
    for (i = 1U; i < SF_RATE_N; i++)
    {
        lo = fmin(lo, f->rates[i]);
        hi = fmax(hi, f->rates[i]);
    }
    return hi - lo;
}

/* ---- Clock -------------------------------------------------------------- */

void sc_init(sync_clock_t *c)
{
    if (c != NULL)
    {
        (void)memset(c, 0, sizeof(*c));
    }
}

/* Move l0 to now, keeping the offset continuous. */
static void prv_rebase(sync_clock_t *c, int64_t now_us)
{
    double off = c->frac_us + (c->r * (double)(now_us - c->l0_us));
    double fl  = floor(off);

    c->base_us += (int64_t)fl;
    c->frac_us  = off - fl;
    c->l0_us    = now_us;
}

/* Fit offset minus clock offset at now_us; the clock rebased to now_us. */
static double prv_error(const sync_clock_t *c, const sync_fit_t *f,
                        int64_t now_us)
{
    double fit = f->a_us + (f->b * (double)(now_us - f->x0_us));

    return (double)(f->d0_us - c->base_us) + (fit - c->frac_us);
}

static void prv_step(sync_clock_t *c, const sync_fit_t *f, int64_t now_us)
{
    double err = 0.0;

    if (c->have_model)
    {
        prv_rebase(c, now_us);
        err = prv_error(c, f, now_us);
    }
    c->base_us    = f->d0_us;
    c->frac_us    = f->a_us + (f->b * (double)(now_us - f->x0_us));
    c->l0_us      = now_us;
    c->r          = f->b;
    prv_rebase(c, now_us);  /* normalise frac to [0, 1) */
    c->have_prev  = false;  /* a step: no continuity to keep */
    c->have_model = true;
    c->boot_id    = f->boot_id;
    c->epoch      = f->epoch;
    c->last_err_us = err;
    c->last_slew   = 0.0;   /* the clock is on the fit */
}

static double prv_slew(sync_clock_t *c, const sync_fit_t *f, int64_t now_us)
{
    double err;
    double corr;

    c->have_prev = true;
    c->p_base_us = c->base_us;
    c->p_frac_us = c->frac_us;
    c->p_l0_us   = c->l0_us;
    c->p_r       = c->r;
    prv_rebase(c, now_us);
    err  = prv_error(c, f, now_us);
    corr = err / (SC_TRACK_TAU_S * SC_US_PER_S);
    if (corr > SC_SLEW_MAX)
    {
        corr = SC_SLEW_MAX;
    }
    else if (corr < -SC_SLEW_MAX)
    {
        corr = -SC_SLEW_MAX;
    }
    else
    {
        /* within the cap */
    }
    c->r           = f->b + corr;
    c->last_err_us = err;
    c->last_slew   = corr;
    return err;
}

static bool prv_timed_out(const sync_clock_t *c, int64_t now_us)
{
    return !c->have_beacon ||
           ((now_us - c->last_beacon_us) > SC_LOCK_TIMEOUT_US);
}

sc_result_t sc_beacon(sync_clock_t *c, const sync_fit_t *f, int64_t now_us)
{
    sc_result_t res = SC_RES_FILLING;
    bool        same;
    bool        usable;
    bool        keep;
    double      err = 0.0;

    if ((c == NULL) || (f == NULL))
    {
        return SC_RES_FILLING;
    }
    same   = c->have_model && (c->boot_id == f->boot_id) &&
             (c->epoch == f->epoch);
    usable = f->ok && (f->n >= SC_ACQUIRE_N);
    c->have_pairs = true;
    if (c->locked && prv_timed_out(c, now_us))
    {
        c->locked = false;
    }

    if (c->recording)
    {
        /* A session keeps its base: no step, no lock, no new receiver. */
        if (!c->session_synced || !same)
        {
            return SC_RES_MEASURED;
        }
        if (!usable)
        {
            return SC_RES_FILLING;
        }
        (void)prv_slew(c, f, now_us);
        c->have_beacon    = true;
        c->last_beacon_us = now_us;
        return SC_RES_SLEW;
    }

    if (c->have_model && !same)
    {
        c->have_model  = false;
        c->locked      = false;
        c->have_beacon = false;
        res            = SC_RES_DROPPED;
    }
    if (!usable)
    {
        return res;
    }
    if (c->locked)
    {
        err = prv_slew(c, f, now_us);
        res = SC_RES_SLEW;
    }
    else
    {
        prv_step(c, f, now_us);  /* clock on the fit: error 0 */
        res = SC_RES_STEP;
    }
    c->have_beacon    = true;
    c->last_beacon_us = now_us;
    /* Hysteresis: the rate must hold still to gain the lock, not to keep
     * it (a receiver still steering its rate made the lock flap, bench 9c
     * 2026-12-30); track follows a moving rate. */
    keep = (f->rms_us < SC_LOCK_RMS_US) && (fabs(err) < SC_LOCK_RMS_US);
    c->locked = c->locked ? keep
                          : (keep && (f->n == SF_N) &&
                             (sf_rate_spread(f) < SC_LOCK_RATE_SPREAD));
    return res;
}

int64_t sc_to_central(sync_clock_t *c, int64_t local_us, bool *synced)
{
    bool    on = false;
    int64_t t  = local_us;
    double  off;

    if (c != NULL)
    {
        on = c->have_model && (!c->recording || c->session_synced);
        if (on)
        {
            if (c->recording && c->have_beacon &&
                ((local_us - c->last_beacon_us) > SC_DEGRADED_US))
            {
                c->degraded = true;
            }
            if (c->have_prev && (local_us < c->l0_us))
            {
                off = c->p_frac_us +
                      (c->p_r * (double)(local_us - c->p_l0_us));
                t   = local_us + c->p_base_us + (int64_t)llround(off);
            }
            else
            {
                off = c->frac_us + (c->r * (double)(local_us - c->l0_us));
                t   = local_us + c->base_us + (int64_t)llround(off);
            }
        }
    }
    if (synced != NULL)
    {
        *synced = on;
    }
    return t;
}

void sc_session(sync_clock_t *c, bool recording, bool synced)
{
    if (c != NULL)
    {
        c->recording      = recording;
        c->session_synced = recording && synced && c->have_model;
        c->degraded       = false;
    }
}

uint8_t sc_state(const sync_clock_t *c, int64_t now_us)
{
    uint8_t st = SC_STATE_NONE;

    if (c == NULL)
    {
        return SC_STATE_NONE;
    }
    if (c->locked && !prv_timed_out(c, now_us))
    {
        st = SC_STATE_LOCKED;
    }
    else if (c->have_model || c->have_pairs)
    {
        st = SC_STATE_ACQUIRING;
    }
    else
    {
        /* none */
    }
    return st;
}

bool sc_degraded(const sync_clock_t *c)
{
    return (c != NULL) && c->recording && c->session_synced && c->degraded;
}
