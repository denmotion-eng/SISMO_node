/**
 * @file    tie_fit.h
 * @brief   Tie between the controller clock (LFXO, RTC0 mirror) and the
 *          sample clock (HFXO, TIMER2), step 9a, SISMO_receiver
 *          docs/clocks.md section 6 (a).
 *
 * Pairs come from hardware: an app RTC0 COMPARE event captures TIMER2
 * through DPPI, so each pair is (RTC tick, TIMER2 local us) at the same
 * instant. A line fit over the last TIE_N pairs maps any controller time
 * (an anchor point) onto local time:
 *     local_us = ctrl_us + a + b * (ctrl_us - x0)
 * with x0 the newest pair's controller time, a the offset there (us) and b
 * the rate of HFXO against LFXO (about 1e-5).
 *
 * Pure code (host-tested, tests/tie_fit).
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#ifndef TIE_FIT_H
#define TIE_FIT_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Pairs in the fit (one a second: a 16 s window, starting value). */
#define TIE_N           (16U)
/** Pairs needed before the fit is used. */
#define TIE_MIN         (4U)
/** RTC: 32768 ticks a second. */
#define TIE_RTC_HZ      (32768LL)

typedef struct
{
    int64_t  ticks[TIE_N];      /* RTC0 mirror, 64-bit tick count */
    int64_t  local_us[TIE_N];   /* TIMER2 local us at that tick   */
    uint32_t n;
    uint32_t next;
    bool     ok;                /* fit valid (n >= TIE_MIN)       */
    double   x0_us;             /* newest pair's controller time  */
    double   a_us;
    double   b;
    double   rms_us;            /* residual of the last fit       */
} tie_fit_t;

/** Empty. */
void tie_init(tie_fit_t *t);

/** Add a pair and refit. A pair whose tick is not after the newest one
 *  clears the fit first (the mirror restarted). */
void tie_add(tie_fit_t *t, int64_t ticks, int64_t local_us);

/** Controller time (us) of an RTC tick count. */
double tie_ticks_to_us(int64_t ticks);

/**
 * Map a controller time to local time.
 * @return false (local_us unchanged) while the fit is not valid.
 */
bool tie_to_local(const tie_fit_t *t, uint64_t ctrl_us, int64_t *local_us);

#ifdef __cplusplus
}
#endif

#endif /* TIE_FIT_H */
