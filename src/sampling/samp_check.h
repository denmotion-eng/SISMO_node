/**
 * @file    samp_check.h
 * @brief   Check a drain's edge time against the predicted time: samples
 *          lost, or a time step back (no hardware, host-tested).
 */

#ifndef SAMP_CHECK_H
#define SAMP_CHECK_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** What the sample stream must record before a drain's first sample. */
typedef struct
{
    uint32_t lost;  /**< Samples lost just before the drain            */
    bool     step;  /**< Time steps back: restart the block (GAP, 0 lost) */
} samp_check_t;

/**
 * Compare the first sample time from the edge (or the overrun estimate)
 * with the time predicted by counting samples since the previous drain.
 *
 * - diff above 1.5 periods (0.5 periods after an overrun): samples lost,
 *   rounded to whole periods.
 * - diff below -0.5 periods with no overrun, once the period is measured:
 *   more samples were counted than time allows (a bad FIFO read). The
 *   edge time is kept and the block restarts there (SISMO-1 session 14,
 *   block 7). Before the period is measured, the prediction uses the
 *   nominal rate, about 3 % slow: after 17 samples it is already half a
 *   period late (-154 us measured at boot), so no step is reported.
 * - otherwise: timing jitter, nothing to record.
 *
 * @param diff_ns   Edge-based time minus predicted time, ns.
 * @param period_ns Measured sample period, ns (> 0).
 * @param overrun   INT_SOURCE OVERRUN was set for this drain.
 * @param measured  period_ns is measured from the edges, not nominal.
 * @param out       Result.
 */
void samp_check_drain(int64_t diff_ns, int64_t period_ns, bool overrun,
                      bool measured, samp_check_t *out);

/**
 * Index of a chunk's first sample timed at or after t_us (a scheduled
 * start, step R7). Sample i is timed t_first_us + (i * period_ns) / 1000,
 * as the recorder stores it.
 *
 * @param t_first_us Time of sample 0, us.
 * @param period_ns  Measured sample period, ns.
 * @param n          Samples in the chunk.
 * @param t_us       Start time, us.
 * @return 0..n; n when every sample is before t_us.
 */
uint32_t samp_check_first_at(int64_t t_first_us, uint32_t period_ns,
                             uint32_t n, int64_t t_us);

#ifdef __cplusplus
}
#endif

#endif /* SAMP_CHECK_H */
