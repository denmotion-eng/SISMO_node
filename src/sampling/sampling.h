/**
 * @file    sampling.h
 * @brief   ADXL313 FIFO streaming with INT1 watermark and hardware
 *          timestamps (step 5).
 *
 * The INT1 edge (FIFO watermark reached) is time-stamped by hardware
 * (ts_capture). The GPIO interrupt queues that time; a high-priority
 * thread drains the FIFO. The thread never touches flash or radio.
 *
 * Rate measurement: the INT1 edge rises when the FIFO holds exactly
 * `watermark` samples, after the previous drain took it below. So the
 * samples produced between edge 0 and edge N are exactly the samples
 * drained while handling edges 0..N-1, and the real rate is that count
 * divided by the edge time difference.
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#ifndef SAMPLING_H
#define SAMPLING_H

#include <stdint.h>

#include "adxl313.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Counters since the reference edge (the first INT1 edge). */
typedef struct
{
    uint32_t      edges;        /**< INT1 edges handled                   */
    uint64_t      samples;      /**< Samples drained in total             */
    uint64_t      rate_samples; /**< Samples between edge 0 and last edge */
    uint64_t      rate_span_us; /**< Edge 0 to last edge, HFXO timer (us) */
    uint64_t      rate_span_lf; /**< Same span, system clock cycles (LFXO)*/
    uint32_t      overruns;     /**< INT_SOURCE OVERRUN seen              */
    uint32_t      max_entries;  /**< Largest FIFO_STATUS entries seen     */
    uint32_t      queue_drops;  /**< Edge times lost (queue full)         */
    uint32_t      bus_errors;   /**< Driver calls that failed             */
    uint32_t      redrains;     /**< INT1 still high after a drain        */
    uint32_t      missed_edges; /**< INT1 found high with no edge queued  */
    adxl313_raw_t last;         /**< Most recent sample (raw counts)      */
} sampling_stats_t;

/**
 * Probe the ADXL313 (logs DEVID_0, DEVID_1, PARTID, REVID), configure it
 * (rate, range, full resolution, FIFO stream, watermark), start the
 * hardware timestamp and the sampling thread.
 *
 * @param odr   ADXL313_ODR_1600HZ or ADXL313_ODR_3200HZ.
 * @param range ADXL313 range code.
 * @return 0 on success, negative value otherwise.
 */
int32_t sampling_start(adxl313_odr_t odr, adxl313_range_t range);

/** Copy the current counters (consistent snapshot). */
void sampling_stats_get(sampling_stats_t *stats);

/** Convert raw counts to mg with the running configuration. */
int32_t sampling_raw_to_mg(const adxl313_raw_t *raw, adxl313_mg_t *mg);

#ifdef __cplusplus
}
#endif

#endif /* SAMPLING_H */
