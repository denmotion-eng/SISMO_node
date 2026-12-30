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

#include <stdbool.h>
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
    uint32_t      lost;         /**< Samples estimated lost (overruns)    */
    uint32_t      lost_events;  /**< Drains that reported a loss          */
    uint32_t      stale_edges;  /**< Edges captured during a drain        */
    uint32_t      time_steps;   /**< Edge time earlier than predicted     */
    int32_t       diff_min_us;  /**< Edge time minus predicted, minimum   */
    int32_t       diff_max_us;  /**< Edge time minus predicted, maximum   */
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

/**
 * Change rate and range while streaming (between sessions only). Done by
 * the sampling thread: streaming stops, the ADXL313 is reconfigured, the
 * timing state and statistics restart. No-op if nothing changes.
 *
 * @param rate_hz 1600 or 3200.
 * @param range   ADXL313 range code, 0-3.
 * @return 0 on success, -EINVAL, -EIO or -ETIMEDOUT.
 */
int32_t sampling_configure(uint16_t rate_hz, uint8_t range);

/** Read the ADXL313 IDs (self-test), done by the sampling thread. */
int32_t sampling_read_id(adxl313_id_t *id);

/**
 * Now, in local microseconds since boot, on the clock of the sample
 * timestamps (the HFXO timer): what GET_TIME reports. Any thread.
 * Before the timestamp timer runs, the uptime clock.
 */
int64_t sampling_local_us(void);

/**
 * A timer value latched within the last few minutes (a hardware capture),
 * in the same local microseconds as sampling_local_us().
 * @return false before the timestamp timer runs.
 */
bool sampling_local_from_timer(uint32_t timer, int64_t *local_us);

/** Largest number of samples in one chunk handed to the sink. */
#define SAMPLING_CHUNK_MAX  (24U)

/** A run of consecutive samples, as drained from the FIFO. */
typedef struct
{
    int64_t       t_first_us;   /**< Time of s[0], log time base           */
    uint32_t      lost_before;  /**< Samples lost just before s[0]         */
    bool          time_step;    /**< Time restarts at s[0] (GAP, 0 lost)   */
    uint32_t      period_ns;    /**< Measured sample period                */
    uint16_t      n;            /**< Samples in s[]                        */
    bool          synced;       /**< t_first_us is on the synced base      */
    adxl313_raw_t s[SAMPLING_CHUNK_MAX];
} sampling_chunk_t;

/**
 * Receives every chunk, in the sampling thread (highest priority): it must
 * not block. The recorder queues chunks for the flash thread.
 */
typedef void (*sampling_sink_t)(const sampling_chunk_t *chunk);

/** Set the sink (NULL: samples are counted, not passed on). */
void sampling_set_sink(sampling_sink_t sink);

/**
 * Set a second receiver of every chunk, called after the sink in the same
 * thread, with the same rule: it must not block. The live preview uses it
 * (plan step 8). NULL: none.
 */
void sampling_set_tap(sampling_sink_t tap);

/** Running configuration: nominal rate (Hz), range code, scale. */
uint16_t sampling_rate_hz(void);
uint8_t  sampling_range(void);
uint16_t sampling_lsb_per_g(void);

/** Copy the current counters (consistent snapshot). */
void sampling_stats_get(sampling_stats_t *stats);

/** Convert raw counts to mg with the running configuration. */
int32_t sampling_raw_to_mg(const adxl313_raw_t *raw, adxl313_mg_t *mg);

#ifdef __cplusplus
}
#endif

#endif /* SAMPLING_H */
