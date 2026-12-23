/**
 * @file    preview_engine.h
 * @brief   Live preview events (docs/protocol.md 5.7): turns sample chunks
 *          into PREVIEW_FFT or PREVIEW_RAW frames sized for the transport.
 *
 * Hardware free, so it runs on native_sim: the firmware feeds it from the
 * sampling tap in a low-priority thread (preview.c) and sends the frames
 * as BLE notifications.
 *
 * - FFT mode: 2048-point spectrum per axis (dsp_spectrum), bins 0 to
 *   fft_max_hz, split into several events when one frame is too small.
 * - Raw mode: low-pass + decimation (dsp_decim) to raw_rate_hz, sent in
 *   events of up to PV_RAW_EVENT_MAX samples.
 * - Every event carries the measured rate (rate_mhz, RD-5), from the
 *   period the sampling thread measures on the INT1 timestamps.
 *
 * Not thread-safe: one thread owns an engine.
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#ifndef PREVIEW_ENGINE_H
#define PREVIEW_ENGINE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dsp_decim.h"
#include "dsp_spectrum.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Preview modes (SET_PREVIEW). */
#define PV_MODE_OFF         (0U)
#define PV_MODE_FFT         (1U)
#define PV_MODE_RAW         (2U)

/** Largest frame the engine builds (BLE: ATT MTU 498 - 3). */
#define PV_FRAME_MAX        (495U)

/** Common event header after the status byte (protocol.md 5.7). */
#define PV_HDR_LEN          (19U)
/** PREVIEW_FFT fields after the header: n_fft, first_bin, n_bins, scale. */
#define PV_FFT_HDR_LEN      (7U)
/** PREVIEW_RAW fields after the header: lsb_per_g, n. */
#define PV_RAW_HDR_LEN      (4U)

/** Raw samples per event, at most (0.2 s at 200 Hz). */
#define PV_RAW_EVENT_MAX    (40U)

/** Axis field of PREVIEW_RAW: all three, interleaved. */
#define PV_AXIS_ALL         (3U)

typedef struct
{
    uint8_t  mode;          /**< PV_MODE_*                               */
    uint8_t  axes;          /**< FFT: bit 0 x, 1 y, 2 z                  */
    uint16_t fft_max_hz;    /**< FFT band upper edge, 1-200              */
    uint8_t  fft_scale;     /**< 0 linear (u16, 0.1 mg), 1 log (u8)      */
    uint16_t raw_rate_hz;   /**< 100, 200 or 400                         */
} pv_config_t;

/**
 * Sends one finished frame. Returns true if it was taken; a refused frame
 * is counted in dropped and not retried (the next one replaces it).
 */
typedef bool (*pv_emit_t)(void *ctx, const uint8_t *frame, size_t len);

typedef struct
{
    pv_config_t cfg;
    uint16_t    rate_hz;      /**< Nominal input rate, 1600 or 3200       */
    uint16_t    lsb_per_g;
    bool        ready;        /**< pv_init succeeded                      */
    uint8_t     seq;          /**< Event stream counter                   */
    uint32_t    frame_no;     /**< Header frame: FFT windows, raw events  */

    dsp_spec_t  spec;
    dsp_dec_t   dec;

    /* Raw mode: decimated samples waiting for an event. */
    int16_t     raw[PV_RAW_EVENT_MAX * DSP_AXES];
    uint16_t    raw_n;
    uint32_t    dec_factor;   /**< Input samples per output sample        */
    uint64_t    in_idx;       /**< Input samples since the reset          */
    uint64_t    out_idx;      /**< Output samples since the reset         */
    uint64_t    base_idx;     /**< Input index of the last chunk start    */
    int64_t     base_us;      /**< Its time                               */
    uint32_t    period_ns;    /**< Measured period, last chunk            */
    int64_t     raw_t0_us;    /**< Time of raw[0]                         */

    float32_t   mag[DSP_FFT_MAX_BINS];
    uint8_t     frame[PV_FRAME_MAX];

    uint32_t    emitted;      /**< Frames taken by emit                   */
    uint32_t    dropped;      /**< Frames refused by emit                 */
    uint32_t    resets;       /**< Gaps that restarted the chain          */
} pv_engine_t;

/**
 * Set up for a configuration and an input rate (1600 or 3200 Hz).
 * @return 0, or -1 for an unsupported rate or setting (engine idle).
 */
int32_t pv_init(pv_engine_t *pv, const pv_config_t *cfg, uint16_t rate_hz,
                uint16_t lsb_per_g);

/** Restart the windows and filters (after a gap), keep the counters. */
void pv_reset(pv_engine_t *pv);

/**
 * Feed n samples (x y z int16 interleaved), first one at t_first_us,
 * measured period period_ns (0: unknown, the nominal rate is used).
 * Completed events are built for frames of at most max_frame bytes and
 * handed to emit. gap = samples were lost just before this chunk.
 */
void pv_push(pv_engine_t *pv, const int16_t *xyz, size_t n,
             int64_t t_first_us, uint32_t period_ns, bool gap,
             size_t max_frame, pv_emit_t emit, void *ctx);

/** Measured rate in mHz from a period in ns (0 if unknown). */
uint32_t pv_rate_mhz(uint32_t period_ns);

/** FFT bins that fit in one event of max_frame bytes. */
uint32_t pv_fft_bins_per_event(size_t max_frame, uint8_t scale);

/** Raw samples per event for max_frame bytes (<= PV_RAW_EVENT_MAX). */
uint32_t pv_raw_per_event(size_t max_frame);

#ifdef __cplusplus
}
#endif

#endif /* PREVIEW_ENGINE_H */
