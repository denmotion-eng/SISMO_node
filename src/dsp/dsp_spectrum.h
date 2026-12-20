/**
 * @file    dsp_spectrum.h
 * @brief   2048-point spectrum per axis for the FFT preview
 *          (docs/protocol.md 5.7, PREVIEW_FFT).
 *
 * Same computation as SISMO_web's mag_mg: mean removed, symmetric Hann
 * window, magnitude 2 x |X_k| / sum(window), in mg. A sine of amplitude
 * A mg on bin k reads A.
 *
 * Windows do not overlap: one frame per 2048 samples per axis. Frames
 * are double-buffered: one fills while the other waits to be computed.
 * Single producer (dsp_spec_push) and single consumer (get / compute /
 * release); the firmware adds the thread synchronisation.
 */

#ifndef DSP_SPECTRUM_H
#define DSP_SPECTRUM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "arm_math.h"
#include "dsp_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

/** A completed window. */
typedef struct
{
    uint32_t frame;      /**< Counts every window, dropped ones too   */
    int64_t  t_us;       /**< Time of the window's first sample       */
} dsp_frame_info_t;

typedef struct
{
    arm_rfft_fast_instance_f32 rfft;
    int16_t   buf[2][DSP_FFT_N * DSP_AXES];   /**< Raw counts, x y z  */
    float32_t window[DSP_FFT_N];
    float32_t work[DSP_FFT_N];
    float32_t spec[DSP_FFT_N];
    dsp_frame_info_t info[2];
    float32_t mg_per_lsb;
    float32_t scale;         /**< 2 / sum(window)                      */
    uint16_t  rate_hz;
    uint16_t  fill;          /**< Samples in the filling buffer        */
    uint8_t   filling;       /**< Index of the filling buffer          */
    uint8_t   ready;         /**< Index of the completed buffer        */
    bool      ready_valid;
    uint32_t  frames;        /**< Windows completed                    */
    uint32_t  overruns;      /**< Windows dropped: consumer too slow   */
} dsp_spec_t;

/** Set up for rate_hz (1600 or 3200) and the range's lsb_per_g. */
dsp_status_t dsp_spec_init(dsp_spec_t *s, uint32_t rate_hz,
                           uint32_t lsb_per_g);

/**
 * Feed n samples (3n int16, x y z interleaved); t_first_us is the time of
 * the first one. A window completed while the previous one is still
 * waiting is dropped and counted in overruns.
 */
void dsp_spec_push(dsp_spec_t *s, const int16_t *xyz, size_t n,
                   int64_t t_first_us);

/** True when a completed window waits; fills info if not NULL. */
bool dsp_spec_ready(const dsp_spec_t *s, dsp_frame_info_t *info);

/**
 * Magnitudes in mg of bins 0 .. n_bins-1 of one axis (0 x, 1 y, 2 z) of
 * the waiting window. Can be called for each axis before release.
 */
dsp_status_t dsp_spec_compute(dsp_spec_t *s, uint32_t axis,
                              float32_t *mag_mg, uint32_t n_bins);

/** Free the waiting window for the next one. */
void dsp_spec_release(dsp_spec_t *s);

/** Bins 0 .. max_hz at rate_hz: 129 at 3200 Hz, 257 at 1600 Hz. */
uint32_t dsp_band_bins(uint32_t rate_hz, uint32_t max_hz);

/** Linear encoding: u16 in 0.1 mg, saturated. */
uint16_t dsp_mag_lin(float32_t mg);

/** Log encoding: u8 in 0.5 dB steps from 0.01 mg (0 at or below). */
uint8_t dsp_mag_log(float32_t mg);

#ifdef __cplusplus
}
#endif

#endif /* DSP_SPECTRUM_H */
