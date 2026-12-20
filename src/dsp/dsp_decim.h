/**
 * @file    dsp_decim.h
 * @brief   Low-pass and decimate the 3 axes for the raw preview.
 *
 * Two FIR stages through 800 Hz (dsp_fir_tables.h): the low-pass always
 * runs before each decimation. Input and output are interleaved x, y, z
 * ADXL313 counts (int16); the filters run in float32.
 *
 * Not thread-safe: one thread owns a decimator.
 */

#ifndef DSP_DECIM_H
#define DSP_DECIM_H

#include <stddef.h>
#include <stdint.h>

#include "arm_math.h"
#include "dsp_defs.h"
#include "dsp_fir_tables.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Samples per axis entering stage 2 per block (at 800 Hz: 40 ms). */
#define DSP_DEC_MID_BLOCK      (32U)
#define DSP_DEC_IN_BLOCK_MAX   (DSP_DEC_MID_BLOCK * 4U)   /* 3200 Hz  */
#define DSP_DEC_OUT_BLOCK_MAX  (DSP_DEC_MID_BLOCK / 2U)   /* 400 Hz   */

typedef struct
{
    arm_fir_decimate_instance_f32 st1[DSP_AXES];
    arm_fir_decimate_instance_f32 st2[DSP_AXES];
    float32_t state1[DSP_AXES][DSP_FIR_STAGE1_MAX_TAPS +
                               DSP_DEC_IN_BLOCK_MAX - 1U];
    float32_t state2[DSP_AXES][DSP_FIR_STAGE2_MAX_TAPS +
                               DSP_DEC_MID_BLOCK - 1U];
    float32_t in[DSP_AXES][DSP_DEC_IN_BLOCK_MAX];
    float32_t mid[DSP_DEC_MID_BLOCK];
    float32_t out[DSP_DEC_OUT_BLOCK_MAX];
    uint16_t  in_rate_hz;
    uint16_t  out_rate_hz;
    uint16_t  block_in;      /**< Input samples per block             */
    uint16_t  block_out;     /**< Output samples per block            */
    uint16_t  fill;          /**< Input samples waiting in in[][]     */
    uint32_t  delay_us;      /**< Group delay of both stages          */
} dsp_dec_t;

/**
 * Set up for in_rate_hz (1600 or 3200) to out_rate_hz (100, 200, 400).
 * Clears the filter history.
 */
dsp_status_t dsp_dec_init(dsp_dec_t *dec, uint32_t in_rate_hz,
                          uint32_t out_rate_hz);

/**
 * Feed n samples (3n int16, x y z interleaved).
 *
 * Writes decimated samples to out (3 int16 each) after *n_out, which the
 * caller sets to 0 for an empty buffer; out_cap is its size in samples.
 * Stops before a block whose output would not fit.
 *
 * @return Input samples consumed (n unless out was full).
 */
size_t dsp_dec_push(dsp_dec_t *dec, const int16_t *xyz, size_t n,
                    int16_t *out, size_t out_cap, size_t *n_out);

/** Delay of the output behind the input, in microseconds. */
uint32_t dsp_dec_delay_us(const dsp_dec_t *dec);

#ifdef __cplusplus
}
#endif

#endif /* DSP_DECIM_H */
