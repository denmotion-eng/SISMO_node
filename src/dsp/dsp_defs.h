/**
 * @file    dsp_defs.h
 * @brief   Shared DSP constants and the supported preview rates.
 *
 * Header only, so the protocol layer can validate settings without
 * linking the DSP code.
 */

#ifndef DSP_DEFS_H
#define DSP_DEFS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DSP_AXES            (3U)       /**< x, y, z interleaved     */
#define DSP_FFT_N           (2048U)    /**< Spectrum window length  */
#define DSP_FFT_MAX_BINS    ((DSP_FFT_N / 2U) + 1U)

typedef enum
{
    DSP_OK            =  0,
    DSP_ERR_PARAM     = -1,   /**< Bad pointer, rate or axis        */
    DSP_ERR_NOT_READY = -2,   /**< No completed spectrum frame      */
    DSP_ERR_MATH      = -3    /**< CMSIS-DSP init refused           */
} dsp_status_t;

/** Sample rates the chain accepts as input (ADXL313 output rate). */
static inline bool dsp_input_rate_supported(uint32_t hz)
{
    return (hz == 1600U) || (hz == 3200U);
}

/** Decimated raw-preview rates, one stage-2 filter table each. */
static inline bool dsp_raw_rate_supported(uint32_t hz)
{
    return (hz == 100U) || (hz == 200U) || (hz == 400U);
}

#ifdef __cplusplus
}
#endif

#endif /* DSP_DEFS_H */
