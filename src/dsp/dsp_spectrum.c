/**
 * @file    dsp_spectrum.c
 * @brief   Windowed real FFT per axis and magnitude encoding.
 */

#include <math.h>
#include <string.h>

#include "dsp_spectrum.h"

#define DSP_US_PER_S      (1000000LL)
#define DSP_MG_PER_G      (1000.0f)
#define DSP_TWO_PI        (6.283185307179586)
#define DSP_LIN_PER_MG    (10.0f)      /* 0.1 mg units             */
#define DSP_LOG_FLOOR_MG  (0.01f)
#define DSP_LOG_PER_DEC   (40.0f)      /* 20 dB / 0.5 dB per step  */

dsp_status_t dsp_spec_init(dsp_spec_t *s, uint32_t rate_hz,
                           uint32_t lsb_per_g)
{
    double   sum = 0.0;
    double   w;
    uint32_t i;

    if ((s == NULL) || !dsp_input_rate_supported(rate_hz) ||
        (lsb_per_g == 0U))
    {
        return DSP_ERR_PARAM;
    }
    (void)memset(s, 0, sizeof(*s));
    if (arm_rfft_fast_init_f32(&s->rfft, (uint16_t)DSP_FFT_N) !=
        ARM_MATH_SUCCESS)
    {
        return DSP_ERR_MATH;
    }

    /* Symmetric Hann, as numpy.hanning(N) in SISMO_web. */
    for (i = 0U; i < DSP_FFT_N; i++)
    {
        w = 0.5 - (0.5 * cos((DSP_TWO_PI * (double)i) /
                             (double)(DSP_FFT_N - 1U)));
        s->window[i] = (float32_t)w;
        sum += w;
    }
    s->scale      = (float32_t)(2.0 / sum);
    s->mg_per_lsb = DSP_MG_PER_G / (float32_t)lsb_per_g;
    s->rate_hz    = (uint16_t)rate_hz;
    return DSP_OK;
}

void dsp_spec_push(dsp_spec_t *s, const int16_t *xyz, size_t n,
                   int64_t t_first_us)
{
    size_t   i;
    uint32_t a;
    int16_t *dst;

    if ((s == NULL) || (xyz == NULL) || (s->rate_hz == 0U))
    {
        return;
    }
    for (i = 0U; i < n; i++)
    {
        if (s->fill == 0U)
        {
            s->info[s->filling].t_us = t_first_us +
                (((int64_t)i * DSP_US_PER_S) / (int64_t)s->rate_hz);
        }
        dst = &s->buf[s->filling][(uint32_t)s->fill * DSP_AXES];
        for (a = 0U; a < DSP_AXES; a++)
        {
            dst[a] = xyz[(i * DSP_AXES) + a];
        }
        s->fill++;
        if (s->fill == DSP_FFT_N)
        {
            s->fill = 0U;
            s->info[s->filling].frame = s->frames;
            s->frames++;
            if (s->ready_valid)
            {
                s->overruns++;      /* Reuse the filling buffer. */
            }
            else
            {
                s->ready       = s->filling;
                s->ready_valid = true;
                s->filling     = (uint8_t)(1U - s->filling);
            }
        }
    }
}

bool dsp_spec_ready(const dsp_spec_t *s, dsp_frame_info_t *info)
{
    if ((s == NULL) || !s->ready_valid)
    {
        return false;
    }
    if (info != NULL)
    {
        *info = s->info[s->ready];
    }
    return true;
}

dsp_status_t dsp_spec_compute(dsp_spec_t *s, uint32_t axis,
                              float32_t *mag_mg, uint32_t n_bins)
{
    const int16_t *src;
    float32_t      mean;
    float32_t      re;
    float32_t      im;
    int32_t        acc = 0;
    uint32_t       i;

    if ((s == NULL) || (mag_mg == NULL) || (axis >= DSP_AXES) ||
        (n_bins == 0U) || (n_bins > DSP_FFT_MAX_BINS))
    {
        return DSP_ERR_PARAM;
    }
    if (!s->ready_valid)
    {
        return DSP_ERR_NOT_READY;
    }

    src = s->buf[s->ready];
    for (i = 0U; i < DSP_FFT_N; i++)
    {
        acc += (int32_t)src[(i * DSP_AXES) + axis];
    }
    mean = (float32_t)acc / (float32_t)DSP_FFT_N;
    for (i = 0U; i < DSP_FFT_N; i++)
    {
        s->work[i] = ((float32_t)src[(i * DSP_AXES) + axis] - mean) *
                     s->mg_per_lsb * s->window[i];
    }

    /* Output packed as [X0.re, X(N/2).re, X1.re, X1.im, ...]. */
    arm_rfft_fast_f32(&s->rfft, s->work, s->spec, 0U);

    for (i = 0U; i < n_bins; i++)
    {
        if (i == 0U)
        {
            mag_mg[i] = fabsf(s->spec[0]) * s->scale;
        }
        else if (i == (DSP_FFT_N / 2U))
        {
            mag_mg[i] = fabsf(s->spec[1]) * s->scale;
        }
        else
        {
            re = s->spec[2U * i];
            im = s->spec[(2U * i) + 1U];
            mag_mg[i] = sqrtf((re * re) + (im * im)) * s->scale;
        }
    }
    return DSP_OK;
}

void dsp_spec_release(dsp_spec_t *s)
{
    if (s != NULL)
    {
        s->ready_valid = false;
    }
}

uint32_t dsp_band_bins(uint32_t rate_hz, uint32_t max_hz)
{
    uint32_t bins;

    if (rate_hz == 0U)
    {
        return 0U;
    }
    bins = ((max_hz * DSP_FFT_N) / rate_hz) + 1U;
    return (bins > DSP_FFT_MAX_BINS) ? DSP_FFT_MAX_BINS : bins;
}

uint16_t dsp_mag_lin(float32_t mg)
{
    float32_t v = (mg * DSP_LIN_PER_MG) + 0.5f;

    if (!(v > 0.0f))
    {
        return 0U;             /* Also catches NaN. */
    }
    if (v >= 65535.0f)
    {
        return UINT16_MAX;
    }
    return (uint16_t)v;
}

uint8_t dsp_mag_log(float32_t mg)
{
    float32_t v;

    if (!(mg > DSP_LOG_FLOOR_MG))
    {
        return 0U;
    }
    v = (DSP_LOG_PER_DEC * log10f(mg / DSP_LOG_FLOOR_MG)) + 0.5f;
    if (v >= 255.0f)
    {
        return UINT8_MAX;
    }
    return (uint8_t)v;
}
