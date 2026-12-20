/**
 * @file    dsp_decim.c
 * @brief   Two-stage FIR decimation for the raw preview.
 */

#include <string.h>

#include "dsp_decim.h"

#define DSP_US_PER_S   (1000000ULL)

/* ---- Private helpers --------------------------------------------------- */

static const dsp_fir_t *prv_find(const dsp_fir_t *tab, uint32_t count,
                                 uint32_t fs_in, uint32_t factor)
{
    uint32_t i;

    for (i = 0U; i < count; i++)
    {
        if ((tab[i].fs_in_hz == fs_in) && (tab[i].factor == factor))
        {
            return &tab[i];
        }
    }
    return NULL;
}

static int16_t prv_to_i16(float32_t v)
{
    float32_t r = (v >= 0.0f) ? (v + 0.5f) : (v - 0.5f);

    if (r >= 32767.0f)
    {
        return INT16_MAX;
    }
    if (r <= -32768.0f)
    {
        return INT16_MIN;
    }
    return (int16_t)r;
}

static void prv_run_block(dsp_dec_t *dec, int16_t *dst)
{
    uint32_t a;
    uint32_t i;

    for (a = 0U; a < DSP_AXES; a++)
    {
        arm_fir_decimate_f32(&dec->st1[a], dec->in[a], dec->mid,
                             dec->block_in);
        arm_fir_decimate_f32(&dec->st2[a], dec->mid, dec->out,
                             DSP_DEC_MID_BLOCK);
        for (i = 0U; i < dec->block_out; i++)
        {
            dst[(i * DSP_AXES) + a] = prv_to_i16(dec->out[i]);
        }
    }
}

/* ---- Public API -------------------------------------------------------- */

dsp_status_t dsp_dec_init(dsp_dec_t *dec, uint32_t in_rate_hz,
                          uint32_t out_rate_hz)
{
    const dsp_fir_t *f1;
    const dsp_fir_t *f2;
    uint32_t         a;
    arm_status       rc;

    if ((dec == NULL) || !dsp_input_rate_supported(in_rate_hz) ||
        !dsp_raw_rate_supported(out_rate_hz))
    {
        return DSP_ERR_PARAM;
    }
    f1 = prv_find(dsp_fir_stage1, DSP_FIR_STAGE1_COUNT, in_rate_hz,
                  in_rate_hz / DSP_FIR_MID_RATE_HZ);
    f2 = prv_find(dsp_fir_stage2, DSP_FIR_STAGE2_COUNT, DSP_FIR_MID_RATE_HZ,
                  DSP_FIR_MID_RATE_HZ / out_rate_hz);
    if ((f1 == NULL) || (f2 == NULL))
    {
        return DSP_ERR_PARAM;
    }

    (void)memset(dec, 0, sizeof(*dec));
    dec->in_rate_hz  = (uint16_t)in_rate_hz;
    dec->out_rate_hz = (uint16_t)out_rate_hz;
    dec->block_in    = (uint16_t)(DSP_DEC_MID_BLOCK * f1->factor);
    dec->block_out   = (uint16_t)(DSP_DEC_MID_BLOCK / f2->factor);

    for (a = 0U; a < DSP_AXES; a++)
    {
        rc = arm_fir_decimate_init_f32(&dec->st1[a], f1->taps, f1->factor,
                                       f1->coef, dec->state1[a],
                                       dec->block_in);
        if (rc != ARM_MATH_SUCCESS)
        {
            return DSP_ERR_MATH;
        }
        rc = arm_fir_decimate_init_f32(&dec->st2[a], f2->taps, f2->factor,
                                       f2->coef, dec->state2[a],
                                       DSP_DEC_MID_BLOCK);
        if (rc != ARM_MATH_SUCCESS)
        {
            return DSP_ERR_MATH;
        }
    }

    /* (taps - 1) / 2 samples at each stage's input rate, rounded. */
    dec->delay_us = (uint32_t)(
        ((((uint64_t)f1->taps - 1ULL) * DSP_US_PER_S) +
         (uint64_t)in_rate_hz) / (2ULL * in_rate_hz) +
        ((((uint64_t)f2->taps - 1ULL) * DSP_US_PER_S) +
         (uint64_t)DSP_FIR_MID_RATE_HZ) / (2ULL * DSP_FIR_MID_RATE_HZ));
    return DSP_OK;
}

size_t dsp_dec_push(dsp_dec_t *dec, const int16_t *xyz, size_t n,
                    int16_t *out, size_t out_cap, size_t *n_out)
{
    size_t   used = 0U;
    uint32_t a;

    if ((dec == NULL) || (xyz == NULL) || (out == NULL) || (n_out == NULL) ||
        (dec->block_in == 0U))
    {
        return 0U;
    }

    while (used < n)
    {
        if (((uint32_t)dec->fill + 1U) == dec->block_in)
        {
            if ((*n_out + dec->block_out) > out_cap)
            {
                break;      /* Next sample would complete a block. */
            }
        }
        for (a = 0U; a < DSP_AXES; a++)
        {
            dec->in[a][dec->fill] = (float32_t)xyz[(used * DSP_AXES) + a];
        }
        dec->fill++;
        used++;
        if (dec->fill == dec->block_in)
        {
            prv_run_block(dec, &out[*n_out * DSP_AXES]);
            *n_out += dec->block_out;
            dec->fill = 0U;
        }
    }
    return used;
}

uint32_t dsp_dec_delay_us(const dsp_dec_t *dec)
{
    return (dec != NULL) ? dec->delay_us : 0U;
}
