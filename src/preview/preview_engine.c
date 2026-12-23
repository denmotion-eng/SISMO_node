/**
 * @file    preview_engine.c
 * @brief   Live preview events (docs/protocol.md 5.7).
 *
 * Raw-mode times: CMSIS arm_fir_decimate_f32 computes output m over the
 * window that ends at input m x M (y[m] = sum b[k] x[m M - k], checked
 * with an impulse in step 8), so through both stages output m ends at
 * input m x D (D = in_rate / out_rate). It stands for the time of input
 * m x D minus the group delay of both stages: the time put in each
 * PREVIEW_RAW header (protocol.md 5.7).
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#include <string.h>

#include "preview_engine.h"
#include "proto_defs.h"
#include "proto_frame.h"
#include "sismo_le.h"

#define PV_NS_PER_US        (1000)
#define PV_US_PER_S         (1000000LL)
#define PV_MHZ_NS           (1000000000000ULL)  /* mHz x ns per s x s  */
#define PV_FFT_MAX_HZ       (200U)

/* Frame bytes besides the samples or bins. */
#define PV_FFT_OVERHEAD     (PROTO_RSP_OVERHEAD + PV_HDR_LEN + PV_FFT_HDR_LEN)
#define PV_RAW_OVERHEAD     (PROTO_RSP_OVERHEAD + PV_HDR_LEN + PV_RAW_HDR_LEN)
#define PV_RAW_SAMPLE_LEN   (DSP_AXES * 2U)

static size_t prv_cap(size_t max_frame)
{
    return (max_frame > (size_t)PV_FRAME_MAX) ? (size_t)PV_FRAME_MAX :
                                                max_frame;
}

uint32_t pv_rate_mhz(uint32_t period_ns)
{
    if (period_ns == 0U)
    {
        return 0U;
    }
    return (uint32_t)((PV_MHZ_NS + ((uint64_t)period_ns / 2U)) /
                      (uint64_t)period_ns);
}

uint32_t pv_fft_bins_per_event(size_t max_frame, uint8_t scale)
{
    size_t cap = prv_cap(max_frame);

    if (cap <= (size_t)PV_FFT_OVERHEAD)
    {
        return 0U;
    }
    return (uint32_t)((cap - (size_t)PV_FFT_OVERHEAD) /
                      ((scale == 0U) ? 2U : 1U));
}

uint32_t pv_raw_per_event(size_t max_frame)
{
    size_t   cap = prv_cap(max_frame);
    uint32_t n;

    if (cap <= (size_t)PV_RAW_OVERHEAD)
    {
        return 0U;
    }
    n = (uint32_t)((cap - (size_t)PV_RAW_OVERHEAD) / PV_RAW_SAMPLE_LEN);
    return (n > PV_RAW_EVENT_MAX) ? PV_RAW_EVENT_MAX : n;
}

static bool prv_config_ok(const pv_config_t *cfg)
{
    bool ok;

    switch (cfg->mode)
    {
        case PV_MODE_OFF:
            ok = true;
            break;
        case PV_MODE_FFT:
            ok = (cfg->fft_max_hz >= 1U) && (cfg->fft_max_hz <= PV_FFT_MAX_HZ)
                 && (cfg->fft_scale <= 1U);
            break;
        case PV_MODE_RAW:
            ok = dsp_raw_rate_supported(cfg->raw_rate_hz);
            break;
        default:
            ok = false;
            break;
    }
    return ok;
}

/* Restart the chain of the current mode. */
static int32_t prv_start_chain(pv_engine_t *pv)
{
    dsp_status_t rc = DSP_OK;

    pv->raw_n    = 0U;
    pv->in_idx   = 0U;
    pv->out_idx  = 0U;
    pv->base_idx = 0U;
    pv->base_us  = 0;
    if (pv->cfg.mode == PV_MODE_FFT)
    {
        rc = dsp_spec_init(&pv->spec, pv->rate_hz, pv->lsb_per_g);
    }
    else if (pv->cfg.mode == PV_MODE_RAW)
    {
        rc = dsp_dec_init(&pv->dec, pv->rate_hz, pv->cfg.raw_rate_hz);
        pv->dec_factor = (uint32_t)pv->rate_hz / pv->cfg.raw_rate_hz;
    }
    else
    {
        /* off: nothing to set up */
    }
    return (rc == DSP_OK) ? 0 : -1;
}

int32_t pv_init(pv_engine_t *pv, const pv_config_t *cfg, uint16_t rate_hz,
                uint16_t lsb_per_g)
{
    if ((pv == NULL) || (cfg == NULL))
    {
        return -1;
    }
    (void)memset(pv, 0, sizeof(*pv));
    if (!dsp_input_rate_supported(rate_hz) || (lsb_per_g == 0U) ||
        !prv_config_ok(cfg))
    {
        return -1;
    }
    pv->cfg       = *cfg;
    pv->rate_hz   = rate_hz;
    pv->lsb_per_g = lsb_per_g;
    pv->ready     = (prv_start_chain(pv) == 0);
    return pv->ready ? 0 : -1;
}

void pv_reset(pv_engine_t *pv)
{
    if ((pv != NULL) && pv->ready)
    {
        pv->resets++;
        pv->ready = (prv_start_chain(pv) == 0);
    }
}

/* Header shared by both events, right after the status byte. */
static uint8_t *prv_put_header(pv_engine_t *pv, int64_t t_us, uint8_t axis)
{
    uint8_t *p = &pv->frame[PROTO_RSP_HDR_LEN];

    le_put_u32(&p[0], pv->frame_no);
    le_put_i64(&p[4], t_us);
    le_put_u16(&p[12], pv->rate_hz);
    le_put_u32(&p[14], pv_rate_mhz(pv->period_ns));
    p[18] = axis;
    return &p[PV_HDR_LEN];
}

static void prv_send(pv_engine_t *pv, uint8_t id, uint16_t payload_len,
                     pv_emit_t emit, void *ctx)
{
    size_t len = 0U;

    if (proto_frame_finish(pv->frame, sizeof(pv->frame), id, pv->seq,
                           PROTO_ST_OK, payload_len, &len) != PROTO_FRAME_OK)
    {
        return;
    }
    pv->seq++;
    if ((emit != NULL) && emit(ctx, pv->frame, len))
    {
        pv->emitted++;
    }
    else
    {
        pv->dropped++;
    }
}

/* One completed window: each selected axis, split to fit max_frame. */
static void prv_fft_events(pv_engine_t *pv, size_t max_frame,
                           pv_emit_t emit, void *ctx)
{
    dsp_frame_info_t info;
    uint32_t         n_bins;
    uint32_t         per;
    uint32_t         first;
    uint32_t         cnt;
    uint32_t         axis;
    uint32_t         k;
    uint8_t         *p;
    uint8_t         *v;

    if (!dsp_spec_ready(&pv->spec, &info))
    {
        return;
    }
    n_bins = dsp_band_bins(pv->rate_hz, pv->cfg.fft_max_hz);
    per    = pv_fft_bins_per_event(max_frame, pv->cfg.fft_scale);

    for (axis = 0U; (axis < DSP_AXES) && (per > 0U); axis++)
    {
        if (((pv->cfg.axes >> axis) & 1U) == 0U)
        {
            continue;
        }
        if (dsp_spec_compute(&pv->spec, axis, pv->mag, n_bins) != DSP_OK)
        {
            continue;
        }
        for (first = 0U; first < n_bins; first += cnt)
        {
            cnt = n_bins - first;
            if (cnt > per)
            {
                cnt = per;
            }
            p = prv_put_header(pv, info.t_us, (uint8_t)axis);
            le_put_u16(&p[0], (uint16_t)DSP_FFT_N);
            le_put_u16(&p[2], (uint16_t)first);
            le_put_u16(&p[4], (uint16_t)cnt);
            p[6] = pv->cfg.fft_scale;
            v    = &p[PV_FFT_HDR_LEN];
            for (k = 0U; k < cnt; k++)
            {
                if (pv->cfg.fft_scale == 0U)
                {
                    le_put_u16(&v[2U * k], dsp_mag_lin(pv->mag[first + k]));
                }
                else
                {
                    v[k] = dsp_mag_log(pv->mag[first + k]);
                }
            }
            prv_send(pv, PROTO_EVT_PREVIEW_FFT,
                     (uint16_t)(PV_HDR_LEN + PV_FFT_HDR_LEN +
                                (cnt * ((pv->cfg.fft_scale == 0U) ? 2U : 1U))),
                     emit, ctx);
        }
    }
    pv->frame_no++;
    dsp_spec_release(&pv->spec);
}

/* Feed the spectrum up to each window end, so every completed window is
 * sent before the next one starts filling. */
static void prv_fft_push(pv_engine_t *pv, const int16_t *xyz, size_t n,
                         int64_t t_first_us, size_t max_frame,
                         pv_emit_t emit, void *ctx)
{
    size_t  done = 0U;
    size_t  m;
    int64_t period = (pv->period_ns != 0U) ? (int64_t)pv->period_ns :
                     ((PV_US_PER_S * PV_NS_PER_US) / (int64_t)pv->rate_hz);

    while (done < n)
    {
        m = (size_t)DSP_FFT_N - (size_t)pv->spec.fill;
        if (m > (n - done))
        {
            m = n - done;
        }
        dsp_spec_push(&pv->spec, &xyz[done * DSP_AXES], m,
                      t_first_us + (((int64_t)done * period) / PV_NS_PER_US));
        prv_fft_events(pv, max_frame, emit, ctx);
        done += m;
    }
}

/* Time of decimated output number out_idx (see the file comment). */
static int64_t prv_out_time(const pv_engine_t *pv, uint64_t out_idx)
{
    int64_t in_idx = (int64_t)(out_idx * pv->dec_factor);
    int64_t rel    = in_idx - (int64_t)pv->base_idx;
    int64_t period = (pv->period_ns != 0U) ? (int64_t)pv->period_ns :
                     ((PV_US_PER_S * PV_NS_PER_US) / (int64_t)pv->rate_hz);

    /* dsp_dec gives the delay at the nominal rate; it is a fixed number of
     * input samples, so scale it to the measured period. */
    int64_t delay  = ((int64_t)dsp_dec_delay_us(&pv->dec) *
                      (int64_t)pv->rate_hz * period) /
                     (PV_US_PER_S * PV_NS_PER_US);

    return pv->base_us + ((rel * period) / PV_NS_PER_US) - delay;
}

static void prv_raw_event(pv_engine_t *pv, pv_emit_t emit, void *ctx)
{
    uint8_t *p = prv_put_header(pv, pv->raw_t0_us, (uint8_t)PV_AXIS_ALL);
    uint32_t i;

    le_put_u16(&p[0], pv->lsb_per_g);
    le_put_u16(&p[2], pv->raw_n);
    for (i = 0U; i < ((uint32_t)pv->raw_n * DSP_AXES); i++)
    {
        le_put_i16(&p[PV_RAW_HDR_LEN + (2U * i)], pv->raw[i]);
    }
    prv_send(pv, PROTO_EVT_PREVIEW_RAW,
             (uint16_t)(PV_HDR_LEN + PV_RAW_HDR_LEN +
                        ((uint32_t)pv->raw_n * PV_RAW_SAMPLE_LEN)),
             emit, ctx);
    pv->frame_no++;
    pv->raw_n = 0U;
}

static void prv_raw_push(pv_engine_t *pv, const int16_t *xyz, size_t n,
                         size_t max_frame, pv_emit_t emit, void *ctx)
{
    int16_t  out[DSP_DEC_OUT_BLOCK_MAX * DSP_AXES];
    size_t   done = 0U;
    size_t   used;
    size_t   n_out;
    size_t   i;
    uint32_t target = pv_raw_per_event(max_frame);

    while (done < n)
    {
        n_out = 0U;
        used  = dsp_dec_push(&pv->dec, &xyz[done * DSP_AXES], n - done, out,
                             DSP_DEC_OUT_BLOCK_MAX, &n_out);
        if ((used == 0U) && (n_out == 0U))
        {
            break;  /* cannot happen with an empty out buffer */
        }
        done += used;
        for (i = 0U; i < n_out; i++)
        {
            if (pv->raw_n == 0U)
            {
                pv->raw_t0_us = prv_out_time(pv, pv->out_idx);
            }
            (void)memcpy(&pv->raw[(uint32_t)pv->raw_n * DSP_AXES],
                         &out[i * DSP_AXES], PV_RAW_SAMPLE_LEN);
            pv->raw_n++;
            pv->out_idx++;
            if (target == 0U)
            {
                pv->raw_n = 0U;   /* frame too small: nothing to send */
            }
            else if (pv->raw_n >= target)
            {
                prv_raw_event(pv, emit, ctx);
            }
            else
            {
                /* keep filling */
            }
        }
    }
}

void pv_push(pv_engine_t *pv, const int16_t *xyz, size_t n,
             int64_t t_first_us, uint32_t period_ns, bool gap,
             size_t max_frame, pv_emit_t emit, void *ctx)
{
    if ((pv == NULL) || (xyz == NULL) || !pv->ready || (n == 0U))
    {
        return;
    }
    if (gap && ((pv->in_idx > 0U) || (pv->raw_n > 0U)))
    {
        pv_reset(pv);
        if (!pv->ready)
        {
            return;
        }
    }
    pv->period_ns = period_ns;
    pv->base_idx  = pv->in_idx;
    pv->base_us   = t_first_us;

    if (pv->cfg.mode == PV_MODE_FFT)
    {
        prv_fft_push(pv, xyz, n, t_first_us, max_frame, emit, ctx);
    }
    else if (pv->cfg.mode == PV_MODE_RAW)
    {
        prv_raw_push(pv, xyz, n, max_frame, emit, ctx);
    }
    else
    {
        /* off */
    }
    pv->in_idx += (uint64_t)n;
}
