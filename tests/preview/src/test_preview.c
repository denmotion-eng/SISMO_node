/**
 * @file    test_preview.c
 * @brief   Preview engine tests (plan step 8): PREVIEW_FFT and PREVIEW_RAW
 *          events built from synthetic sines at a measured rate about 3 %
 *          off nominal, split to the BLE frame size, with the measured
 *          rate (RD-5) and the sample times checked.
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/ztest.h>

#include "preview_engine.h"
#include "proto_defs.h"
#include "proto_frame.h"
#include "sismo_le.h"

#define LSB_PER_G     (1024U)
#define PI_D          (3.141592653589793)
#define CHUNK         (24U)                 /* SAMPLING_CHUNK_MAX      */
#define MAX_IN        (3300U * 5U)          /* 5 s                     */
#define MAX_EVT       (64U)
#define T0_US         (1000000LL)

/* Measured periods seen on the DK (step 5): 3296.2 Hz and 1648.1 Hz. */
#define PERIOD_3200   (303380U)
#define PERIOD_1600   (606760U)

typedef struct
{
    uint8_t  id;
    uint8_t  seq;
    uint32_t frame;
    int64_t  t_us;
    uint16_t rate_hz;
    uint32_t rate_mhz;
    uint8_t  axis;
    uint16_t len;          /* whole frame */
    uint8_t  body[PV_FRAME_MAX];   /* after the 19-byte header */
    uint16_t body_len;
} evt_t;

static pv_engine_t s_pv;
static int16_t     s_in[MAX_IN * DSP_AXES];
static evt_t       s_evt[MAX_EVT];
static uint32_t    s_n_evt;
static uint32_t    s_bad;
static bool        s_refuse;

static bool capture(void *ctx, const uint8_t *frame, size_t len)
{
    proto_frame_t f;
    evt_t        *e;

    (void)ctx;
    if (s_refuse)
    {
        return false;
    }
    if ((proto_frame_parse_response(frame, len, &f) != PROTO_FRAME_OK) ||
        (f.status != PROTO_ST_OK) || (f.payload_len < PV_HDR_LEN))
    {
        s_bad++;
        return true;
    }
    if (s_n_evt >= MAX_EVT)
    {
        return true;
    }
    e           = &s_evt[s_n_evt++];
    e->id       = f.id;
    e->seq      = f.seq;
    e->frame    = le_get_u32(&f.payload[0]);
    e->t_us     = le_get_i64(&f.payload[4]);
    e->rate_hz  = le_get_u16(&f.payload[12]);
    e->rate_mhz = le_get_u32(&f.payload[14]);
    e->axis     = f.payload[18];
    e->len      = (uint16_t)len;
    e->body_len = (uint16_t)(f.payload_len - PV_HDR_LEN);
    (void)memcpy(e->body, &f.payload[PV_HDR_LEN], e->body_len);
    return true;
}

static int16_t to_i16(double v)
{
    double r = (v >= 0.0) ? (v + 0.5) : (v - 0.5);

    return (int16_t)((r > 32767.0) ? 32767.0 : ((r < -32768.0) ? -32768.0 : r));
}

static double noise(uint32_t *seed)
{
    *seed = (*seed * 1664525U) + 1013904223U;
    return ((double)(*seed >> 8) / 8388608.0) - 1.0;
}

static double real_rate(uint32_t period_ns)
{
    return 1e9 / (double)period_ns;
}

/* Time of input sample i, as the sampling thread computes it. */
static int64_t t_of(size_t i, uint32_t period_ns)
{
    return T0_US + (int64_t)(((uint64_t)i * period_ns) / 1000U);
}

/* Feed n samples of s_in in sampling-sized chunks. */
static void feed(size_t from, size_t n, uint32_t period_ns, size_t max_frame)
{
    size_t i;
    size_t m;

    for (i = from; i < (from + n); i += m)
    {
        m = ((from + n) - i < CHUNK) ? ((from + n) - i) : CHUNK;
        pv_push(&s_pv, &s_in[i * DSP_AXES], m, t_of(i, period_ns),
                period_ns, false, max_frame, capture, NULL);
    }
}

static void setup_each(void *f)
{
    (void)f;
    (void)memset(s_evt, 0, sizeof(s_evt));
    s_n_evt  = 0U;
    s_bad    = 0U;
    s_refuse = false;
}

ZTEST_SUITE(preview, NULL, NULL, setup_each, NULL, NULL);

/* ---- FFT --------------------------------------------------------------- */

/* 3200 Hz setting, 244-byte frames (ATT MTU 247), linear scale: each axis
 * is split in two events (105 + 24 bins); peaks where the measured rate
 * puts them; the out-of-band tone on z stays out. */
ZTEST(preview, test_fft_split_and_peak)
{
    pv_config_t cfg = { PV_MODE_FFT, 7U, 200U, 0U, 200U };
    double      fs  = real_rate(PERIOD_3200);
    double      mpl = (double)LSB_PER_G / 1000.0;   /* counts per mg */
    uint32_t    seed = 1U;
    uint32_t    per  = pv_fft_bins_per_event(244U, 0U);
    uint32_t    i;
    uint32_t    k;

    zassert_equal(per, 105U);
    for (i = 0U; i < (3U * DSP_FFT_N); i++)
    {
        double t = (double)i / fs;

        s_in[(i * 3U) + 0U] = to_i16(100.0 * mpl * sin(2.0 * PI_D * 15.0 * t) +
                                     2.0 * noise(&seed));
        s_in[(i * 3U) + 1U] = to_i16(50.0 * mpl * sin(2.0 * PI_D * 40.0 * t));
        s_in[(i * 3U) + 2U] = to_i16(1024.0 +
                                     100.0 * mpl * sin(2.0 * PI_D * 800.0 * t));
    }
    zassert_ok(pv_init(&s_pv, &cfg, 3200U, LSB_PER_G));
    feed(0U, 3U * DSP_FFT_N, PERIOD_3200, 244U);

    zassert_equal(s_bad, 0U);
    zassert_equal(s_n_evt, 18U, "3 windows x 3 axes x 2 events, got %u",
                  s_n_evt);
    for (i = 0U; i < s_n_evt; i++)
    {
        const evt_t *e     = &s_evt[i];
        uint32_t     win   = i / 6U;
        uint16_t     first = le_get_u16(&e->body[2]);
        uint16_t     nb    = le_get_u16(&e->body[4]);
        int64_t      t_exp = T0_US + (int64_t)(((uint64_t)win * DSP_FFT_N *
                                                PERIOD_3200) / 1000U);

        zassert_equal(e->id, PROTO_EVT_PREVIEW_FFT);
        zassert_equal(e->seq, (uint8_t)i);
        zassert_equal(e->frame, win);
        zassert_equal(e->axis, (i / 2U) % 3U);
        zassert_equal(e->rate_hz, 3200U);
        zassert_equal(e->rate_mhz, 3296196U, "rate_mhz %u", e->rate_mhz);
        zassert_true(llabs(e->t_us - t_exp) <= 1, "t %lld exp %lld",
                     (long long)e->t_us, (long long)t_exp);
        zassert_equal(le_get_u16(&e->body[0]), DSP_FFT_N);
        zassert_equal(first, ((i % 2U) == 0U) ? 0U : 105U);
        zassert_equal(nb, ((i % 2U) == 0U) ? 105U : 24U);
        zassert_equal(e->body[6], 0U);
        zassert_true(e->len <= 244U);
    }

    /* Peaks, window 1 (events 6..11). */
    for (k = 0U; k < 3U; k++)
    {
        const evt_t *e = &s_evt[6U + (2U * k)];
        uint32_t     best = 0U;
        uint16_t     vmax = 0U;
        uint32_t     b;

        for (b = 0U; b < 105U; b++)
        {
            uint16_t v = le_get_u16(&e->body[PV_FFT_HDR_LEN + (2U * b)]);

            if (v > vmax)
            {
                vmax = v;
                best = b;
            }
        }
        TC_PRINT("axis %u: peak bin %u (%.2f Hz), %u x 0.1 mg\n", k, best,
                 (double)best * fs / DSP_FFT_N, vmax);
        if (k == 0U)
        {
            zassert_equal(best, 9U);          /* 15 Hz / 1.609 Hz */
            zassert_true((vmax >= 850U) && (vmax <= 1010U));
        }
        else if (k == 1U)
        {
            zassert_equal(best, 25U);         /* 40 Hz / 1.609 Hz */
            zassert_true((vmax >= 425U) && (vmax <= 505U));
        }
        else
        {
            zassert_true(vmax < 10U, "z band %u", vmax);   /* < 1 mg */
        }
    }
}

/* 1600 Hz setting, 495-byte frames, log scale, z only: 257 bins in one
 * event per window. */
ZTEST(preview, test_fft_log_one_event)
{
    pv_config_t cfg = { PV_MODE_FFT, 4U, 200U, 1U, 200U };
    double      fs  = real_rate(PERIOD_1600);
    uint32_t    i;
    uint32_t    b;
    uint8_t     vmax = 0U;
    uint32_t    best = 0U;

    for (i = 0U; i < (2U * DSP_FFT_N); i++)
    {
        double t = (double)i / fs;

        s_in[(i * 3U) + 0U] = 0;
        s_in[(i * 3U) + 1U] = 0;
        s_in[(i * 3U) + 2U] = to_i16(1024.0 + 204.8 *
                                     sin(2.0 * PI_D * 20.0 * t));
    }
    zassert_ok(pv_init(&s_pv, &cfg, 1600U, LSB_PER_G));
    feed(0U, 2U * DSP_FFT_N, PERIOD_1600, 495U);

    zassert_equal(s_n_evt, 2U);
    zassert_equal(s_evt[0].axis, 2U);
    zassert_equal(s_evt[0].rate_hz, 1600U);
    zassert_equal(s_evt[0].rate_mhz, 1648098U, "rate_mhz %u",
                  s_evt[0].rate_mhz);
    zassert_equal(le_get_u16(&s_evt[0].body[2]), 0U);
    zassert_equal(le_get_u16(&s_evt[0].body[4]), 257U);
    zassert_equal(s_evt[0].body[6], 1U);
    zassert_equal(s_evt[0].body_len, PV_FFT_HDR_LEN + 257U);
    for (b = 0U; b < 257U; b++)
    {
        if (s_evt[0].body[PV_FFT_HDR_LEN + b] > vmax)
        {
            vmax = s_evt[0].body[PV_FFT_HDR_LEN + b];
            best = b;
        }
    }
    /* 200 mg: 40 x log10(200 / 0.01) = 172; Hann scalloping up to -1.4 dB
     * (3 steps). 20 Hz / 0.805 Hz = bin 24.9. */
    TC_PRINT("z: peak bin %u, log value %u\n", best, vmax);
    zassert_equal(best, 25U);
    zassert_true((vmax >= 168U) && (vmax <= 173U));
}

/* ---- Raw --------------------------------------------------------------- */

/* 3200 Hz to 200 Hz, 244-byte frames: 35 samples per event. Each decimated
 * sample must match the input sine at the time its header gives, so the
 * time stamp and the filter delay are right to well under one input
 * sample (303 us would be a 3.8 % error at 20 Hz). */
ZTEST(preview, test_raw_timing)
{
    pv_config_t cfg  = { PV_MODE_RAW, 7U, 200U, 0U, 200U };
    double      fs   = real_rate(PERIOD_3200);
    uint32_t    seed = 7U;
    size_t      n    = (size_t)(4.0 * fs);
    double      worst = 0.0;
    uint32_t    i;
    uint32_t    j;

    zassert_equal(pv_raw_per_event(244U), 35U);
    for (i = 0U; i < n; i++)
    {
        double t = (double)i / fs;

        s_in[(i * 3U) + 0U] = to_i16(500.0 * sin(2.0 * PI_D * 20.0 * t));
        s_in[(i * 3U) + 1U] = -300;
        s_in[(i * 3U) + 2U] = to_i16(1024.0 +
                                     200.0 * sin(2.0 * PI_D * 1200.0 * t) +
                                     3.0 * noise(&seed));
    }
    zassert_ok(pv_init(&s_pv, &cfg, 3200U, LSB_PER_G));
    feed(0U, n, PERIOD_3200, 244U);

    zassert_equal(s_bad, 0U);
    zassert_true(s_n_evt >= 22U, "events %u", s_n_evt);
    for (i = 0U; i < s_n_evt; i++)
    {
        const evt_t *e = &s_evt[i];

        zassert_equal(e->id, PROTO_EVT_PREVIEW_RAW);
        zassert_equal(e->seq, (uint8_t)i);
        zassert_equal(e->frame, i);
        zassert_equal(e->axis, PV_AXIS_ALL);
        zassert_equal(e->rate_mhz, 3296196U);
        zassert_equal(le_get_u16(&e->body[0]), LSB_PER_G);
        zassert_equal(le_get_u16(&e->body[2]), 35U);
        if (i > 0U)
        {
            /* 35 outputs x 16 inputs x 303.38 us */
            int64_t step = e->t_us - s_evt[i - 1U].t_us;

            /* Each time is cut to whole us twice (sample time, offset). */
            zassert_true(llabs(step - 169893) <= 2, "step %lld",
                         (long long)step);
        }
        if (e->t_us < (T0_US + 500000))
        {
            continue;   /* filter warm-up */
        }
        for (j = 0U; j < 35U; j++)
        {
            const uint8_t *s   = &e->body[PV_RAW_HDR_LEN + (6U * j)];
            double         t   = ((double)(e->t_us - T0_US) / 1e6) +
                                 ((double)j * 16.0 / fs);
            double         exp = 500.0 * sin(2.0 * PI_D * 20.0 * t);
            double         err = fabs((double)le_get_i16(&s[0]) - exp);

            worst = (err > worst) ? err : worst;
            zassert_true(err < 10.0, "x %d exp %.1f (event %u, %u)",
                         le_get_i16(&s[0]), exp, i, j);
            zassert_true(abs(le_get_i16(&s[2]) + 300) <= 2);
            zassert_true(abs(le_get_i16(&s[4]) - 1024) <= 3, "z %d",
                         le_get_i16(&s[4]));
        }
    }
    TC_PRINT("raw: %u events, worst x error %.2f counts of 500\n", s_n_evt,
             worst);
}

/* A gap restarts the filters and the window; times restart from the chunk
 * after the gap. */
ZTEST(preview, test_raw_gap_restarts)
{
    pv_config_t cfg = { PV_MODE_RAW, 7U, 400U, 0U, 400U };
    size_t      n   = 6600U;
    size_t      i;
    uint32_t    before;
    int64_t     t_gap = T0_US + 5000000;
    int64_t     t_exp;

    for (i = 0U; i < (2U * n); i++)
    {
        s_in[(i * 3U) + 0U] = 100;
        s_in[(i * 3U) + 1U] = 200;
        s_in[(i * 3U) + 2U] = 1024;
    }
    zassert_ok(pv_init(&s_pv, &cfg, 3200U, LSB_PER_G));
    feed(0U, n, PERIOD_3200, 244U);
    before = s_n_evt;
    zassert_true(before > 0U);

    for (i = 0U; i < n; i += CHUNK)
    {
        pv_push(&s_pv, &s_in[(n + i) * DSP_AXES], CHUNK,
                t_gap + (int64_t)((i * PERIOD_3200) / 1000U), PERIOD_3200,
                (i == 0U), 244U, capture, NULL);
    }
    zassert_equal(s_pv.resets, 1U);
    zassert_true(s_n_evt > before);
    /* First output after the gap: input 0 of the new chunk, minus the
     * filter delay at the measured period (nominal delay x 3200 / 3296). */
    t_exp = t_gap - (((int64_t)dsp_dec_delay_us(&s_pv.dec) * 3200 *
                      (int64_t)PERIOD_3200) / 1000000000LL);
    zassert_true(llabs(s_evt[before].t_us - t_exp) <= 1, "t %lld exp %lld",
                 (long long)s_evt[before].t_us, (long long)t_exp);
    zassert_equal(s_evt[before].frame, before);   /* counter continues */
}

/* ---- Edge cases -------------------------------------------------------- */

ZTEST(preview, test_off_bad_and_small_frames)
{
    pv_config_t off = { PV_MODE_OFF, 7U, 200U, 0U, 200U };
    pv_config_t fft = { PV_MODE_FFT, 7U, 200U, 0U, 200U };
    pv_config_t raw = { PV_MODE_RAW, 7U, 200U, 0U, 200U };
    pv_config_t bad = { PV_MODE_RAW, 7U, 200U, 0U, 250U };

    (void)memset(s_in, 0, sizeof(s_in));

    zassert_ok(pv_init(&s_pv, &off, 3200U, LSB_PER_G));
    feed(0U, 3000U, PERIOD_3200, 244U);
    zassert_equal(s_n_evt, 0U);

    zassert_equal(pv_init(&s_pv, &fft, 1000U, LSB_PER_G), -1);
    zassert_equal(pv_init(&s_pv, &bad, 3200U, LSB_PER_G), -1);
    feed(0U, 3000U, PERIOD_3200, 244U);   /* idle engine: ignored */
    zassert_equal(s_n_evt, 0U);

    /* Frames too small for one bin or one sample: nothing sent. */
    zassert_equal(pv_fft_bins_per_event(33U, 0U), 0U);
    zassert_equal(pv_raw_per_event(30U), 0U);
    zassert_ok(pv_init(&s_pv, &fft, 3200U, LSB_PER_G));
    feed(0U, 2U * DSP_FFT_N, PERIOD_3200, 30U);
    zassert_ok(pv_init(&s_pv, &raw, 3200U, LSB_PER_G));
    feed(0U, 3000U, PERIOD_3200, 30U);
    zassert_equal(s_n_evt, 0U);

    /* A frame larger than PV_FRAME_MAX is capped. */
    zassert_equal(pv_raw_per_event(4000U), PV_RAW_EVENT_MAX);
    zassert_equal(pv_fft_bins_per_event(4000U, 1U), PV_FRAME_MAX - 33U);
}

/* A refused frame is counted and not retried; the stream counter moves on
 * so the receiver sees the loss. */
ZTEST(preview, test_refused_frames_counted)
{
    pv_config_t cfg = { PV_MODE_FFT, 1U, 200U, 1U, 200U };

    (void)memset(s_in, 0, sizeof(s_in));
    zassert_ok(pv_init(&s_pv, &cfg, 3200U, LSB_PER_G));
    s_refuse = true;
    feed(0U, DSP_FFT_N, PERIOD_3200, 495U);
    zassert_equal(s_pv.dropped, 1U);
    s_refuse = false;
    feed(DSP_FFT_N, DSP_FFT_N, PERIOD_3200, 495U);
    zassert_equal(s_pv.emitted, 1U);
    zassert_equal(s_n_evt, 1U);
    zassert_equal(s_evt[0].seq, 1U);
    zassert_equal(s_evt[0].frame, 1U);
}
