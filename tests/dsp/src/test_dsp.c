/**
 * @file    test_dsp.c
 * @brief   DSP chain tests with synthetic sines (handoff step 4): spectrum
 *          amplitude and band, raw-preview low-pass and decimation at
 *          1600 and 3200 Hz.
 */

#include <math.h>
#include <string.h>

#include <zephyr/ztest.h>

#include "dsp_decim.h"
#include "dsp_spectrum.h"

#define LSB_PER_G     (1024U)               /* ADXL313 full resolution */
#define MG_PER_LSB    (1000.0 / (double)LSB_PER_G)
#define PI_D          (3.141592653589793)
#define MAX_IN        (3200U * 4U)          /* 4 s at 3200 Hz          */
#define MAX_OUT       (400U * 4U + 16U)

typedef struct
{
    double f_hz;
    double amp;      /* counts */
} tone_t;

static dsp_spec_t s_spec;
static dsp_dec_t  s_dec;
static int16_t    s_in[MAX_IN * DSP_AXES];
static int16_t    s_out[MAX_OUT * DSP_AXES];
static float32_t  s_mag[DSP_FFT_MAX_BINS];

static const uint32_t k_in_rates[2]  = { 1600U, 3200U };
static const uint32_t k_out_rates[3] = { 100U, 200U, 400U };

/* ---- Signal helpers ---------------------------------------------------- */

static int16_t to_i16(double v)
{
    double r = (v >= 0.0) ? (v + 0.5) : (v - 0.5);

    if (r > 32767.0)
    {
        r = 32767.0;
    }
    if (r < -32768.0)
    {
        r = -32768.0;
    }
    return (int16_t)r;
}

/** Deterministic noise in [-1, 1). */
static double noise(uint32_t *seed)
{
    *seed = (*seed * 1664525U) + 1013904223U;
    return ((double)(*seed >> 8) / 8388608.0) - 1.0;
}

/**
 * Fill s_in with n samples starting at sample index first. Axis a gets
 * offset[a] + the tones of its list + uniform noise of noise_amp counts.
 */
static void gen(uint32_t rate, uint32_t first, uint32_t n,
                const tone_t *tones[DSP_AXES], const uint32_t n_tones[DSP_AXES],
                const double offset[DSP_AXES], double noise_amp)
{
    uint32_t seed = 12345U + first;
    uint32_t i;
    uint32_t a;
    uint32_t k;
    double   t;
    double   v;

    for (i = 0U; i < n; i++)
    {
        t = (double)(first + i) / (double)rate;
        for (a = 0U; a < DSP_AXES; a++)
        {
            v = offset[a] + (noise_amp * noise(&seed));
            for (k = 0U; k < n_tones[a]; k++)
            {
                v += tones[a][k].amp *
                     sin(2.0 * PI_D * tones[a][k].f_hz * t);
            }
            s_in[(i * DSP_AXES) + a] = to_i16(v);
        }
    }
}

static double mg_to_counts(double mg)
{
    return mg / MG_PER_LSB;
}

/** One window of a single tone on x (y and z silent), computed on x. */
static void spectrum_one_window(uint32_t rate, const tone_t *x_tones,
                                uint32_t n_x, double x_offset,
                                double noise_amp, uint32_t n_bins)
{
    const tone_t  *tones[DSP_AXES] = { x_tones, NULL, NULL };
    const uint32_t n_t[DSP_AXES]   = { n_x, 0U, 0U };
    const double   off[DSP_AXES]   = { x_offset, 0.0, 0.0 };

    zassert_equal(dsp_spec_init(&s_spec, rate, LSB_PER_G), DSP_OK, "");
    gen(rate, 0U, DSP_FFT_N, tones, n_t, off, noise_amp);
    dsp_spec_push(&s_spec, s_in, DSP_FFT_N, 0);
    zassert_true(dsp_spec_ready(&s_spec, NULL), "window complete");
    zassert_equal(dsp_spec_compute(&s_spec, 0U, s_mag, n_bins), DSP_OK, "");
}

static uint32_t peak_bin(uint32_t from, uint32_t n_bins)
{
    uint32_t best = from;
    uint32_t i;

    for (i = from; i < n_bins; i++)
    {
        if (s_mag[i] > s_mag[best])
        {
            best = i;
        }
    }
    return best;
}

/* ---- Spectrum ---------------------------------------------------------- */

ZTEST(dsp, test_band_bins)
{
    zassert_equal(dsp_band_bins(3200U, 200U), 129U, "3200 Hz");
    zassert_equal(dsp_band_bins(1600U, 200U), 257U, "1600 Hz");
    zassert_equal(dsp_band_bins(3200U, 100U), 65U, "100 Hz band");
    zassert_equal(dsp_band_bins(3200U, 1600U), DSP_FFT_MAX_BINS, "Nyquist");
    zassert_equal(dsp_band_bins(3200U, 5000U), DSP_FFT_MAX_BINS, "capped");
}

/** A sine of A mg exactly on a bin reads A (SISMO_web mag_mg convention). */
ZTEST(dsp, test_bin_centred_amplitude)
{
    uint32_t r;
    uint32_t k;
    tone_t   tone;

    for (r = 0U; r < 2U; r++)
    {
        for (k = 10U; k <= 120U; k += 55U)
        {
            tone.f_hz = ((double)k * (double)k_in_rates[r]) /
                        (double)DSP_FFT_N;
            tone.amp  = mg_to_counts(100.0);
            spectrum_one_window(k_in_rates[r], &tone, 1U, 0.0, 0.0,
                                dsp_band_bins(k_in_rates[r], 200U));
            zassert_equal(peak_bin(1U, dsp_band_bins(k_in_rates[r], 200U)),
                          k, "rate %u bin %u", k_in_rates[r], k);
            TC_PRINT("rate %u bin %u: %.3f mg\n", k_in_rates[r], k,
                     (double)s_mag[k]);
            zassert_within(s_mag[k], 100.0f, 1.0f, "rate %u bin %u: %f mg",
                           k_in_rates[r], k, (double)s_mag[k]);
        }
    }
}

/**
 * 15 Hz wheel tone with gravity, in-band noise and strong out-of-band
 * tones: the peak is at 15 Hz with the Hann worst-case error at most,
 * and nothing else in 3..200 Hz rises above 1 mg.
 *
 * Below 3 Hz is not checked, as in SISMO_web (peak_min_hz): removing the
 * mean of a window holding a non-whole number of cycles leaves a small
 * step that the Hann window turns into bins 0-1 (about 2 x the residual
 * mean, here ~1 mg). Same computation as SISMO_web's mag_mg.
 */
ZTEST(dsp, test_15hz_with_out_of_band_noise)
{
    tone_t   tones[3];
    uint32_t r;
    uint32_t bins;
    uint32_t pk;
    uint32_t expect;
    uint32_t i;
    uint32_t first;
    double   df;

    for (r = 0U; r < 2U; r++)
    {
        df = (double)k_in_rates[r] / (double)DSP_FFT_N;
        tones[0].f_hz = 15.0;
        tones[0].amp  = mg_to_counts(100.0);
        tones[1].f_hz = 500.0;
        tones[1].amp  = mg_to_counts(300.0);
        tones[2].f_hz = 700.0;
        tones[2].amp  = mg_to_counts(300.0);
        bins = dsp_band_bins(k_in_rates[r], 200U);
        spectrum_one_window(k_in_rates[r], tones, 3U, mg_to_counts(1000.0),
                            3.0, bins);

        expect = (uint32_t)((15.0 / df) + 0.5);
        pk     = peak_bin(2U, bins);
        zassert_equal(pk, expect, "rate %u: peak bin %u", k_in_rates[r], pk);
        TC_PRINT("rate %u: 15 Hz peak at bin %u (%.2f Hz), %.2f mg\n",
                 k_in_rates[r], pk, (double)pk * df, (double)s_mag[pk]);
        zassert_true((s_mag[pk] > 84.0f) && (s_mag[pk] < 101.0f),
                     "rate %u: peak %f mg", k_in_rates[r], (double)s_mag[pk]);
        first = (uint32_t)ceil(3.0 / df);
        for (i = first; i < bins; i++)
        {
            if ((i + 3U < pk) || (i > pk + 3U))
            {
                zassert_true(s_mag[i] < 1.0f, "rate %u bin %u: %f mg",
                             k_in_rates[r], i, (double)s_mag[i]);
            }
        }
    }
}

/** Each axis is computed from its own samples. */
ZTEST(dsp, test_axes_independent)
{
    const tone_t   tx = { 15.0, 200.0 };
    const tone_t   ty = { 30.0, 200.0 };
    const tone_t   tz = { 45.0, 200.0 };
    const tone_t  *tones[DSP_AXES] = { &tx, &ty, &tz };
    const uint32_t n_t[DSP_AXES]   = { 1U, 1U, 1U };
    const double   off[DSP_AXES]   = { 0.0, 0.0, mg_to_counts(1000.0) };
    const double   f[DSP_AXES]     = { 15.0, 30.0, 45.0 };
    uint32_t       a;
    uint32_t       bins = dsp_band_bins(3200U, 200U);
    double         df   = 3200.0 / (double)DSP_FFT_N;

    zassert_equal(dsp_spec_init(&s_spec, 3200U, LSB_PER_G), DSP_OK, "");
    gen(3200U, 0U, DSP_FFT_N, tones, n_t, off, 0.0);
    dsp_spec_push(&s_spec, s_in, DSP_FFT_N, 0);
    for (a = 0U; a < DSP_AXES; a++)
    {
        zassert_equal(dsp_spec_compute(&s_spec, a, s_mag, bins), DSP_OK, "");
        zassert_equal(peak_bin(2U, bins), (uint32_t)((f[a] / df) + 0.5),
                      "axis %u", a);
    }
}

/** Window timing, frame counter, and drops when the consumer is late. */
ZTEST(dsp, test_frames_timing_and_overrun)
{
    const tone_t  *tones[DSP_AXES] = { NULL, NULL, NULL };
    const uint32_t n_t[DSP_AXES]   = { 0U, 0U, 0U };
    const double   off[DSP_AXES]   = { 0.0, 0.0, 0.0 };
    const int64_t  t0   = 1000000000LL;
    const uint32_t step = 100U;
    dsp_frame_info_t info;
    uint32_t       i;
    int64_t        expect;

    zassert_equal(dsp_spec_init(&s_spec, 3200U, LSB_PER_G), DSP_OK, "");
    gen(3200U, 0U, step, tones, n_t, off, 10.0);
    zassert_false(dsp_spec_ready(&s_spec, NULL), "empty");
    zassert_equal(dsp_spec_compute(&s_spec, 0U, s_mag, 10U),
                  DSP_ERR_NOT_READY, "");

    /* Three windows without a consumer: the first waits, two drop. */
    for (i = 0U; i < (3U * DSP_FFT_N) + 50U; i += step)
    {
        dsp_spec_push(&s_spec, s_in, step,
                      t0 + (((int64_t)i * 1000000LL) / 3200LL));
    }
    zassert_equal(s_spec.frames, 3U, "frames");
    zassert_equal(s_spec.overruns, 2U, "overruns");
    zassert_true(dsp_spec_ready(&s_spec, &info), "");
    zassert_equal(info.frame, 0U, "oldest kept");
    zassert_equal(info.t_us, t0, "t of first sample");

    dsp_spec_release(&s_spec);
    zassert_false(dsp_spec_ready(&s_spec, NULL), "released");
    for (; i < (5U * DSP_FFT_N); i += step)
    {
        dsp_spec_push(&s_spec, s_in, step,
                      t0 + (((int64_t)i * 1000000LL) / 3200LL));
    }
    zassert_true(dsp_spec_ready(&s_spec, &info), "");
    zassert_equal(info.frame, 3U, "frame after the drops");
    expect = t0 + ((3LL * DSP_FFT_N * 1000000LL) / 3200LL);
    zassert_true((info.t_us >= expect - 1) && (info.t_us <= expect + 1),
                 "t %lld", (long long)info.t_us);
}

ZTEST(dsp, test_bad_params)
{
    zassert_equal(dsp_spec_init(&s_spec, 800U, LSB_PER_G), DSP_ERR_PARAM, "");
    zassert_equal(dsp_spec_init(&s_spec, 3200U, 0U), DSP_ERR_PARAM, "");
    zassert_equal(dsp_spec_init(NULL, 3200U, LSB_PER_G), DSP_ERR_PARAM, "");
    zassert_equal(dsp_spec_init(&s_spec, 3200U, LSB_PER_G), DSP_OK, "");
    zassert_equal(dsp_spec_compute(&s_spec, 3U, s_mag, 10U), DSP_ERR_PARAM,
                  "axis");
    zassert_equal(dsp_spec_compute(&s_spec, 0U, s_mag, DSP_FFT_MAX_BINS + 1U),
                  DSP_ERR_PARAM, "bins");
    zassert_equal(dsp_dec_init(&s_dec, 3200U, 150U), DSP_ERR_PARAM, "out");
    zassert_equal(dsp_dec_init(&s_dec, 800U, 200U), DSP_ERR_PARAM, "in");
    zassert_equal(dsp_dec_init(NULL, 3200U, 200U), DSP_ERR_PARAM, "");
}

ZTEST(dsp, test_magnitude_encoding)
{
    zassert_equal(dsp_mag_lin(0.0f), 0U, "");
    zassert_equal(dsp_mag_lin(-3.0f), 0U, "negative");
    zassert_equal(dsp_mag_lin(12.34f), 123U, "0.1 mg units");
    zassert_equal(dsp_mag_lin(6553.5f), 65535U, "top");
    zassert_equal(dsp_mag_lin(9000.0f), 65535U, "saturated");
    zassert_equal(dsp_mag_lin(NAN), 0U, "NaN");

    zassert_equal(dsp_mag_log(0.005f), 0U, "below floor");
    zassert_equal(dsp_mag_log(0.01f), 0U, "floor");
    zassert_equal(dsp_mag_log(0.1f), 40U, "+20 dB");
    zassert_equal(dsp_mag_log(1.0f), 80U, "+40 dB");
    zassert_equal(dsp_mag_log(100.0f), 160U, "+80 dB");
    zassert_equal(dsp_mag_log(1.4125f), 86U, "+43 dB");
    zassert_equal(dsp_mag_log(1.0e6f), 255U, "saturated");
}

/* ---- Raw preview: low-pass and decimation ------------------------------ */

/**
 * Gain in dB of a tone of 10000 counts on x through in_rate -> out_rate,
 * from output RMS over whole cycles once the filters have settled.
 */
static double dec_gain_db(uint32_t in_rate, uint32_t out_rate, double f_hz)
{
    const tone_t   tone = { f_hz, 10000.0 };
    const tone_t  *tones[DSP_AXES] = { &tone, NULL, NULL };
    const uint32_t n_t[DSP_AXES]   = { 1U, 0U, 0U };
    const double   off[DSP_AXES]   = { 0.0, 0.0, 0.0 };
    uint32_t       n_in = in_rate * 4U;
    size_t         n_out = 0U;
    size_t         used = 0U;
    uint32_t       skip;
    uint32_t       count;
    uint32_t       cycles;
    uint32_t       i;
    double         sum = 0.0;
    double         v;

    zassert_equal(dsp_dec_init(&s_dec, in_rate, out_rate), DSP_OK, "");
    gen(in_rate, 0U, n_in, tones, n_t, off, 0.0);
    while (used < n_in)
    {
        size_t chunk = ((n_in - used) < 97U) ? (n_in - used) : 97U;

        used += dsp_dec_push(&s_dec, &s_in[used * DSP_AXES], chunk, s_out,
                             MAX_OUT, &n_out);
    }

    skip  = (uint32_t)((2ULL * dsp_dec_delay_us(&s_dec) * out_rate) /
                       1000000ULL) + 2U;
    count = (uint32_t)n_out - skip;
    /* Whole cycles of the output frequency, when there are some. */
    cycles = (uint32_t)(((double)count * f_hz) / (double)out_rate);
    if ((cycles >= 4U) && (f_hz < ((double)out_rate / 2.0)))
    {
        count = (uint32_t)((((double)cycles * (double)out_rate) / f_hz) +
                           0.5);
    }
    for (i = skip; i < (skip + count); i++)
    {
        v = (double)s_out[i * DSP_AXES];
        sum += v * v;
    }
    return 20.0 * log10(sqrt(sum / (double)count) /
                        (tone.amp / sqrt(2.0)));
}

/** 0 .. 0.4 x output rate within 0.1 dB, for all 6 rate pairs. */
ZTEST(dsp, test_dec_passband)
{
    uint32_t r;
    uint32_t o;
    uint32_t k;
    double   f[3];
    double   g;
    double   worst = 0.0;

    for (r = 0U; r < 2U; r++)
    {
        for (o = 0U; o < 3U; o++)
        {
            f[0] = 5.0;
            f[1] = 15.0;
            f[2] = 0.4 * (double)k_out_rates[o];
            for (k = 0U; k < 3U; k++)
            {
                g = dec_gain_db(k_in_rates[r], k_out_rates[o], f[k]);
                zassert_true(fabs(g) <= 0.1, "%u -> %u Hz, %.1f Hz: %.3f dB",
                             k_in_rates[r], k_out_rates[o], f[k], g);
                worst = (fabs(g) > worst) ? fabs(g) : worst;
            }
        }
    }
    TC_PRINT("passband: worst deviation %.4f dB\n", worst);
}

/**
 * At least 60 dB down from 0.5 x output rate, including tones that would
 * fold onto the wheel band (190 Hz -> 10 Hz at 200 Hz, 790 Hz -> 10 Hz at
 * 800 Hz) and tones above the 800 Hz stage.
 */
ZTEST(dsp, test_dec_stopband_and_aliases)
{
    uint32_t r;
    uint32_t o;
    uint32_t k;
    double   f[8];
    double   out;
    double   g;
    double   worst = -200.0;

    for (r = 0U; r < 2U; r++)
    {
        for (o = 0U; o < 3U; o++)
        {
            out  = (double)k_out_rates[o];
            f[0] = 0.52 * out;
            f[1] = 0.75 * out;
            f[2] = 0.95 * out;
            f[3] = out - 10.0;        /* folds to 10 Hz at the output  */
            f[4] = 610.0;
            f[5] = 790.0;             /* folds to 10 Hz at 800 Hz      */
            f[6] = 1000.0;
            f[7] = 1590.0;            /* folds to 10 Hz at 800 Hz too  */
            for (k = 0U; k < 8U; k++)
            {
                if (f[k] >= ((double)k_in_rates[r] / 2.0))
                {
                    continue;         /* Not a valid input tone.       */
                }
                g = dec_gain_db(k_in_rates[r], k_out_rates[o], f[k]);
                zassert_true(g <= -60.0, "%u -> %u Hz, %.1f Hz: %.1f dB",
                             k_in_rates[r], k_out_rates[o], f[k], g);
                worst = (g > worst) ? g : worst;
            }
        }
    }
    TC_PRINT("stopband: weakest attenuation %.1f dB\n", -worst);
}

/** The raw preview at 200 Hz is the same whatever the recording rate. */
ZTEST(dsp, test_dec_same_response_both_rates)
{
    double g1600 = dec_gain_db(1600U, 200U, 15.0);
    double g3200 = dec_gain_db(3200U, 200U, 15.0);

    TC_PRINT("15 Hz: %.4f dB at 1600, %.4f dB at 3200\n", g1600, g3200);
    zassert_true(fabs(g1600 - g3200) < 0.01, "%.4f vs %.4f dB", g1600, g3200);
    g1600 = dec_gain_db(1600U, 200U, 70.0);
    g3200 = dec_gain_db(3200U, 200U, 70.0);
    zassert_true(fabs(g1600 - g3200) < 0.01, "70 Hz: %.4f vs %.4f dB",
                 g1600, g3200);
}

/** Output does not depend on how the input is split. */
ZTEST(dsp, test_dec_chunking)
{
    static int16_t ref[MAX_OUT * DSP_AXES];
    const tone_t   tx = { 15.0, 3000.0 };
    const tone_t   ty = { 40.0, 2000.0 };
    const tone_t   tz = { 300.0, 1000.0 };
    const tone_t  *tones[DSP_AXES] = { &tx, &ty, &tz };
    const uint32_t n_t[DSP_AXES]   = { 1U, 1U, 1U };
    const double   off[DSP_AXES]   = { 100.0, -200.0, 1024.0 };
    const uint32_t n_in = 3200U;
    size_t         n_ref = 0U;
    size_t         n_out = 0U;
    size_t         used;

    gen(3200U, 0U, n_in, tones, n_t, off, 20.0);

    zassert_equal(dsp_dec_init(&s_dec, 3200U, 200U), DSP_OK, "");
    used = dsp_dec_push(&s_dec, s_in, n_in, ref, MAX_OUT, &n_ref);
    zassert_equal(used, n_in, "");
    zassert_equal(n_ref, 200U, "1 s at 200 Hz");

    /* One sample per call. */
    zassert_equal(dsp_dec_init(&s_dec, 3200U, 200U), DSP_OK, "");
    for (used = 0U; used < n_in; used++)
    {
        zassert_equal(dsp_dec_push(&s_dec, &s_in[used * DSP_AXES], 1U,
                                   s_out, MAX_OUT, &n_out), 1U, "");
    }
    zassert_equal(n_out, n_ref, "same count");
    zassert_mem_equal(s_out, ref, n_ref * DSP_AXES * sizeof(int16_t),
                      "same samples");

    /* All three axes carry their own signal: z keeps its offset. */
    zassert_within(ref[(150U * DSP_AXES) + 2U], 1024, 30, "z offset");
}

/** A full output buffer stops input at a block boundary, nothing lost. */
ZTEST(dsp, test_dec_out_cap)
{
    static int16_t ref[MAX_OUT * DSP_AXES];
    const tone_t   tx = { 15.0, 3000.0 };
    const tone_t   ty = { 40.0, 2000.0 };
    const tone_t   tz = { 300.0, 1000.0 };
    const tone_t  *tones[DSP_AXES] = { &tx, &ty, &tz };
    const uint32_t n_t[DSP_AXES]   = { 1U, 1U, 1U };
    const double   off[DSP_AXES]   = { 100.0, -200.0, 1024.0 };
    const uint32_t n_in = 3200U;
    size_t         n_ref = 0U;
    size_t         n_out;
    size_t         total = 0U;
    size_t         used  = 0U;
    size_t         got;
    uint32_t       rounds = 0U;

    gen(3200U, 0U, n_in, tones, n_t, off, 20.0);
    zassert_equal(dsp_dec_init(&s_dec, 3200U, 200U), DSP_OK, "");
    zassert_equal(dsp_dec_push(&s_dec, s_in, n_in, ref, MAX_OUT, &n_ref),
                  n_in, "");

    /* Room for exactly one block (8 samples at 200 Hz) per call. */
    zassert_equal(dsp_dec_init(&s_dec, 3200U, 200U), DSP_OK, "");
    while (used < n_in)
    {
        n_out = 0U;
        got = dsp_dec_push(&s_dec, &s_in[used * DSP_AXES], n_in - used,
                           &s_out[total * DSP_AXES], 8U, &n_out);
        zassert_true(n_out <= 8U, "cap respected");
        used  += got;
        total += n_out;
        rounds++;
        zassert_true(rounds < 1000U, "progress");
    }
    zassert_equal(total, n_ref, "same count");
    zassert_mem_equal(s_out, ref, n_ref * DSP_AXES * sizeof(int16_t),
                      "same samples");

    /* Too small for any block: consumes up to the block edge, then stops. */
    zassert_equal(dsp_dec_init(&s_dec, 3200U, 200U), DSP_OK, "");
    n_out = 0U;
    got = dsp_dec_push(&s_dec, s_in, n_in, s_out, 7U, &n_out);
    zassert_equal(got, s_dec.block_in - 1U, "stops before the block");
    zassert_equal(n_out, 0U, "");
}

/** The reported delay matches where an impulse comes out. */
ZTEST(dsp, test_dec_delay)
{
    uint32_t r;
    uint32_t o;
    uint32_t i;
    uint32_t pk;
    uint32_t pos = 1000U;
    size_t   n_out;
    size_t   n_in;
    double   t_expect;
    double   t_peak;

    for (r = 0U; r < 2U; r++)
    {
        for (o = 0U; o < 3U; o++)
        {
            n_in = k_in_rates[r] * 2U;
            (void)memset(s_in, 0, n_in * DSP_AXES * sizeof(int16_t));
            s_in[pos * DSP_AXES] = 30000;
            zassert_equal(dsp_dec_init(&s_dec, k_in_rates[r], k_out_rates[o]),
                          DSP_OK, "");
            n_out = 0U;
            zassert_equal(dsp_dec_push(&s_dec, s_in, n_in, s_out, MAX_OUT,
                                       &n_out), n_in, "");
            pk = 0U;
            for (i = 0U; i < n_out; i++)
            {
                if (s_out[i * DSP_AXES] > s_out[pk * DSP_AXES])
                {
                    pk = i;
                }
            }
            TC_PRINT("%u -> %u Hz: delay %u us\n", k_in_rates[r],
                     k_out_rates[o], dsp_dec_delay_us(&s_dec));
            t_expect = ((double)pos / (double)k_in_rates[r]) +
                       ((double)dsp_dec_delay_us(&s_dec) / 1.0e6);
            t_peak   = (double)pk / (double)k_out_rates[o];
            zassert_true(fabs(t_peak - t_expect) <=
                         (1.0 / (double)k_out_rates[o]),
                         "%u -> %u: peak %.4f s, expected %.4f s",
                         k_in_rates[r], k_out_rates[o], t_peak, t_expect);
        }
    }
}

ZTEST_SUITE(dsp, NULL, NULL, NULL, NULL, NULL);
