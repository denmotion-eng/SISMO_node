/**
 * @file    sampling.c
 * @brief   ADXL313 FIFO streaming with INT1 watermark and hardware
 *          timestamps (step 5).
 *
 * Flow:
 *   INT1 rising edge -> DPPI latches the HFXO timer (ts_capture)
 *                    -> GPIO ISR queues { edge time, system cycles }
 *   sampling thread  -> reads INT_SOURCE (overrun), drains the FIFO
 *
 * The first edge after start-up is discarded: the FIFO may have filled
 * or overrun before INT1 was enabled, so that edge is not a clean
 * "watermark reached" edge. The second edge is the time reference.
 */

#include <errno.h>
#include <string.h>

#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "adxl313.h"
#include "adxl313_port_zephyr.h"
#include "samp_check.h"
#include "sampling.h"
#include "timebase.h"
#include "ts_capture.h"

LOG_MODULE_REGISTER(sampling, LOG_LEVEL_INF);

#define ACCEL_NODE  DT_ALIAS(accel0)

#if !DT_NODE_HAS_STATUS_OKAY(ACCEL_NODE)
#error "Devicetree alias accel0 (ADXL313) is missing or disabled"
#endif

/* Absolute nRF pin number of INT1 (port * 32 + pin), from devicetree. */
#define INT1_ABS_PIN                                                    \
    ((DT_PROP(DT_GPIO_CTLR(ACCEL_NODE, int1_gpios), port) * 32U) +      \
     DT_GPIO_PIN(ACCEL_NODE, int1_gpios))

/* FIFO watermark: INT1 every 16 samples (5 ms at 3200 Hz). The other 16
 * FIFO slots give 5 ms of margin for thread latency before an overrun. */
#define SAMPLING_WATERMARK      (16U)

#define SAMPLING_STACK_SIZE     (1536U)
#define SAMPLING_PRIORITY       (K_PRIO_COOP(2))
#define SAMPLING_QUEUE_DEPTH    (8U)

/* If no edge arrives within this time, check INT1 by polling: a missed
 * edge would otherwise stop the stream (INT1 stays high). */
#define SAMPLING_EDGE_TIMEOUT_MS (50U)

#define SAMPLING_NS_PER_US      (1000LL)
#define SAMPLING_NS_PER_S       (1000000000LL)

typedef struct
{
    uint32_t t_hf;  /**< HFXO timer at the edge (hardware capture) */
    uint32_t t_lf;  /**< System clock cycles in the ISR (LFXO RTC)  */
} edge_msg_t;

static adxl313_port_zephyr_t s_port;
static adxl313_t             s_dev;

static const struct spi_dt_spec  s_spi =
    SPI_DT_SPEC_GET(ACCEL_NODE,
                    SPI_OP_MODE_MASTER | SPI_WORD_SET(8U) | SPI_TRANSFER_MSB);
static const struct gpio_dt_spec s_int1 =
    GPIO_DT_SPEC_GET(ACCEL_NODE, int1_gpios);

K_MSGQ_DEFINE(s_edge_q, sizeof(edge_msg_t), SAMPLING_QUEUE_DEPTH, 4);
static K_THREAD_STACK_DEFINE(s_samp_stack, SAMPLING_STACK_SIZE);
static struct k_thread   s_thread;

static struct k_spinlock s_stats_lock;
static sampling_stats_t  s_stats;
static uint32_t          s_queue_drops;  /* written in ISR only */

static adxl313_raw_t     s_fifo_buf[ADXL313_FIFO_MAX_ENTRIES];
static adxl313_raw_t     s_last;
static sampling_sink_t   s_sink;
static sampling_sink_t   s_tap;      /* live preview (step 8) */
static uint16_t          s_rate_hz = 3200U;
static uint8_t           s_range;
static uint32_t          s_timer0;  /* timer value at the time reference */
static int64_t           s_up0_us;  /* uptime at that moment, us         */
static volatile bool     s_ts_ok;   /* the timestamp timer runs           */

/* Requests run by the sampling thread, so the SPI sequence and the timing
 * state stay in one thread. One request at a time (s_req_lock). */
#define SAMPLING_REQ_NONE       (0)
#define SAMPLING_REQ_CONFIGURE  (1)
#define SAMPLING_REQ_READ_ID    (2)
#define SAMPLING_REQ_TIMEOUT_MS (1000U)

static K_MUTEX_DEFINE(s_req_lock);
static K_SEM_DEFINE(s_req_done, 0, 1);
static atomic_t          s_req;
static adxl313_odr_t     s_req_odr;
static adxl313_range_t   s_req_range;
static adxl313_id_t      s_req_id;
static int32_t           s_req_rc;

/* ---- Private helpers --------------------------------------------------- */

static void prv_int1_handler(void *user)
{
    edge_msg_t msg;

    (void)user;

    msg.t_hf = ts_capture_edge();
    msg.t_lf = k_cycle_get_32();

    if (k_msgq_put(&s_edge_q, &msg, K_NO_WAIT) != 0)
    {
        s_queue_drops++;
    }
}

/* Sample period in ns: measured as soon as two clean edges exist, the
 * nominal rate before. The ADXL313 runs about 3 % fast (step 5). */
static int64_t prv_period_ns(void)
{
    int64_t t;

    if ((s_stats.rate_samples > 0U) && (s_stats.rate_span_us > 0U))
    {
        t = (int64_t)((s_stats.rate_span_us * SAMPLING_NS_PER_US) /
                      s_stats.rate_samples);
    }
    else
    {
        t = SAMPLING_NS_PER_S / (int64_t)s_rate_hz;
    }
    return t;
}

/* Hand n samples to the sink, in chunks, first sample at *t_ns. *lost and
 * *step go with the first chunk, then are cleared. */
static void prv_emit(const adxl313_raw_t *buf, uint32_t n, int64_t *t_ns,
                     int64_t period_ns, uint32_t *lost, bool *step)
{
    sampling_chunk_t chunk;
    sampling_sink_t  sink = s_sink;
    sampling_sink_t  tap  = s_tap;
    uint32_t         done = 0U;
    uint32_t         m;

    while (done < n)
    {
        m = n - done;
        if (m > SAMPLING_CHUNK_MAX)
        {
            m = SAMPLING_CHUNK_MAX;
        }
        if ((sink != NULL) || (tap != NULL))
        {
            chunk.t_first_us  = timebase_from_local(*t_ns / SAMPLING_NS_PER_US,
                                                    &chunk.synced);
            chunk.lost_before = *lost;
            chunk.time_step   = *step;
            chunk.period_ns   = (uint32_t)period_ns;
            chunk.n           = (uint16_t)m;
            (void)memcpy(chunk.s, &buf[done], (size_t)m * sizeof(buf[0]));
            if (sink != NULL)
            {
                sink(&chunk);
            }
            if (tap != NULL)
            {
                tap(&chunk);
            }
        }
        *lost  = 0U;
        *step  = false;
        *t_ns += (int64_t)m * period_ns;
        done  += m;
    }
}

/*
 * Drain the FIFO until INT1 is low, emitting each pass. *t_ns is the time
 * of the first sample to be read; on return, of the next one.
 * *t_end is the timer just before the last INT1 check: INT1 was low then,
 * so any edge captured earlier was consumed by this drain (an edge can
 * occur mid-read when a new sample lifts the FIFO back to the watermark).
 * Returns samples read, or -1 on a bus error.
 */
static int32_t prv_drain(uint8_t *max_entries, uint32_t *redrains,
                         int64_t *t_ns, uint32_t *lost, bool *step,
                         bool emit, uint32_t *t_end)
{
    adxl313_status_t st;
    uint8_t          entries = 0U;
    size_t           n       = 0U;
    uint32_t         total   = 0U;
    uint32_t         pass    = 0U;
    int64_t          period  = prv_period_ns();

    do
    {
        st = adxl313_fifo_entries(&s_dev, &entries);
        if (st == ADXL313_OK)
        {
            if (entries > *max_entries)
            {
                *max_entries = entries;
            }
            st = adxl313_fifo_read(&s_dev, s_fifo_buf,
                                   ADXL313_FIFO_MAX_ENTRIES, &n);
        }
        if (st != ADXL313_OK)
        {
            return -1;
        }
        if (emit)
        {
            prv_emit(s_fifo_buf, (uint32_t)n, t_ns, period, lost, step);
        }
        if (n > 0U)
        {
            s_last = s_fifo_buf[n - 1U];
        }
        total += (uint32_t)n;
        if (pass > 0U)
        {
            (*redrains)++;
        }
        pass++;
        *t_end = ts_capture_now();
    } while ((adxl313_port_zephyr_int1_get(&s_port) == 1) && (pass < 4U));

    return (int32_t)total;
}

/* Timer value to local ns since boot, extended past the 32-bit wrap. */
static int64_t prv_local_ns(uint64_t hf_ext_us)
{
    return (s_up0_us + (int64_t)hf_ext_us) * SAMPLING_NS_PER_US;
}

static void prv_make_cfg(adxl313_odr_t odr, adxl313_range_t range,
                         adxl313_config_t *cfg)
{
    (void)memset(cfg, 0, sizeof(*cfg));
    cfg->odr            = odr;
    cfg->low_power      = false;
    cfg->range          = range;
    cfg->full_res       = true;
    cfg->i2c_disable    = true;
    cfg->fifo.mode      = ADXL313_FIFO_STREAM;
    cfg->fifo.watermark = SAMPLING_WATERMARK;
}

/* Run a pending request in the sampling thread. Returns true if the timing
 * state must restart (rate or range changed). */
static bool prv_run_request(void)
{
    adxl313_config_t cfg;
    uint8_t          int_en = 0U;
    int32_t          rc     = 0;
    bool             restart = false;
    k_spinlock_key_t key;

    if (atomic_get(&s_req) == SAMPLING_REQ_READ_ID)
    {
        rc = (adxl313_read_id(&s_dev, &s_req_id) == ADXL313_OK) ? 0 : -EIO;
    }
    else
    {
        /* Stop the watermark interrupt, reconfigure, restart streaming. */
        prv_make_cfg(s_req_odr, s_req_range, &cfg);
        if (adxl313_reg_write(&s_dev, ADXL313_REG_INT_ENABLE, &int_en, 1U) !=
            ADXL313_OK)
        {
            rc = -EIO;
        }
        if ((rc == 0) && (adxl313_init(&s_dev, &cfg) != ADXL313_OK))
        {
            rc = -EIO;
        }
        int_en = ADXL313_INT_WATERMARK;
        if ((rc == 0) &&
            (adxl313_reg_write(&s_dev, ADXL313_REG_INT_ENABLE, &int_en, 1U) !=
             ADXL313_OK))
        {
            rc = -EIO;
        }
        if (rc == 0)
        {
            s_rate_hz = (s_req_odr == ADXL313_ODR_3200HZ) ? 3200U : 1600U;
            s_range   = (uint8_t)s_req_range;
        }
        /* New rate: measured period, edges and counters start again. */
        k_msgq_purge(&s_edge_q);
        key = k_spin_lock(&s_stats_lock);
        (void)memset(&s_stats, 0, sizeof(s_stats));
        k_spin_unlock(&s_stats_lock, key);
        restart = true;
        LOG_INF("reconfigured: %u Hz, range code %u (%d)", s_rate_hz,
                s_range, rc);
    }

    s_req_rc = rc;
    (void)atomic_set(&s_req, SAMPLING_REQ_NONE);
    k_sem_give(&s_req_done);
    return restart;
}

static int32_t prv_request(int32_t kind)
{
    int32_t rc;

    k_sem_reset(&s_req_done);
    (void)atomic_set(&s_req, kind);
    if (k_sem_take(&s_req_done, K_MSEC(SAMPLING_REQ_TIMEOUT_MS)) != 0)
    {
        (void)atomic_set(&s_req, SAMPLING_REQ_NONE);
        rc = -ETIMEDOUT;
    }
    else
    {
        rc = s_req_rc;
    }
    return rc;
}

static void prv_thread(void *p1, void *p2, void *p3)
{
    edge_msg_t   msg;
    edge_msg_t   prev     = { 0U, 0U };
    bool         primed   = false;
    bool         have_prev = false;
    bool         have_ref = false;
    bool         have_next = false;
    uint64_t     span_hf  = 0U;
    uint64_t     span_lf  = 0U;
    uint64_t     hf_ext   = 0U;   /* edge time, us since the timer ref  */
    int64_t      t_ns     = 0;    /* time of the next sample to read    */
    int64_t      next_ns  = 0;    /* predicted from the previous drain  */
    int64_t      period;
    int64_t      diff     = 0;
    uint32_t     lost     = 0U;
    uint32_t     lost_now = 0U;
    bool         step     = false;
    bool         step_now = false;
    samp_check_t chk;
    bool         have_diff = false;
    int32_t      diff_us;
    uint8_t      src      = 0U;
    uint8_t      max_ent  = 0U;
    uint32_t     redrains = 0U;
    int32_t      got;
    bool         is_edge;
    bool         stale    = false;
    bool         have_end = false;
    uint32_t     drain_end = 0U;  /* timer at the last INT1-low check  */
    k_spinlock_key_t key;

    (void)p1;
    (void)p2;
    (void)p3;

    for (;;)
    {
        is_edge = (k_msgq_get(&s_edge_q, &msg,
                              K_MSEC(SAMPLING_EDGE_TIMEOUT_MS)) == 0);
        if ((atomic_get(&s_req) != SAMPLING_REQ_NONE) && prv_run_request())
        {
            /* Rate or range changed: start timing from scratch, the first
             * edge after this is discarded again. */
            primed    = false;
            have_ref  = false;
            have_next = false;
            have_end  = false;
            span_hf   = 0U;
            span_lf   = 0U;
            max_ent   = 0U;
            redrains  = 0U;
            continue;
        }
        stale = false;
        if (is_edge && have_end && ((int32_t)(msg.t_hf - drain_end) < 0))
        {
            /* Edge during the previous drain, already consumed: not a
             * watermark time. Drain only if INT1 is high again. */
            stale   = true;
            is_edge = false;
            key = k_spin_lock(&s_stats_lock);
            s_stats.stale_edges++;
            k_spin_unlock(&s_stats_lock, key);
        }
        if (!is_edge && (adxl313_port_zephyr_int1_get(&s_port) != 1))
        {
            continue;  /* idle, nothing pending */
        }

        if (adxl313_int_source(&s_dev, &src) != ADXL313_OK)
        {
            key = k_spin_lock(&s_stats_lock);
            s_stats.bus_errors++;
            k_spin_unlock(&s_stats_lock, key);
            continue;
        }

        /* Time of the first sample this drain will read. */
        period = prv_period_ns();
        if (is_edge)
        {
            /* Chained from the previous edge (5 ms apart), so the 32-bit timer
             * wrap (71 min) never matters, also after a reconfigure. */
            hf_ext = have_prev ? (hf_ext + (uint32_t)(msg.t_hf - prev.t_hf)) :
                              (uint64_t)(uint32_t)(msg.t_hf - s_timer0);
        }
        if (is_edge && ((src & ADXL313_INT_OVERRUN) == 0U))
        {
            /* At the edge the FIFO holds exactly `watermark` samples; the
             * newest arrived at the edge. */
            t_ns = prv_local_ns(hf_ext) -
                   ((int64_t)(SAMPLING_WATERMARK - 1U) * period);
        }
        else if (is_edge)
        {
            /* Overrun: the FIFO is full of the newest 32 samples, the last
             * one about now. */
            t_ns = prv_local_ns(hf_ext +
                                (uint32_t)(ts_capture_now() - msg.t_hf)) -
                   ((int64_t)(ADXL313_FIFO_DEPTH - 1U) * period);
        }
        else
        {
            t_ns = next_ns;  /* missed edge: continue the previous drain */
        }

        /* Samples missing between the previous drain and this one, or a
         * step back: more samples counted than time allows. The edge time
         * is kept either way, and the block restarts at it. */
        lost      = 0U;
        step      = false;
        have_diff = false;
        if (have_next && have_ref)
        {
            diff      = t_ns - next_ns;
            have_diff = true;
            samp_check_drain(diff, period, (src & ADXL313_INT_OVERRUN) != 0U,
                             s_stats.rate_samples > 0U, &chk);
            lost = chk.lost;
            step = chk.step;
        }

        lost_now = lost;  /* prv_emit() clears lost and step once passed on */
        step_now = step;
        got = prv_drain(&max_ent, &redrains, &t_ns, &lost, &step, primed,
                        &drain_end);
        have_end = (got >= 0);
        next_ns   = t_ns;
        have_next = primed;

        key = k_spin_lock(&s_stats_lock);
        if (got < 0)
        {
            s_stats.bus_errors++;
            have_next = false;
        }
        else if (!primed)
        {
            /* First edge: discard, start clean on the next one. */
            primed = true;
        }
        else
        {
            if (is_edge)
            {
                if (have_ref)
                {
                    span_hf += (uint64_t)(uint32_t)(msg.t_hf - prev.t_hf);
                    span_lf += (uint64_t)(uint32_t)(msg.t_lf - prev.t_lf);
                    s_stats.rate_samples = s_stats.samples;
                    s_stats.rate_span_us = span_hf;
                    s_stats.rate_span_lf = span_lf;
                }
                else
                {
                    have_ref = true;
                    max_ent  = 0U;  /* start-up fill does not count */
                    redrains = 0U;
                }
                s_stats.edges++;
            }
            else if (!stale)
            {
                /* INT1 high with no edge: a missed edge. */
                s_stats.missed_edges++;
            }
            else
            {
                /* Stale edge with INT1 high: its real edge is queued. */
            }

            if (have_ref)
            {
                s_stats.samples += (uint64_t)(uint32_t)got;
                s_stats.lost    += lost_now;
                if (lost_now > 0U)
                {
                    s_stats.lost_events++;
                }
                if (step_now)
                {
                    s_stats.time_steps++;
                }
                if (have_diff)
                {
                    diff_us = (int32_t)(diff / SAMPLING_NS_PER_US);
                    if ((s_stats.edges <= 2U) || (diff_us < s_stats.diff_min_us))
                    {
                        s_stats.diff_min_us = diff_us;
                    }
                    if ((s_stats.edges <= 2U) || (diff_us > s_stats.diff_max_us))
                    {
                        s_stats.diff_max_us = diff_us;
                    }
                }
                if ((src & ADXL313_INT_OVERRUN) != 0U)
                {
                    s_stats.overruns++;
                }
                s_stats.last = s_last;
            }
        }
        if (is_edge)
        {
            prev      = msg;
            have_prev = true;
        }
        s_stats.max_entries = (uint32_t)max_ent;
        s_stats.redrains   += redrains;
        redrains            = 0U;
        s_stats.queue_drops = s_queue_drops;
        k_spin_unlock(&s_stats_lock, key);

        if (step_now && primed && have_ref && (got >= 0))
        {
            LOG_WRN("time step back %d us (%d periods), INT_SOURCE 0x%02x, "
                    "%d samples read", (int)(diff / SAMPLING_NS_PER_US),
                    (int)(diff / period), (unsigned int)src, (int)got);
        }
    }
}

/* ---- Public API -------------------------------------------------------- */

int32_t sampling_start(adxl313_odr_t odr, adxl313_range_t range)
{
    adxl313_bus_t    bus;
    adxl313_id_t     id;
    adxl313_status_t st;
    int32_t          rc;
    uint8_t          int_en = ADXL313_INT_WATERMARK;
    adxl313_config_t cfg;

    if ((odr != ADXL313_ODR_1600HZ) && (odr != ADXL313_ODR_3200HZ))
    {
        return -EINVAL;
    }
    prv_make_cfg(odr, range, &cfg);
    s_rate_hz = (odr == ADXL313_ODR_3200HZ) ? 3200U : 1600U;
    s_range   = (uint8_t)range;

    rc = adxl313_port_zephyr_init(&s_port, &s_spi, &s_int1);
    if (rc != 0)
    {
        LOG_ERR("port init failed (%d)", rc);
        return rc;
    }

    adxl313_port_zephyr_get_bus(&s_port, &bus);
    if (adxl313_attach(&s_dev, &bus) != ADXL313_OK)
    {
        return -EINVAL;
    }

    st = adxl313_read_id(&s_dev, &id);
    if (st != ADXL313_OK)
    {
        LOG_ERR("ID read failed (%d)", (int)st);
        return -EIO;
    }
    LOG_INF("ADXL313 DEVID_0 0x%02X (exp 0x%02X), DEVID_1 0x%02X "
            "(exp 0x%02X), PARTID 0x%02X (exp 0x%02X), REVID 0x%02X",
            id.devid_0, ADXL313_DEVID_0_VAL, id.devid_1, ADXL313_DEVID_1_VAL,
            id.part_id, ADXL313_PART_ID_VAL, id.rev_id);

    st = adxl313_init(&s_dev, &cfg);
    if (st != ADXL313_OK)
    {
        LOG_ERR("ADXL313 init failed (%d)", (int)st);
        return -EIO;
    }

    k_thread_create(&s_thread, s_samp_stack, K_THREAD_STACK_SIZEOF(s_samp_stack),
                    prv_thread, NULL, NULL, NULL, SAMPLING_PRIORITY, 0,
                    K_NO_WAIT);
    (void)k_thread_name_set(&s_thread, "sampling");

    /* Edge interrupt first: it allocates the GPIOTE IN channel that the
     * hardware timestamp connects to. */
    rc = adxl313_port_zephyr_int1_enable(&s_port, prv_int1_handler, NULL);
    if (rc == 0)
    {
        rc = ts_capture_init(s_int1.port, (uint32_t)INT1_ABS_PIN);
        if (rc != 0)
        {
            LOG_ERR("timestamp init failed (%d)", rc);
        }
        else
        {
            ts_capture_ref(&s_timer0, &s_up0_us);
            s_ts_ok = true;
        }
    }
    else
    {
        LOG_ERR("INT1 enable failed (%d)", rc);
    }

    /* Watermark on INT1 (INT_MAP = 0 after init): streaming starts. */
    if ((rc == 0) &&
        (adxl313_reg_write(&s_dev, ADXL313_REG_INT_ENABLE, &int_en, 1U) !=
         ADXL313_OK))
    {
        rc = -EIO;
    }

    if (rc == 0)
    {
        LOG_INF("streaming: %s Hz, range code %u, watermark %u, SPI %u Hz",
                (odr == ADXL313_ODR_3200HZ) ? "3200" : "1600",
                (unsigned int)range, SAMPLING_WATERMARK,
                (unsigned int)s_spi.config.frequency);
    }

    return rc;
}

void sampling_stats_get(sampling_stats_t *stats)
{
    k_spinlock_key_t key;

    if (stats != NULL)
    {
        key    = k_spin_lock(&s_stats_lock);
        *stats = s_stats;
        k_spin_unlock(&s_stats_lock, key);
    }
}

int32_t sampling_raw_to_mg(const adxl313_raw_t *raw, adxl313_mg_t *mg)
{
    return (adxl313_raw_to_mg(&s_dev, raw, mg) == ADXL313_OK) ? 0 : -EINVAL;
}

void sampling_set_sink(sampling_sink_t sink)
{
    s_sink = sink;
}

void sampling_set_tap(sampling_sink_t tap)
{
    s_tap = tap;
}

uint16_t sampling_rate_hz(void)
{
    return s_rate_hz;
}

uint8_t sampling_range(void)
{
    return s_range;
}

uint16_t sampling_lsb_per_g(void)
{
    return s_dev.lsb_per_g;
}

int32_t sampling_configure(uint16_t rate_hz, uint8_t range)
{
    int32_t rc;

    if (((rate_hz != 1600U) && (rate_hz != 3200U)) ||
        (range > (uint8_t)ADXL313_RANGE_4G))
    {
        return -EINVAL;
    }
    if ((rate_hz == s_rate_hz) && (range == s_range))
    {
        return 0;
    }

    (void)k_mutex_lock(&s_req_lock, K_FOREVER);
    s_req_odr   = (rate_hz == 3200U) ? ADXL313_ODR_3200HZ : ADXL313_ODR_1600HZ;
    s_req_range = (adxl313_range_t)range;
    rc = prv_request(SAMPLING_REQ_CONFIGURE);
    (void)k_mutex_unlock(&s_req_lock);

    return rc;
}

int64_t sampling_local_us(void)
{
    int64_t up_us = (int64_t)k_ticks_to_us_floor64((uint64_t)k_uptime_ticks());
    int64_t t;

    if (!s_ts_ok)
    {
        t = up_us;
    }
    else
    {
        /* The timer gives the exact count since the reference; the uptime
         * (about 15 ppm off) only picks its 71.6 min wrap. Same arithmetic
         * as the edge chain in the sampling thread: timer - s_timer0. */
        t = s_up0_us +
            timebase_extend_us(up_us - s_up0_us, ts_capture_now() - s_timer0);
    }
    return t;
}

bool sampling_local_from_timer(uint32_t timer, int64_t *local_us)
{
    int64_t up_us;

    if (!s_ts_ok || (local_us == NULL))
    {
        return false;
    }
    up_us     = (int64_t)k_ticks_to_us_floor64((uint64_t)k_uptime_ticks());
    *local_us = s_up0_us + timebase_extend_us(up_us - s_up0_us, timer - s_timer0);
    return true;
}

int32_t sampling_read_id(adxl313_id_t *id)
{
    int32_t rc;

    if (id == NULL)
    {
        return -EINVAL;
    }
    (void)k_mutex_lock(&s_req_lock, K_FOREVER);
    rc = prv_request(SAMPLING_REQ_READ_ID);
    if (rc == 0)
    {
        *id = s_req_id;
    }
    (void)k_mutex_unlock(&s_req_lock);

    return rc;
}
