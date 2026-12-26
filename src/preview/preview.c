/**
 * @file    preview.c
 * @brief   Live preview in the firmware (plan step 8).
 *
 *   sampling (coop, highest) -> prv_tap(): copy into s_q, never wait
 *   preview thread (preempt 8, lowest of the app) -> pv_push()
 *       -> ble_transport_send(BLE_CH_PREVIEW, K_NO_WAIT)
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

#include "ble_transport.h"
#include "preview.h"
#include "sampling.h"

LOG_MODULE_REGISTER(preview, LOG_LEVEL_INF);

#define PV_STACK_SIZE   (2048U)
#define PV_PRIORITY     (K_PRIO_PREEMPT(8))   /* below protocol (7)  */
#define PV_QUEUE_DEPTH  (24U)                 /* ~170 ms at 3200 Hz  */
#define PV_WAIT_MS      (250U)

/* The engine reads samples as x y z int16 triplets. */
BUILD_ASSERT(sizeof(adxl313_raw_t) == (3U * sizeof(int16_t)),
             "adxl313_raw_t must be three packed int16");

K_MSGQ_DEFINE(s_q, sizeof(sampling_chunk_t), PV_QUEUE_DEPTH, 8);
static K_THREAD_STACK_DEFINE(s_stack, PV_STACK_SIZE);
static struct k_thread   s_thread;

static pv_engine_t       s_pv;        /* preview thread only */
static struct k_spinlock s_lock;
static pv_config_t       s_cfg;       /* under s_lock         */
static uint32_t          s_cfg_gen;   /* under s_lock         */
static atomic_t          s_active;
static atomic_t          s_gap;
static atomic_t          s_queue_drops;

/* Sampling thread: must not block. */
static void prv_tap(const sampling_chunk_t *chunk)
{
    if (atomic_get(&s_active) == 0)
    {
        return;
    }
    if (k_msgq_put(&s_q, chunk, K_NO_WAIT) != 0)
    {
        (void)atomic_inc(&s_queue_drops);
        atomic_set(&s_gap, 1);
    }
}

static bool prv_emit(void *ctx, const uint8_t *frame, size_t len)
{
    (void)ctx;
    return ble_transport_send(BLE_CH_PREVIEW, frame, len, K_NO_WAIT) == 0;
}

static void prv_configure(const pv_config_t *cfg)
{
    uint32_t emitted = s_pv.emitted;
    uint32_t dropped = s_pv.dropped;
    uint32_t resets  = s_pv.resets;
    uint8_t  seq     = s_pv.seq;
    uint32_t frame   = s_pv.frame_no;

    if (pv_init(&s_pv, cfg, sampling_rate_hz(), sampling_lsb_per_g()) != 0)
    {
        LOG_ERR("preview config refused (mode %u, rate %u Hz)", cfg->mode,
                sampling_rate_hz());
        /* Engine idle until the next change, not retried every chunk. */
        s_pv.rate_hz = sampling_rate_hz();
    }
    /* Counters and the event stream continue across a reconfiguration. */
    s_pv.emitted  = emitted;
    s_pv.dropped  = dropped;
    s_pv.resets   = resets + 1U;
    s_pv.seq      = seq;
    s_pv.frame_no = frame;
}

static void prv_thread(void *p1, void *p2, void *p3)
{
    sampling_chunk_t c;
    pv_config_t      cfg;
    uint32_t         gen = UINT32_MAX;
    uint32_t         now_gen;
    k_spinlock_key_t key;
    bool             gap;

    (void)p1;
    (void)p2;
    (void)p3;

    for (;;)
    {
        if (k_msgq_get(&s_q, &c, K_MSEC(PV_WAIT_MS)) != 0)
        {
            continue;
        }
        key     = k_spin_lock(&s_lock);
        now_gen = s_cfg_gen;
        cfg     = s_cfg;
        k_spin_unlock(&s_lock, key);
        if ((now_gen != gen) || (sampling_rate_hz() != s_pv.rate_hz))
        {
            gen = now_gen;
            prv_configure(&cfg);
        }
        gap = (atomic_set(&s_gap, 0) != 0) || (c.lost_before > 0U) ||
              c.time_step;
        pv_push(&s_pv, (const int16_t *)(const void *)c.s, c.n,
                c.t_first_us, c.period_ns, gap, ble_transport_max_frame(),
                prv_emit, NULL);
    }
}

int32_t preview_start(void)
{
    sampling_set_tap(prv_tap);
    k_thread_create(&s_thread, s_stack, K_THREAD_STACK_SIZEOF(s_stack),
                    prv_thread, NULL, NULL, NULL, PV_PRIORITY, 0, K_NO_WAIT);
    (void)k_thread_name_set(&s_thread, "preview");
    return 0;
}

void preview_set_config(const pv_config_t *cfg)
{
    k_spinlock_key_t key;

    if (cfg == NULL)
    {
        return;
    }
    key = k_spin_lock(&s_lock);
    if (memcmp(&s_cfg, cfg, sizeof(s_cfg)) != 0)
    {
        s_cfg = *cfg;
        s_cfg_gen++;
    }
    k_spin_unlock(&s_lock, key);
}

void preview_set_active(bool active)
{
    atomic_val_t was = atomic_set(&s_active, active ? 1 : 0);

    if (active && (was == 0))
    {
        atomic_set(&s_gap, 1);   /* old samples: start the windows again */
        LOG_INF("preview on");
    }
    else if (!active && (was != 0))
    {
        LOG_INF("preview off");
    }
    else
    {
        /* no change */
    }
}

void preview_stats_get(preview_stats_t *st)
{
    if (st == NULL)
    {
        return;
    }
    /* Read without a lock: monotonic counters, display only. */
    st->emitted     = s_pv.emitted;
    st->dropped     = s_pv.dropped;
    st->queue_drops = (uint32_t)atomic_get(&s_queue_drops);
    st->resets      = s_pv.resets;
    st->active      = (atomic_get(&s_active) != 0);
}
