/**
 * @file    anchor.c
 * @brief   Connection anchor points, the mirrored controller clock and its
 *          tie to the sample clock (step 9, sync method D). See anchor.h.
 *
 * Adapted from the NCS v3.4.3 sample samples/bluetooth/conn_time_sync
 * (src/peripheral.c on_vs_evt() and peripheral_start(), and
 * src/controller_time_nrf53_app.c rtc_config() and
 * controller_time_us_get(); LicenseRef-Nordic-5-Clause). Only the RTC
 * mirror is taken, not the sample's TIMER.
 *
 * Tie (step 9a, SISMO_receiver docs/clocks.md section 6 (a)): once a
 * second the mirror's COMPARE[0] is set a few ticks ahead; its event
 * captures TIMER2 (the sample clock) through DPPI. So each pair is (RTC
 * tick, TIMER2 local us) at one instant, and tie_fit.c maps anchor times
 * onto local time with a line fit over the last pairs.
 *
 * Debug log (CONFIG_SISMO_ANCHOR_SPIKE_LOG): the anchor of every event
 * whose counter is a multiple of 32, and every tie pair, for offline
 * checks (spike TS-8, step 9a).
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#include <errno.h>

#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/init.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/barrier.h>

#include <bluetooth/hci_vs_sdc.h>
#include <hal/nrf_ipc.h>
#include <helpers/nrfx_gppi.h>
#include <nrfx_rtc.h>

#include "anchor.h"
#include "anchor_ring.h"
#include "sampling.h"
#include "tie_fit.h"
#include "ts_capture.h"

LOG_MODULE_REGISTER(anchor, LOG_LEVEL_INF);

/* Debug log: one event in 32 (about 1 s at 30 ms). */
#define ANCHOR_SPIKE_EVERY      (32U)
/* IPC channel the net core triggers when its RTC0 starts (ipc_radio.conf,
 * MPSL_TRIGGER_IPC_TASK_ON_RTC_START_CHANNEL). */
#define ANCHOR_IPC_CH           (4U)
/* 24-bit RTC at 32768 Hz: one overflow every 512 s. */
#define ANCHOR_RTC_BITS         (24U)
#define ANCHOR_RTC_MASK         ((1UL << ANCHOR_RTC_BITS) - 1UL)
#define ANCHOR_RTC_HALF         (1UL << (ANCHOR_RTC_BITS - 1U))
/* Tie: one pair a second; COMPARE set this many ticks ahead (the RTC needs
 * at least 2). */
#define ANCHOR_TIE_MS           (1000)
#define ANCHOR_TIE_AHEAD        (3)

static nrfx_rtc_t        s_rtc = NRFX_RTC_INSTANCE(NRF_RTC0);
static volatile uint32_t s_rtc_wraps;
static bool              s_rtc_ok;

static struct k_spinlock s_lock;
static anchor_ring_t     s_ring;        /* under s_lock: recent anchors */
static tie_fit_t         s_tie_pub;     /* under s_lock: readers' copy */

/* Tie work (system workqueue only). */
static tie_fit_t               s_tie;
static bool                    s_tie_armed;
static int64_t                 s_tie_ticks;
static uint32_t                s_tie_pairs;
static uint32_t                s_tie_missed;
static struct k_work_delayable s_tie_work;

/* ---- Mirrored controller clock ----------------------------------------- */

/*
 * Connect an event to a task through DPPI. A soft reset (the REBOOT
 * command, then MCUboot, step 10b) can leave an endpoint subscribed or
 * published from the previous boot, and nrfx then refuses it (-EINVAL):
 * nothing else uses these endpoints, so a leftover is cleared and logged.
 */
static int prv_conn(uint32_t eep, uint32_t tep, nrfx_gppi_handle_t *h)
{
    int ech = nrfx_gppi_ep_channel_get(eep);
    int tch = nrfx_gppi_ep_channel_get(tep);

    if ((ech >= 0) || (tch >= 0))
    {
        LOG_WRN("DPPI left from the last boot: event on %d, task on %d: "
                "cleared", ech, tch);
        nrfx_gppi_ep_clear(eep);
        nrfx_gppi_ep_clear(tep);
    }
    return nrfx_gppi_conn_alloc(eep, tep, h);
}
static void prv_rtc_isr(nrf_rtc_event_t type, void *ctx)
{
    (void)ctx;
    if (type == NRF_RTC_EVENT_OVERFLOW)
    {
        s_rtc_wraps++;
    }
}

/* Before the net core starts (POST_KERNEL), so its RTC0 start clears ours
 * through IPC -> DPPI. */
static int prv_rtc_init(void)
{
    const nrfx_rtc_config_t cfg = NRFX_RTC_DEFAULT_CONFIG;
    nrfx_gppi_handle_t      h;
    int                     rc;

    rc = nrfx_rtc_init(&s_rtc, &cfg, prv_rtc_isr);
    if (rc != 0)
    {
        LOG_ERR("app RTC0 init failed (%d)", rc);
        return 0;   /* the node runs on; anchor times stay unmirrored */
    }
    IRQ_CONNECT(NRFX_IRQ_NUMBER_GET(NRF_RTC_INST_GET(0)), IRQ_PRIO_LOWEST,
                nrfx_rtc_irq_handler, &s_rtc, 0);
    nrfx_rtc_overflow_enable(&s_rtc, true);
    nrfx_rtc_tick_enable(&s_rtc, false);
    nrfx_rtc_enable(&s_rtc);

    nrf_ipc_receive_config_set(NRF_IPC, ANCHOR_IPC_CH,
                               BIT(ANCHOR_IPC_CH));
    rc = prv_conn(
        nrf_ipc_event_address_get(NRF_IPC, NRF_IPC_EVENT_RECEIVE_4),
        nrfx_rtc_task_address_get(&s_rtc, NRF_RTC_TASK_CLEAR), &h);
    if (rc < 0)
    {
        LOG_ERR("DPPI for the RTC mirror failed (%d)", rc);
        return 0;
    }
    nrfx_gppi_conn_enable(h);
    s_rtc_ok = true;
    return 0;
}

SYS_INIT(prv_rtc_init, POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT);

/* The mirror's 64-bit tick count. An overflow whose interrupt has not run
 * yet (pending event, counter back near 0) is counted here. */
static int64_t prv_rtc_ticks(void)
{
    uint32_t wraps;
    uint32_t ticks;
    bool     pending;

    do
    {
        wraps = s_rtc_wraps;
        barrier_isync_fence_full();
        ticks   = nrf_rtc_counter_get(s_rtc.p_reg);
        pending = nrf_rtc_event_check(s_rtc.p_reg, NRF_RTC_EVENT_OVERFLOW);
        barrier_isync_fence_full();
    } while (wraps != s_rtc_wraps);

    if (pending && (ticks < ANCHOR_RTC_HALF))
    {
        wraps++;
    }
    return ((int64_t)wraps << ANCHOR_RTC_BITS) + (int64_t)ticks;
}

uint64_t anchor_ctrl_time_us(void)
{
    if (!s_rtc_ok)
    {
        return 0U;
    }
    return (uint64_t)tie_ticks_to_us(prv_rtc_ticks());
}

/* ---- Tie to the sample clock ------------------------------------------- */

static void prv_tie_work(struct k_work *work)
{
    unsigned int key;
    int64_t      local = 0;
    int64_t      n;
    bool         got = false;

    (void)work;
    if (s_tie_armed)
    {
        if (nrf_rtc_event_check(s_rtc.p_reg, NRF_RTC_EVENT_COMPARE_0) &&
            sampling_local_from_timer(ts_capture_tie(), &local))
        {
            tie_add(&s_tie, s_tie_ticks, local);
            s_tie_pairs++;
            got = true;
        }
        else
        {
            s_tie_missed++;
        }
    }
    if (got)
    {
        k_spinlock_key_t k = k_spin_lock(&s_lock);

        s_tie_pub = s_tie;
        k_spin_unlock(&s_lock, k);
        if (IS_ENABLED(CONFIG_SISMO_ANCHOR_SPIKE_LOG))
        {
            LOG_INF("TIE tick %lld local %lld b %d ppb rms %d ns n %u "
                    "missed %u", (long long)s_tie_ticks, (long long)local,
                    (int)(s_tie.b * 1e9), (int)(s_tie.rms_us * 1e3),
                    (unsigned int)s_tie.n, (unsigned int)s_tie_missed);
        }
    }

    /* Arm the next pair: interrupts locked so the target stays ahead. */
    key = irq_lock();
    n   = prv_rtc_ticks();
    s_tie_ticks = n + ANCHOR_TIE_AHEAD;
    (void)nrfx_rtc_cc_set(&s_rtc, 0U,
                          (uint32_t)s_tie_ticks & ANCHOR_RTC_MASK, false);
    irq_unlock(key);
    s_tie_armed = true;

    (void)k_work_reschedule(&s_tie_work, K_MSEC(ANCHOR_TIE_MS));
}

static int32_t prv_tie_start(void)
{
    nrfx_gppi_handle_t h;
    int                rc;

    if (!s_rtc_ok)
    {
        return -ENODEV;
    }
    rc = prv_conn(
        nrfx_rtc_event_address_get(&s_rtc, NRF_RTC_EVENT_COMPARE_0),
        ts_capture_tie_task(), &h);
    if (rc < 0)
    {
        LOG_ERR("DPPI for the clock tie failed (%d)", rc);
        return (int32_t)rc;
    }
    nrfx_gppi_conn_enable(h);
    tie_init(&s_tie);
    k_work_init_delayable(&s_tie_work, prv_tie_work);
    (void)k_work_reschedule(&s_tie_work, K_NO_WAIT);
    return 0;
}

bool anchor_to_local(uint64_t ctrl_us, int64_t *local_us)
{
    k_spinlock_key_t key;
    bool             ok;

    key = k_spin_lock(&s_lock);
    ok  = tie_to_local(&s_tie_pub, ctrl_us, local_us);
    k_spin_unlock(&s_lock, key);
    return ok;
}

/* ---- Anchor point reports ---------------------------------------------- */

static bool prv_on_vs_evt(struct net_buf_simple *buf)
{
    const sdc_hci_subevent_vs_conn_anchor_point_update_report_t *evt;
    const uint8_t   *sub;
    k_spinlock_key_t key;
    uint64_t         now_us;

    sub = net_buf_simple_pull_mem(buf, sizeof(*sub));
    if (*sub != (uint8_t)SDC_HCI_SUBEVENT_VS_CONN_ANCHOR_POINT_UPDATE_REPORT)
    {
        return false;   /* not ours */
    }
    evt    = (const void *)buf->data;
    now_us = anchor_ctrl_time_us();

    key = k_spin_lock(&s_lock);
    anchor_ring_add(&s_ring, evt->event_counter, evt->anchor_point_us);
    k_spin_unlock(&s_lock, key);

    if (IS_ENABLED(CONFIG_SISMO_ANCHOR_SPIKE_LOG) &&
        ((evt->event_counter % ANCHOR_SPIKE_EVERY) == 0U))
    {
        int64_t local = -1;

        (void)anchor_to_local(evt->anchor_point_us, &local);
        LOG_INF("AP ev %u anchor %llu mirror %llu local %lld",
                (unsigned int)evt->event_counter,
                (unsigned long long)evt->anchor_point_us,
                (unsigned long long)now_us, (long long)local);
    }
    return true;
}

int32_t anchor_init(void)
{
    sdc_hci_cmd_vs_conn_anchor_point_update_event_report_enable_t en = {
        .enable = true
    };
    int rc;

    rc = bt_hci_register_vnd_evt_cb(prv_on_vs_evt);
    if (rc != 0)
    {
        LOG_ERR("vendor event callback not registered (%d)", rc);
        return (int32_t)rc;
    }
    rc = hci_vs_sdc_conn_anchor_point_update_event_report_enable(&en);
    if (rc != 0)
    {
        LOG_ERR("anchor point reports not enabled (%d)", rc);
        return (int32_t)rc;
    }
    LOG_INF("anchor point reports on, controller clock mirror %s, tie %s",
            s_rtc_ok ? "on" : "off",
            (prv_tie_start() == 0) ? "on" : "off");
    return 0;
}

bool anchor_find(uint16_t event_counter, uint64_t *anchor_us)
{
    k_spinlock_key_t key;
    bool             ok;

    key = k_spin_lock(&s_lock);
    ok  = anchor_ring_find(&s_ring, event_counter, anchor_us);
    k_spin_unlock(&s_lock, key);
    return ok;
}

void anchor_forget(void)
{
    k_spinlock_key_t key;

    key = k_spin_lock(&s_lock);
    anchor_ring_init(&s_ring);
    k_spin_unlock(&s_lock, key);
}
