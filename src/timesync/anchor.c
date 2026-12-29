/**
 * @file    anchor.c
 * @brief   Connection anchor points and the mirrored controller clock
 *          (step 9, sync method D). See anchor.h.
 *
 * Adapted from the NCS v3.4.3 sample samples/bluetooth/conn_time_sync
 * (src/peripheral.c on_vs_evt() and peripheral_start(), and
 * src/controller_time_nrf53_app.c rtc_config() and
 * controller_time_us_get(); LicenseRef-Nordic-5-Clause). Only the RTC
 * mirror is taken, not the sample's TIMER: 30.5 us steps are enough to
 * check the mirror; the beacon pairs use the anchor times themselves.
 *
 * Spike (TS-8, CONFIG_SISMO_ANCHOR_SPIKE_LOG): the anchor of every event
 * whose counter is a multiple of 32 is logged with the mirrored clock at
 * the report's arrival, to match with the receiver's log offline.
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#include <errno.h>

#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net_buf.h>
#include <zephyr/sys/barrier.h>

#include <bluetooth/hci_vs_sdc.h>
#include <hal/nrf_ipc.h>
#include <helpers/nrfx_gppi.h>
#include <nrfx_rtc.h>

#include "anchor.h"

LOG_MODULE_REGISTER(anchor, LOG_LEVEL_INF);

/* Spike log: one event in 32 (about 1 s at 30 ms). */
#define ANCHOR_SPIKE_EVERY      (32U)
/* IPC channel the net core triggers when its RTC0 starts (ipc_radio.conf,
 * MPSL_TRIGGER_IPC_TASK_ON_RTC_START_CHANNEL). */
#define ANCHOR_IPC_CH           (4U)
/* 24-bit RTC at 32768 Hz: one overflow every 512 s. */
#define ANCHOR_RTC_WRAP_US      (512000000ULL)
#define ANCHOR_RTC_FS_PER_TICK  (30517578125ULL)   /* femtoseconds */

static nrfx_rtc_t        s_rtc = NRFX_RTC_INSTANCE(NRF_RTC0);
static volatile uint32_t s_rtc_wraps;
static bool              s_rtc_ok;

static struct k_spinlock s_lock;
static bool              s_valid;
static uint16_t          s_counter;
static uint64_t          s_anchor_us;

/* ---- Mirrored controller clock ----------------------------------------- */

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
    rc = nrfx_gppi_conn_alloc(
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

uint64_t anchor_ctrl_time_us(void)
{
    uint32_t wraps;
    uint32_t ticks;

    if (!s_rtc_ok)
    {
        return 0U;
    }
    do
    {
        wraps = s_rtc_wraps;
        barrier_isync_fence_full();
        ticks = nrf_rtc_counter_get(s_rtc.p_reg);
        barrier_isync_fence_full();
    } while (wraps != s_rtc_wraps);

    return (((uint64_t)ticks * ANCHOR_RTC_FS_PER_TICK) / 1000000000ULL) +
           ((uint64_t)wraps * ANCHOR_RTC_WRAP_US);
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
    s_valid     = true;
    s_counter   = evt->event_counter;
    s_anchor_us = evt->anchor_point_us;
    k_spin_unlock(&s_lock, key);

    if (IS_ENABLED(CONFIG_SISMO_ANCHOR_SPIKE_LOG) &&
        ((evt->event_counter % ANCHOR_SPIKE_EVERY) == 0U))
    {
        LOG_INF("AP ev %u anchor %llu mirror %llu",
                (unsigned int)evt->event_counter,
                (unsigned long long)evt->anchor_point_us,
                (unsigned long long)now_us);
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
    LOG_INF("anchor point reports on, controller clock mirror %s",
            s_rtc_ok ? "on" : "off");
    return 0;
}

bool anchor_last(uint16_t *event_counter, uint64_t *anchor_us)
{
    k_spinlock_key_t key;
    bool             ok;

    if ((event_counter == NULL) || (anchor_us == NULL))
    {
        return false;
    }
    key = k_spin_lock(&s_lock);
    ok  = s_valid;
    if (ok)
    {
        *event_counter = s_counter;
        *anchor_us     = s_anchor_us;
    }
    k_spin_unlock(&s_lock, key);
    return ok;
}
