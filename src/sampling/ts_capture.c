/**
 * @file    ts_capture.c
 * @brief   Hardware timestamp of the ADXL313 INT1 edge (RD-4).
 *
 * INT1 pin -> GPIOTE IN event -> DPPI channel -> TIMER TASKS_CAPTURE[0].
 * Software reads of the current time use TASKS_CAPTURE[1].
 * The LFXO-HFXO tie (step 9a) uses TASKS_CAPTURE[2], triggered by the
 * app RTC0 COMPARE[0] event (src/timesync/anchor.c).
 * The bench sync pulse (step 9d, TS-6) uses TASKS_CAPTURE[3], triggered
 * by the GPIOTE IN event of its pin (src/timesync/pulse_in.c).
 */

#include <errno.h>

#include <zephyr/devicetree.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <zephyr/drivers/gpio/gpio_nrf.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/onoff.h>

#include <helpers/nrfx_gppi.h>
#include <nrfx_gpiote.h>
#include <nrfx_timer.h>

#include "ts_capture.h"

#define TS_TIMER_NODE   DT_CHOSEN(sismo_ts_timer)

#if !DT_NODE_EXISTS(TS_TIMER_NODE)
#error "Devicetree chosen node sismo,ts-timer is missing"
#endif

#define TS_CC_EDGE      (NRF_TIMER_CC_CHANNEL0)
#define TS_CC_NOW       (NRF_TIMER_CC_CHANNEL1)
#define TS_CC_TIE       (NRF_TIMER_CC_CHANNEL2)
#define TS_CC_PULSE     (NRF_TIMER_CC_CHANNEL3)

/* HFXO start-up is about 0.3 ms on the DK; allow far more. */
#define TS_HFXO_WAIT_US     (100U)
#define TS_HFXO_TIMEOUT_US  (100000U)

static nrfx_timer_t       s_timer =
    NRFX_TIMER_INSTANCE(DT_REG_ADDR(TS_TIMER_NODE));
static struct onoff_client s_hfxo_cli;
static nrfx_gppi_handle_t  s_gppi;
static bool                s_ready;
static uint32_t            s_ref_timer;
static int64_t             s_ref_up_us;

/* ---- Private helpers --------------------------------------------------- */

/* The TIMER counts PCLK1M, derived from HFCLK. Without the crystal it runs
 * from HFINT, which is far less accurate: request HFXO and keep it on. */
static int32_t prv_hfxo_start(void)
{
    struct onoff_manager *mgr;
    int32_t               rc;
    int                   res    = 0;
    uint32_t              waited = 0U;

    mgr = z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);
    if (mgr == NULL)
    {
        return -ENODEV;
    }

    sys_notify_init_spinwait(&s_hfxo_cli.notify);
    rc = (int32_t)onoff_request(mgr, &s_hfxo_cli);
    if (rc < 0)
    {
        return rc;
    }

    /* sys_notify_fetch_result() returns -EAGAIN until the clock is on. */
    while (sys_notify_fetch_result(&s_hfxo_cli.notify, &res) == -EAGAIN)
    {
        if (waited >= TS_HFXO_TIMEOUT_US)
        {
            return -ETIMEDOUT;
        }
        k_busy_wait(TS_HFXO_WAIT_US);
        waited += TS_HFXO_WAIT_US;
    }

    return (int32_t)res;
}

/* ---- Public API -------------------------------------------------------- */

int32_t ts_capture_init(const struct device *gpio_port, uint32_t abs_pin)
{
    nrfx_gpiote_t *gpiote;
    uint8_t        ch  = 0U;
    uint32_t       eep;
    uint32_t       tep;
    int32_t        rc;
    const nrfx_timer_config_t cfg =
    {
        .frequency          = TS_CAPTURE_HZ,
        .mode               = NRF_TIMER_MODE_TIMER,
        .bit_width          = NRF_TIMER_BIT_WIDTH_32,
        .interrupt_priority = NRFX_TIMER_DEFAULT_CONFIG_IRQ_PRIORITY,
        .p_context          = NULL
    };

    if ((gpio_port == NULL) || s_ready)
    {
        return -EINVAL;
    }

    gpiote = (nrfx_gpiote_t *)gpio_nrf_gpiote_by_port_get(gpio_port);
    if (gpiote == NULL)
    {
        return -ENODEV;
    }

    /* The edge interrupt must already own a GPIOTE IN channel. */
    rc = (int32_t)nrfx_gpiote_channel_get(gpiote, (nrfx_gpiote_pin_t)abs_pin,
                                          &ch);
    if (rc != 0)
    {
        return -ENOENT;
    }

    rc = prv_hfxo_start();
    if (rc != 0)
    {
        return rc;
    }

    /* No handler: the timer runs without interrupts. */
    rc = (int32_t)nrfx_timer_init(&s_timer, &cfg, NULL);
    if (rc != 0)
    {
        return rc;
    }

    eep = nrfx_gpiote_in_event_address_get(gpiote,
                                           (nrfx_gpiote_pin_t)abs_pin);
    tep = nrfx_timer_capture_task_address_get(&s_timer, TS_CC_EDGE);
    rc  = (int32_t)nrfx_gppi_conn_alloc(eep, tep, &s_gppi);
    if (rc < 0)
    {
        return rc;
    }

    nrfx_gppi_conn_enable(s_gppi);
    nrfx_timer_enable(&s_timer);
    s_ref_up_us = (int64_t)k_ticks_to_us_floor64((uint64_t)k_uptime_ticks());
    s_ref_timer = ts_capture_now();
    s_ready = true;

    return 0;
}

uint32_t ts_capture_edge(void)
{
    return nrfx_timer_capture_get(&s_timer, TS_CC_EDGE);
}

uint32_t ts_capture_now(void)
{
    return nrfx_timer_capture(&s_timer, TS_CC_NOW);
}

uint32_t ts_capture_tie_task(void)
{
    return nrfx_timer_capture_task_address_get(&s_timer, TS_CC_TIE);
}

uint32_t ts_capture_tie(void)
{
    return nrfx_timer_capture_get(&s_timer, TS_CC_TIE);
}

void ts_capture_ref(uint32_t *timer, int64_t *uptime_us)
{
    if ((timer != NULL) && (uptime_us != NULL))
    {
        *timer     = s_ref_timer;
        *uptime_us = s_ref_up_us;
    }
}

int32_t ts_capture_pulse_init(const struct device *gpio_port,
                              uint32_t abs_pin)
{
    nrfx_gpiote_t      *gpiote;
    nrfx_gppi_handle_t  gppi;
    uint8_t             ch = 0U;
    int32_t             rc;

    if ((gpio_port == NULL) || !s_ready)
    {
        return -EINVAL;
    }
    gpiote = (nrfx_gpiote_t *)gpio_nrf_gpiote_by_port_get(gpio_port);
    if (gpiote == NULL)
    {
        return -ENODEV;
    }
    /* The pin's interrupt must already own a GPIOTE IN channel. */
    rc = (int32_t)nrfx_gpiote_channel_get(gpiote, (nrfx_gpiote_pin_t)abs_pin,
                                          &ch);
    if (rc != 0)
    {
        return -ENOENT;
    }
    rc = (int32_t)nrfx_gppi_conn_alloc(
        nrfx_gpiote_in_event_address_get(gpiote, (nrfx_gpiote_pin_t)abs_pin),
        nrfx_timer_capture_task_address_get(&s_timer, TS_CC_PULSE), &gppi);
    if (rc < 0)
    {
        return rc;
    }
    nrfx_gppi_conn_enable(gppi);
    return 0;
}

uint32_t ts_capture_pulse(void)
{
    return nrfx_timer_capture_get(&s_timer, TS_CC_PULSE);
}
