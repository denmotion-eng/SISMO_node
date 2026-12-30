/**
 * @file    pulse_in.c
 * @brief   Bench sync pulse input (TS-6). See pulse_in.h.
 *
 * The edge is latched by hardware (CAPTURE[3]); the GPIO interrupt only
 * reads the latch, and a work item converts it and logs:
 *   PULSE n local <us since boot> utc <us> synced <0|1> state <sync_state>
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#include <errno.h>

#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "pulse_in.h"
#include "sampling.h"
#include "timebase.h"
#include "ts_capture.h"

LOG_MODULE_REGISTER(pulse_in, LOG_LEVEL_INF);

#define PI_USER_NODE    DT_PATH(zephyr_user)

#if !DT_NODE_HAS_PROP(PI_USER_NODE, sync_pulse_gpios)
#error "zephyr,user sync-pulse-gpios is missing (board overlay)"
#endif

#define PI_ABS_PIN                                                        \
    ((DT_PROP(DT_GPIO_CTLR(PI_USER_NODE, sync_pulse_gpios), port) * 32U) + \
     DT_GPIO_PIN(PI_USER_NODE, sync_pulse_gpios))

static const struct gpio_dt_spec s_pin =
    GPIO_DT_SPEC_GET(PI_USER_NODE, sync_pulse_gpios);

static struct gpio_callback s_cb;
static struct k_work        s_work;
static uint32_t             s_timer;    /* latched in the ISR */
static uint32_t             s_edges;
static uint32_t             s_overrun;  /* edge before the last was logged */
static volatile bool        s_busy;

static void prv_work(struct k_work *w)
{
    timebase_status_t st;
    int64_t           local = 0;
    int64_t           utc   = 0;
    bool              synced = false;
    uint32_t          timer;
    uint32_t          n;
    unsigned int      key;

    (void)w;
    key   = irq_lock();
    timer = s_timer;
    n     = s_edges;
    irq_unlock(key);

    if (sampling_local_from_timer(timer, &local))
    {
        utc = timebase_from_local(local, &synced);
    }
    timebase_status(sampling_local_us(), &st);
    s_busy = false;
    LOG_INF("PULSE %u local %lld utc %lld synced %u state %u since %u "
            "overrun %u", (unsigned int)n, (long long)local, (long long)utc,
            synced ? 1U : 0U, (unsigned int)st.state,
            (unsigned int)st.ms_since_sync, (unsigned int)s_overrun);
}

static void prv_edge(const struct device *dev, struct gpio_callback *cb,
                     gpio_port_pins_t pins)
{
    (void)dev;
    (void)cb;
    (void)pins;
    if (s_busy)
    {
        s_overrun++;
        return;
    }
    s_timer = ts_capture_pulse();
    s_edges++;
    s_busy = true;
    (void)k_work_submit(&s_work);
}

int32_t pulse_in_init(void)
{
    int32_t rc;

    if (!gpio_is_ready_dt(&s_pin))
    {
        return -ENODEV;
    }
    rc = gpio_pin_configure_dt(&s_pin, GPIO_INPUT);
    if (rc == 0)
    {
        /* Allocates the pin's GPIOTE IN channel, which the DPPI link uses. */
        rc = gpio_pin_interrupt_configure_dt(&s_pin, GPIO_INT_EDGE_BOTH);
    }
    if (rc == 0)
    {
        k_work_init(&s_work, prv_work);
        gpio_init_callback(&s_cb, prv_edge, BIT(s_pin.pin));
        rc = gpio_add_callback(s_pin.port, &s_cb);
    }
    if (rc == 0)
    {
        rc = ts_capture_pulse_init(s_pin.port, PI_ABS_PIN);
    }
    if (rc == 0)
    {
        LOG_INF("sync pulse input on P%u.%02u, TIMER2 CAPTURE[3]",
                (unsigned int)(PI_ABS_PIN / 32U),
                (unsigned int)(PI_ABS_PIN % 32U));
    }
    return rc;
}
