/**
 * @file    main.c
 * @brief   SISMO node firmware entry point.
 *
 * Step 5 bring-up: ADXL313 FIFO streaming at 3200 Hz with INT1 watermark
 * interrupts and hardware edge timestamps, plus a TMP1075 one-shot
 * temperature reading. Prints a status line every second and a rate and
 * loss check every 10 s on the log backend (J-Link virtual COM port).
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <app_version.h>

#include "sampling.h"
#include "ts_capture.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

/** Status line period in milliseconds. */
#define MAIN_STATUS_PERIOD_MS   (1000U)

/** Rate and loss check, and temperature reading, every N status lines. */
#define MAIN_CHECK_EVERY        (10U)

/** FIFO depth: entries at or above this mean samples may be lost. */
#define MAIN_FIFO_FULL          (32U)

#define TEMP_NODE   DT_ALIAS(temp0)

#if DT_NODE_HAS_STATUS_OKAY(TEMP_NODE)
static const struct device *const s_temp_dev = DEVICE_DT_GET(TEMP_NODE);
#else
static const struct device *const s_temp_dev = NULL;
#endif

/* One-shot reading: the TMP1075 driver (shutdown-mode) starts a single
 * conversion on each fetch and leaves the sensor in shutdown. */
static void prv_temp_report(void)
{
    struct sensor_value val;
    int64_t             milli;
    int                 rc;

    if ((s_temp_dev == NULL) || !device_is_ready(s_temp_dev))
    {
        LOG_WRN("TMP1075 not present");
        return;
    }

    rc = sensor_sample_fetch(s_temp_dev);
    if (rc == 0)
    {
        rc = sensor_channel_get(s_temp_dev, SENSOR_CHAN_AMBIENT_TEMP, &val);
    }
    if (rc != 0)
    {
        LOG_ERR("TMP1075 read failed (%d)", rc);
        return;
    }

    milli = sensor_value_to_milli(&val);
    LOG_INF("TMP1075: %s%d.%03d C", (milli < 0) ? "-" : "",
            (int)(((milli < 0) ? -milli : milli) / 1000),
            (int)(((milli < 0) ? -milli : milli) % 1000));
}

/* Measured rate from the edge timestamps, in mHz. 0 if not enough data. */
static uint64_t prv_rate_mhz(uint64_t samples, uint64_t span, uint64_t hz)
{
    return (span == 0U) ? 0U : ((samples * hz * 1000U) / span);
}

static void prv_check_report(const sampling_stats_t *s)
{
    uint64_t hf = prv_rate_mhz(s->rate_samples, s->rate_span_us,
                               (uint64_t)TS_CAPTURE_HZ);
    uint64_t lf = prv_rate_mhz(s->rate_samples, s->rate_span_lf,
                               (uint64_t)sys_clock_hw_cycles_per_sec());
    int64_t  ppm = (hf == 0U) ? 0 :
        (((int64_t)lf - (int64_t)hf) * 1000000) / (int64_t)hf;
    bool     ok  = (s->overruns == 0U) && (s->queue_drops == 0U) &&
                   (s->bus_errors == 0U) && (s->missed_edges == 0U) &&
                   (s->max_entries < MAIN_FIFO_FULL) && (s->edges > 1U);

    LOG_INF("RATE %u.%03u Hz (HFXO timer), %u.%03u Hz (LFXO clock), "
            "diff %d ppm, over %u samples / %u us",
            (unsigned int)(hf / 1000U), (unsigned int)(hf % 1000U),
            (unsigned int)(lf / 1000U), (unsigned int)(lf % 1000U),
            (int)ppm, (unsigned int)s->rate_samples,
            (unsigned int)s->rate_span_us);
    LOG_INF("LOSS CHECK %s: overruns %u, queue drops %u, bus errors %u, "
            "missed edges %u, max FIFO entries %u",
            ok ? "PASS" : "FAIL", s->overruns, s->queue_drops,
            s->bus_errors, s->missed_edges, s->max_entries);
}

int main(void)
{
    sampling_stats_t s;
    adxl313_mg_t     mg = { 0, 0, 0 };
    uint32_t         tick = 0U;
    int32_t          rc;

    LOG_INF("SISMO node %s (%s)", APP_VERSION_STRING, CONFIG_BOARD_TARGET);

    prv_temp_report();

    rc = sampling_start(ADXL313_ODR_3200HZ, ADXL313_RANGE_2G);
    if (rc != 0)
    {
        LOG_ERR("sampling start failed (%d)", rc);
    }

    for (;;)
    {
        (void)k_msleep(MAIN_STATUS_PERIOD_MS);
        tick++;

        if (rc == 0)
        {
            sampling_stats_get(&s);
            (void)sampling_raw_to_mg(&s.last, &mg);
            LOG_INF("t=%us edges %u samples %u maxFIFO %u | "
                    "x %d y %d z %d mg",
                    tick, s.edges, (unsigned int)s.samples, s.max_entries,
                    (int)mg.x, (int)mg.y, (int)mg.z);
        }

        if ((tick % MAIN_CHECK_EVERY) == 0U)
        {
            if (rc == 0)
            {
                prv_check_report(&s);
            }
            prv_temp_report();
        }
    }

    return 0;
}
