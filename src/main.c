/**
 * @file    main.c
 * @brief   SISMO node firmware entry point.
 *
 * ADXL313 streaming at 3200 Hz with hardware INT1 timestamps (step 5),
 * recording to the flash log (step 6), TMP1075 one-shot temperature,
 * command protocol over USB CDC-ACM (step 7) and BLE, with the live
 * preview over BLE (step 8).
 * Prints a rate and loss check and a temperature every minute on the
 * console (J-Link virtual COM port), which also carries the bench shell
 * (bench_shell.c).
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#include <errno.h>
#include <stdint.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <app_version.h>

#include "preview.h"
#include "pulse_in.h"
#include "proto_service.h"
#include "recorder.h"
#include "sampling.h"
#include "temp_sensor.h"
#include "ts_capture.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

/** Status line period in milliseconds. */
#define MAIN_STATUS_PERIOD_MS   (1000U)

/** Rate and loss check, and temperature reading, every N periods. */
#define MAIN_CHECK_EVERY        (60U)

/** FIFO depth: entries at or above this mean samples may be lost. */
#define MAIN_FIFO_FULL          (32U)

/* One-shot TMP1075 reading, logged. */
static void prv_temp_report(void)
{
    int32_t milli = 0;
    int32_t rc    = temp_sensor_read(&milli);

    if (rc == -ENODEV)
    {
        LOG_WRN("TMP1075 not present");
    }
    else if (rc != 0)
    {
        LOG_ERR("TMP1075 read failed (%d)", rc);
    }
    else
    {
        LOG_INF("TMP1075: %s%d.%03d C", (milli < 0) ? "-" : "",
                (int)(((milli < 0) ? -milli : milli) / 1000),
                (int)(((milli < 0) ? -milli : milli) % 1000));
    }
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
                   (s->time_steps == 0U) && (s->max_entries < MAIN_FIFO_FULL) && (s->edges > 1U);

    LOG_INF("RATE %u.%03u Hz (HFXO timer), %u.%03u Hz (LFXO clock), "
            "diff %d ppm, over %u samples / %u us",
            (unsigned int)(hf / 1000U), (unsigned int)(hf % 1000U),
            (unsigned int)(lf / 1000U), (unsigned int)(lf % 1000U),
            (int)ppm, (unsigned int)s->rate_samples,
            (unsigned int)s->rate_span_us);
    LOG_INF("LOSS CHECK %s: overruns %u, queue drops %u, bus errors %u, "
            "missed edges %u, time steps %u, max FIFO entries %u",
            ok ? "PASS" : "FAIL", s->overruns, s->queue_drops,
            s->bus_errors, s->missed_edges, s->time_steps, s->max_entries);
}

int main(void)
{
    sampling_stats_t s;
    proto_config_t   cfg;
    uint32_t         tick = 0U;
    int32_t          rc;

    LOG_INF("SISMO node %s (%s)", APP_VERSION_STRING, CONFIG_BOARD_TARGET);
    LOG_INF("CPU clock %u MHz", (unsigned int)(SystemCoreClock / 1000000U));

    prv_temp_report();

    /* Rate and range from the saved configuration (SET_RATE, SET_RANGE). */
    (void)proto_service_load_config(&cfg);
    rc = sampling_start((cfg.rate_hz == 1600U) ? ADXL313_ODR_1600HZ :
                                                 ADXL313_ODR_3200HZ,
                        (adxl313_range_t)cfg.range);
    if (rc != 0)
    {
        LOG_ERR("sampling start failed (%d)", rc);
    }

    /* After sampling: the recorder attaches to the sampling sink. A log
     * failure leaves sampling running. */
    if (recorder_init() != 0)
    {
        LOG_ERR("recorder not available");
    }
    /* After the recorder: commands work on its log store. */
    else if (proto_service_start() != 0)
    {
        LOG_ERR("command protocol not available");
    }
    else if (preview_start() != 0)
    {
        LOG_ERR("live preview not available");
    }
    else
    {
        /* commands over USB and BLE, preview over BLE */
    }

#if defined(CONFIG_SISMO_SYNC_PULSE)
    if (pulse_in_init() != 0)
    {
        LOG_ERR("sync pulse input not available");
    }
#endif

    for (;;)
    {
        (void)k_msleep(MAIN_STATUS_PERIOD_MS);
        tick++;

        if ((tick % MAIN_CHECK_EVERY) == 0U)
        {
            if (rc == 0)
            {
                sampling_stats_get(&s);
                prv_check_report(&s);
            }
            prv_temp_report();
        }
    }

    return 0;
}
