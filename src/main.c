/**
 * @file    main.c
 * @brief   SISMO node firmware entry point.
 *
 * Step 1 skeleton: prints a banner with the firmware version and a
 * periodic heartbeat over the log backend (J-Link virtual COM port on
 * the nRF5340 DK). Sampling, logging, DSP and transports are added in
 * later steps.
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#include <stdint.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <app_version.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

/** Heartbeat period in milliseconds. */
#define MAIN_HEARTBEAT_PERIOD_MS    (1000U)

int main(void)
{
    uint32_t beat = 0U;

    LOG_INF("SISMO node %s (%s)", APP_VERSION_STRING, CONFIG_BOARD_TARGET);

    for (;;)
    {
        beat++;
        LOG_INF("heartbeat %u, uptime %lld ms", beat, k_uptime_get());
        (void) k_msleep(MAIN_HEARTBEAT_PERIOD_MS);
    }

    return 0;
}
