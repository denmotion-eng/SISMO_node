/**
 * @file    log_flash_zephyr.h
 * @brief   Log flash backend on a Zephyr flash partition (step 6).
 *
 * Fills log_flash_t from the devicetree fixed partition labelled
 * "sismo_log". On the nRF5340 DK it lives on the onboard MX25R64 (QSPI);
 * the W25Q512JV later only needs another partition in the overlay.
 *
 * Every erase, program and read is timed, so erase speed can be measured
 * on the real part (RD-2).
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#ifndef LOG_FLASH_ZEPHYR_H
#define LOG_FLASH_ZEPHYR_H

#include <stdint.h>

#include "log_flash.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Timing of one kind of flash operation, in microseconds. */
typedef struct
{
    uint32_t count;
    uint32_t min_us;
    uint32_t max_us;
    uint64_t total_us;
    uint64_t bytes;
} log_flash_timing_t;

/** All timings since init (or the last reset of the counters). */
typedef struct
{
    log_flash_timing_t erase_4k;   /**< 4 KB sector erases       */
    log_flash_timing_t erase_64k;  /**< 64 KB block erases       */
    log_flash_timing_t program;    /**< Program calls            */
    log_flash_timing_t read;       /**< Read calls               */
    uint32_t           errors;     /**< Driver calls that failed */
} log_flash_stats_t;

/**
 * Open the partition and fill *flash.
 * @return 0 on success, negative errno otherwise.
 */
int32_t log_flash_zephyr_init(log_flash_t *flash);

/** Copy the timings (consistent snapshot). */
void log_flash_zephyr_stats(log_flash_stats_t *stats);

/** Clear the timings. */
void log_flash_zephyr_stats_reset(void);

/** Partition offset on the flash device and the device name, for logs. */
uint32_t    log_flash_zephyr_offset(void);
const char *log_flash_zephyr_device(void);

#ifdef __cplusplus
}
#endif

#endif /* LOG_FLASH_ZEPHYR_H */
