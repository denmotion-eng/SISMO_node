/**
 * @file    flash_fake.h
 * @brief   In-memory NOR flash for host tests.
 *
 * Behaves like NOR: erase sets 4 KB sectors to 0xFF, program can only
 * clear bits (the result is old AND new). It counts programs that try to
 * set a 0 bit back to 1 (writes without erase), so tests can assert the
 * log never does that. A simulated power loss stops the device after a
 * given number of programmed bytes, mid-operation.
 */

#ifndef FLASH_FAKE_H
#define FLASH_FAKE_H

#include <stdbool.h>
#include <stdint.h>

#include "log_flash.h"

typedef struct
{
    uint8_t  *mem;
    uint32_t  size;
    int64_t   budget;      /**< Bytes left before power loss; < 0: none */
    bool      dead;        /**< Powered off until flash_fake_power_on()  */
    uint32_t  violations;  /**< Programs that tried to set a bit to 1    */
    uint32_t  erases;      /**< Sectors erased (a 64 KB erase counts 16) */
    uint32_t  erase_calls; /**< Erase calls                              */
    uint32_t  erase_64k;   /**< Erase calls of 64 KB                     */
    uint32_t  programs;    /**< Program calls                            */
} flash_fake_t;

/** Initialise over mem (size bytes, erased) and fill the interface. */
void flash_fake_init(flash_fake_t *f, uint8_t *mem, uint32_t size,
                     log_flash_t *iface);

/** Lose power after `bytes` more programmed bytes (0: on the next one). */
void flash_fake_power_loss_after(flash_fake_t *f, int64_t bytes);

/** Power back on (no pending power loss). Memory content is kept. */
void flash_fake_power_on(flash_fake_t *f);

#endif /* FLASH_FAKE_H */
