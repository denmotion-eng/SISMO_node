/**
 * @file    log_flash.h
 * @brief   Flash backend interface used by the block log.
 *
 * The log never calls a flash driver directly. A backend fills in this
 * structure: the in-memory fake for host tests, the DK's QSPI MX25R64 in
 * step 6, the W25Q512JV later. Offsets are bytes from the start of the log
 * partition, so 4-byte addressing stays inside the backend.
 *
 * NOR rules the log relies on:
 * - erase sets bytes to 0xFF, in whole 4096-byte sectors;
 * - program can only clear bits (1 -> 0) and does not need page alignment
 *   (the backend splits writes at page boundaries if the part needs it).
 */

#ifndef LOG_FLASH_H
#define LOG_FLASH_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    /** Read len bytes at offset. Return 0 on success. */
    int32_t (*read)(void *ctx, uint32_t offset, uint8_t *buf, size_t len);
    /** Program len bytes at offset. Return 0 on success. */
    int32_t (*program)(void *ctx, uint32_t offset, const uint8_t *buf,
                       size_t len);
    /** Erase len bytes at offset; both multiples of 4096. The log also asks
     *  for 65536 bytes at 65536-aligned offsets (RD-2): the backend should
     *  use a 64 KB block erase there, so the partition should start on a
     *  64 KB boundary. Return 0 on success. */
    int32_t (*erase)(void *ctx, uint32_t offset, size_t len);
    void     *ctx;
    uint32_t  size;  /**< Partition size in bytes, a multiple of 4096 */
} log_flash_t;

#ifdef __cplusplus
}
#endif

#endif /* LOG_FLASH_H */
