/**
 * @file    log_format.h
 * @brief   Flash log block format v1 (docs/log_format.md, section 3).
 *
 * A block is 4096 bytes: a 40-byte header and 676 samples of 6 bytes.
 * This module only encodes and checks blocks in RAM; it does no flash I/O.
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#ifndef LOG_FORMAT_H
#define LOG_FORMAT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Geometry ---------------------------------------------------------- */

#define LOG_BLOCK_SIZE          (4096U)
#define LOG_HDR_LEN             (40U)
#define LOG_SAMPLE_LEN          (6U)
#define LOG_SAMPLES_PER_BLOCK   (676U)

/** Partition blocks 0-1: session index; 2-3: reserved; log starts at 4. */
#define LOG_INDEX_SECTORS       (2U)
#define LOG_FIRST_LOG_BLOCK     (4U)

/* ---- Header constants -------------------------------------------------- */

#define LOG_BLOCK_MAGIC         (0x4B4C4253UL)  /* "SBLK" in flash */
#define LOG_FORMAT_VERSION      (1U)

/** Block flags (log_format.md 3.2). */
#define LOG_FLAG_TIME_SYNCED    (0x0001U)
#define LOG_FLAG_SESSION_END    (0x0002U)
#define LOG_FLAG_GAP            (0x0004U)
#define LOG_FLAG_SYNC_DEGRADED  (0x0008U)

/** ADXL313 range codes, as in DATA_FORMAT[1:0]. */
#define LOG_RANGE_MAX           (3U)

/** Module status codes. Zero is success, negative is failure. */
typedef enum
{
    LOG_OK             =   0,
    LOG_ERR_PARAM      =  -1,  /**< NULL pointer or value out of range   */
    LOG_ERR_FLASH      =  -2,  /**< The flash backend reported a failure */
    LOG_ERR_EMPTY      =  -3,  /**< Erased (all 0xFF) block or index     */
    LOG_ERR_MAGIC      =  -4,  /**< Not a log block                      */
    LOG_ERR_VERSION    =  -5,  /**< Unknown format version               */
    LOG_ERR_CRC        =  -6,  /**< CRC mismatch: incomplete or corrupt  */
    LOG_ERR_FORMAT     =  -7,  /**< Header fields inconsistent           */
    LOG_ERR_FULL       =  -8,  /**< No log block left                    */
    LOG_ERR_STATE      =  -9,  /**< Wrong state (recording / not)        */
    LOG_ERR_EXISTS     = -10,  /**< Session ID already on the node       */
    LOG_ERR_NOT_FOUND  = -11,  /**< No such session                      */
    LOG_ERR_INDEX_FULL = -12   /**< 63 live sessions, index cannot grow  */
} log_status_t;

/** One accelerometer sample, raw ADXL313 counts. */
typedef struct
{
    int16_t x;
    int16_t y;
    int16_t z;
} log_sample_t;

/** Decoded block header (magic, version, header_len and CRC are implicit). */
typedef struct
{
    uint16_t flags;
    uint32_t session_id;
    uint32_t seq;
    int64_t  t0_us;
    uint32_t sample_index;
    uint16_t rate_hz;
    uint16_t lsb_per_g;
    uint8_t  range;
    uint8_t  node_id;
    uint16_t sample_count;
} log_block_hdr_t;

/** Fill a block buffer with 0xFF (the erased state). */
void log_block_clear(uint8_t *block);

/** Store sample number index (0..675) in the payload of block. */
void log_block_put_sample(uint8_t *block, uint16_t index,
                          const log_sample_t *sample);

/** Read sample number index (0..675) from the payload of block. */
void log_block_get_sample(const uint8_t *block, uint16_t index,
                          log_sample_t *sample);

/**
 * Write the header into block and compute its CRC over the header and the
 * first hdr->sample_count samples already in the payload.
 * LOG_ERR_PARAM if sample_count is 0 or above 676.
 */
log_status_t log_block_finish(uint8_t *block, const log_block_hdr_t *hdr);

/**
 * Check a 4096-byte block and decode its header.
 * LOG_OK, or LOG_ERR_EMPTY / MAGIC / VERSION / FORMAT / CRC. hdr is only
 * written on LOG_OK.
 */
log_status_t log_block_check(const uint8_t *block, log_block_hdr_t *hdr);

/** True if every byte of buf is 0xFF. */
bool log_is_erased(const uint8_t *buf, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* LOG_FORMAT_H */
