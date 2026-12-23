/**
 * @file    log_index.h
 * @brief   Session index: two 4 KB sectors used in turn, a 32-byte sector
 *          header (RD-3 next-ID counter) and 63 records of 64
 *          bytes each (docs/log_format.md, section 5).
 *
 * The index keeps a RAM copy of every record. Records are written in two
 * passes (start part at Start, end part at Stop) by clearing bits only, so
 * no erase is needed until the sector is full and gets compacted.
 *
 * Not thread-safe: the caller serialises access (the log store does).
 */

#ifndef LOG_INDEX_H
#define LOG_INDEX_H

#include <stdbool.h>
#include <stdint.h>

#include "log_flash.h"
#include "log_format.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LOG_INDEX_SLOTS        (63U)
#define LOG_SESSION_NAME_LEN   (12U)

/** Record start_flags. */
#define LOG_START_TIME_SYNCED  (0x01U)

/** Record end_flags. */
#define LOG_END_RECOVERED      (0x01U)
#define LOG_END_FULL           (0x02U)
#define LOG_END_DURATION       (0x04U)

/** Wheel position codes (log and protocol). */
#define LOG_WHEEL_UNSET        (0U)
#define LOG_WHEEL_FL           (1U)
#define LOG_WHEEL_FR           (2U)
#define LOG_WHEEL_RL           (3U)
#define LOG_WHEEL_RR           (4U)

/** One session record, decoded. */
typedef struct
{
    /* Start part */
    uint32_t session_id;
    uint32_t first_block;     /**< Log block number (0 = first log block) */
    uint16_t rate_hz;
    uint8_t  range;
    uint8_t  node_id;
    int64_t  start_us;
    uint8_t  wheel;
    uint8_t  start_flags;
    char     name[LOG_SESSION_NAME_LEN];  /**< Zero-padded, not terminated */

    /* Delete mark and end part */
    bool     deleted;
    bool     closed;          /**< End part written                      */
    uint32_t block_count;     /**< Valid when closed                     */
    uint32_t sample_count;    /**< Valid when closed                     */
    uint8_t  end_flags;       /**< Valid when closed                     */

    /* Bookkeeping, not stored */
    uint8_t  slot;            /**< Slot in the current sector            */
    bool     end_dirty;       /**< End part neither erased nor valid     */
} log_session_t;

typedef struct
{
    const log_flash_t *flash;
    bool               valid;       /**< A sector has been loaded/written */
    uint8_t            sector;      /**< Current sector, 0 or 1           */
    uint32_t           generation;
    uint32_t           next_id;     /**< RD-3 counter from the sector header */
    uint8_t            next_slot;   /**< First never-written slot         */
    uint8_t            count;       /**< Records in rec[]                 */
    log_session_t      rec[LOG_INDEX_SLOTS];  /**< In slot order         */
} log_index_t;

/**
 * Load the current sector (highest valid generation).
 * LOG_OK, or LOG_ERR_EMPTY if neither sector is valid (blank flash or
 * index lost): the index is then empty and not valid.
 */
log_status_t log_index_load(log_index_t *idx, const log_flash_t *flash);

/**
 * Replace the index with recs[0..count) in the other sector, with
 * generation + 1, then erase the old sector. Used for Erase all (count 0),
 * to rebuild after a header scan, and by compaction. recs may be idx->rec.
 */
log_status_t log_index_rewrite(log_index_t *idx, const log_session_t *recs,
                               uint8_t count);

/**
 * Append a record (start part only). Compacts first if the sector is full.
 * On success *pos is its position in idx->rec. LOG_ERR_INDEX_FULL if 63
 * live sessions already exist.
 */
log_status_t log_index_add(log_index_t *idx, const log_session_t *start,
                           uint8_t *pos);

/** Write the end part of record pos (rewrites the sector if needed). */
log_status_t log_index_close(log_index_t *idx, uint8_t pos,
                             uint32_t block_count, uint32_t sample_count,
                             uint8_t end_flags);

/** Mark record pos deleted. */
log_status_t log_index_delete(log_index_t *idx, uint8_t pos);

/** Position of session_id in idx->rec, deleted ones included; false if absent. */
bool log_index_find(const log_index_t *idx, uint32_t session_id,
                    uint8_t *pos);

/** Highest session ID in the index (deleted included), 0 if empty. */
uint32_t log_index_max_id(const log_index_t *idx);

/**
 * ID for a local Start (RD-3): the larger of the sector header counter and
 * the highest ID + 1. Never decreases, also across Erase all, so a new
 * session never shares its ID with stale blocks. 0 if the ID space is
 * exhausted.
 */
uint32_t log_index_next_id(const log_index_t *idx);

#ifdef __cplusplus
}
#endif

#endif /* LOG_INDEX_H */
