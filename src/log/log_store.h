/**
 * @file    log_store.h
 * @brief   Append-only block log with session index and recovery
 *          (docs/log_format.md, sections 6 and 7).
 *
 * The store builds one block in RAM, writes it when full, keeps the block
 * after the write pointer erased, and closes interrupted sessions at init.
 *
 * Not thread-safe: in the firmware one flash thread owns the store and the
 * sampling path feeds it through a queue (step 6).
 */

#ifndef LOG_STORE_H
#define LOG_STORE_H

#include <stdbool.h>
#include <stdint.h>

#include "log_flash.h"
#include "log_format.h"
#include "log_index.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Parameters of a new session. */
typedef struct
{
    uint32_t session_id;   /**< 0: highest existing ID + 1             */
    uint16_t rate_hz;
    uint8_t  range;
    uint16_t lsb_per_g;
    uint8_t  node_id;
    uint8_t  wheel;
    int64_t  start_us;
    bool     time_synced;
    char     name[LOG_SESSION_NAME_LEN];
} log_start_t;

/** Erase-ahead counters (RD-2), since init. */
typedef struct
{
    uint32_t erased_4k;   /**< 4 KB sector erases                     */
    uint32_t erased_64k;  /**< 64 KB block erases                     */
    uint32_t skipped;     /**< Blocks found blank, not erased         */
} log_erase_stats_t;

typedef struct
{
    const log_flash_t *flash;
    log_index_t        index;
    log_erase_stats_t  stats;
    uint32_t           log_blocks;   /**< Number of log blocks              */
    uint32_t           wp;           /**< Write pointer (log block number)  */
    uint32_t           erased_end;   /**< Blocks [wp, erased_end) erased    */

    /* Current session */
    bool               recording;
    bool               full;         /**< Append hit the end of the log     */
    uint8_t            pos;          /**< Its record in index.rec[]         */
    log_block_hdr_t    hdr;          /**< Header of the block being built   */
    bool               gap_pending;
    bool               degraded;     /**< Synced session past holdover  */
    uint32_t           sample_index;
    uint32_t           blocks_written;
    uint32_t           samples_written;
    uint32_t           gap_count;

    uint8_t            buf[LOG_BLOCK_SIZE];  /**< Block being built         */
} log_store_t;

/**
 * Attach to a flash partition and recover:
 * - load the index, or rebuild it by scanning block headers if it is lost;
 * - close a session left open by a reset, from its valid blocks.
 */
log_status_t log_store_init(log_store_t *st, const log_flash_t *flash);

/** Open a session at the write pointer. *session_id receives its ID. */
log_status_t log_store_start(log_store_t *st, const log_start_t *start,
                             uint32_t *session_id);

/**
 * Append n samples; t_first_us is the time of samples[0], time_synced
 * whether that time is on the synced base. A full block is written when
 * the next sample arrives (or at Stop), so the last block of a session can
 * carry LOG_FLAG_SESSION_END. LOG_ERR_FULL once the log is full (samples
 * are dropped, the session stays open until log_store_stop()).
 */
log_status_t log_store_append(log_store_t *st, const log_sample_t *samples,
                              uint32_t n, int64_t t_first_us,
                              bool time_synced);

/**
 * Report lost samples (FIFO overrun, full buffer). The current block is
 * written as it is, and the next one starts with LOG_FLAG_GAP.
 */
log_status_t log_store_gap(log_store_t *st, uint32_t lost);

/**
 * The session is past its holdover limit (step 9c): every synced block
 * begun from now to the end of the session gets LOG_FLAG_SYNC_DEGRADED.
 */
void log_store_set_degraded(log_store_t *st);

/** Write the last block (with LOG_FLAG_SESSION_END) and close the record. */
log_status_t log_store_stop(log_store_t *st, uint8_t end_flags);

/**
 * Erase ahead (RD-2): make at least the n blocks from the write pointer
 * erased, rounded up to the end of their 64 KB group (so callers stepping
 * a few blocks at a time stay on the group grid).
 * Blocks that already read blank are skipped; 64 KB-aligned groups of 16
 * blocks are erased with one block erase. Call it while idle, so that a
 * recording rarely erases at all.
 */
log_status_t log_store_prepare(log_store_t *st, uint32_t n);

/** Mark a live session deleted (not while recording). */
log_status_t log_store_erase_session(log_store_t *st, uint32_t session_id);

/** Empty the index and reset the log (not while recording). */
log_status_t log_store_erase_all(log_store_t *st);

/** Number of live (not deleted) sessions. */
uint8_t log_store_session_count(const log_store_t *st);

/** The n-th live session, oldest first; NULL if n is out of range. */
const log_session_t *log_store_session_at(const log_store_t *st, uint8_t n);

/** The live session with this ID; NULL if absent. */
const log_session_t *log_store_session_find(const log_store_t *st,
                                            uint32_t session_id);

/** Read one raw 4096-byte log block. */
log_status_t log_store_read_block(const log_store_t *st, uint32_t block,
                                  uint8_t *buf);

/** Blocks left from the write pointer to the end of the log. */
uint32_t log_store_free_blocks(const log_store_t *st);

#ifdef __cplusplus
}
#endif

#endif /* LOG_STORE_H */
