/**
 * @file    recorder.h
 * @brief   Recording to the flash log (step 6).
 *
 * The sampling thread hands every chunk to recorder's sink, which only
 * queues it (never blocks). A lower-priority flash thread owns the log
 * store: it appends queued chunks while recording, and erases the free
 * space ahead while idle (RD-2). Other threads (bench shell, later the
 * protocol) reach the store through recorder_lock() / recorder_unlock().
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#ifndef RECORDER_H
#define RECORDER_H

#include <stdbool.h>
#include <stdint.h>

#include "log_store.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Recorder state and counters. */
typedef struct
{
    bool     recording;
    uint32_t session_id;      /**< Current or last session               */
    uint32_t blocks;          /**< Blocks written in that session        */
    uint32_t samples;         /**< Samples written in that session       */
    uint32_t gaps;            /**< Gaps recorded in that session         */
    uint32_t dropped;         /**< Samples dropped: queue full           */
    uint32_t queue_max;       /**< Most chunks waiting in the queue      */
    uint32_t queue_depth;     /**< Queue capacity, chunks                */
    uint32_t append_max_us;   /**< Longest time to store one chunk       */
    uint32_t free_blocks;     /**< Log blocks left                       */
    uint32_t erased_ahead;    /**< Blocks erased ahead of the write ptr  */
    bool     prepare_done;    /**< All free space is erased              */
    int32_t  last_error;      /**< Last log status that was not LOG_OK   */
    uint8_t  end_flags;       /**< end_flags of the last stopped session */
} recorder_status_t;

/**
 * Open the log partition, recover the log (closes a session left open by
 * a reset), start the flash thread and attach the sampling sink.
 * @return LOG_OK or a log_status_t / negative errno value.
 */
int32_t recorder_init(void);

/**
 * Start a session at the next sample.
 * @param duration_s Stop after this many seconds; 0: until stopped or full.
 * @param name       Optional session name (up to 12 bytes), may be NULL.
 * @param session_id Receives the new session ID.
 * @return LOG_OK or a log_status_t value.
 */
int32_t recorder_start(uint32_t duration_s, const char *name,
                       uint32_t *session_id);

/** Stop: store what is queued, write the last block, close the record. */
int32_t recorder_stop(void);

/** Current state and counters. */
void recorder_status(recorder_status_t *status);

/** Exclusive access to the log store (not while it is recording). */
log_store_t *recorder_lock(void);
void         recorder_unlock(void);

/** Restart the erase-ahead of the free space (e.g. after Erase all). */
void recorder_prepare_again(void);

/**
 * For a session opened directly on the store (protocol REC_START, under
 * recorder_lock()): start feeding it with samples. No duration: the
 * protocol stops the session itself.
 */
void recorder_attach(void);

/**
 * Before closing a session directly on the store: stop accepting samples
 * and store what is already queued. The caller then calls log_store_stop().
 */
void recorder_detach(void);

/**
 * Scheduled start (REC_START_ALL start_at_us, step R7), set before
 * recorder_attach(): samples timed before start_at_us (log time base) are
 * dropped, so the session's first sample is the first at or after it.
 * 0: keep every sample. Cleared by recorder_detach().
 */
void recorder_set_start_at(int64_t start_at_us);

/** Node identity written in sessions started by recorder_start(). */
void recorder_set_identity(uint8_t node_id, uint8_t wheel);

#ifdef __cplusplus
}
#endif

#endif /* RECORDER_H */
