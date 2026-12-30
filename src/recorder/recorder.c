/**
 * @file    recorder.c
 * @brief   Recording to the flash log (step 6).
 *
 * Threads:
 *   sampling (coop, highest) -> prv_sink(): copy into s_chunk_q, never wait
 *   flash    (preemptible)   -> append chunks, auto-stop, erase ahead
 *   callers  (shell, ...)    -> start / stop / read under s_lock
 *
 * The queue holds SAMPLING_CHUNK_MAX samples per entry: 512 entries of
 * about 16 samples each give 2.5 s at 3200 Hz, which must cover the
 * longest flash stall while recording (measured: append_max_us).
 */

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

#include "log_flash_zephyr.h"
#include "recorder.h"
#include "samp_check.h"
#include "sampling.h"
#include "timebase.h"

LOG_MODULE_REGISTER(recorder, LOG_LEVEL_INF);

#define REC_QUEUE_DEPTH     (512U)
#define REC_STACK_SIZE      (2048U)
#define REC_PRIORITY        (K_PRIO_PREEMPT(5))
#define REC_POLL_MS         (20U)
#define REC_IDLE_MS         (200U)

/* Erase ahead in steps of one 64 KB group, so start/stop stay responsive. */
#define REC_PREPARE_STEP    (16U)

K_MSGQ_DEFINE(s_chunk_q, sizeof(sampling_chunk_t), REC_QUEUE_DEPTH, 8);
static K_THREAD_STACK_DEFINE(s_rec_stack, REC_STACK_SIZE);
static struct k_thread s_thread;

K_MUTEX_DEFINE(s_lock);

static log_flash_t       s_flash;
static log_store_t       s_store;
static atomic_t          s_accept;        /* sink queues chunks          */
static uint32_t          s_pending_lost;  /* sink side only              */
static bool              s_pending_step;  /* sink side only              */
static int64_t           s_stop_after_us; /* duration; 0: until stopped  */
static int64_t           s_t_start_us;    /* first chunk time            */
static bool              s_have_start;
static int64_t           s_start_at_us;   /* scheduled start, 0 none (R7) */
static uint8_t           s_node_id;       /* persisted identity (step 7) */
static uint8_t           s_wheel = LOG_WHEEL_UNSET;
static bool              s_prepare_done;
static bool              s_ready;

static struct k_spinlock s_st_lock;
static recorder_status_t s_status;

/* ---- Private helpers --------------------------------------------------- */

/* Sampling thread: must not block. */
static void prv_sink(const sampling_chunk_t *chunk)
{
    sampling_chunk_t c;
    uint32_t         used;
    k_spinlock_key_t key;

    if (atomic_get(&s_accept) == 0)
    {
        return;
    }

    c = *chunk;
    c.lost_before += s_pending_lost;
    c.time_step    = c.time_step || s_pending_step;

    if (k_msgq_put(&s_chunk_q, &c, K_NO_WAIT) == 0)
    {
        s_pending_lost = 0U;
        s_pending_step = false;
        used = k_msgq_num_used_get(&s_chunk_q);
        key  = k_spin_lock(&s_st_lock);
        if (used > s_status.queue_max)
        {
            s_status.queue_max = used;
        }
        k_spin_unlock(&s_st_lock, key);
    }
    else
    {
        /* Queue full: these samples are lost, recorded as a gap later. */
        s_pending_lost += (uint32_t)chunk->n;
        s_pending_step  = s_pending_step || chunk->time_step;
        key = k_spin_lock(&s_st_lock);
        s_status.dropped += (uint32_t)chunk->n;
        k_spin_unlock(&s_st_lock, key);
    }
}

static void prv_note_error(log_status_t rc)
{
    k_spinlock_key_t key = k_spin_lock(&s_st_lock);

    s_status.last_error = (int32_t)rc;
    k_spin_unlock(&s_st_lock, key);
}

/* Refresh the counters that come from the store. Caller holds s_lock. */
static void prv_refresh(void)
{
    k_spinlock_key_t key = k_spin_lock(&s_st_lock);

    s_status.recording    = s_store.recording;
    s_status.blocks       = s_store.blocks_written;
    s_status.samples      = s_store.samples_written +
                            (uint32_t)s_store.hdr.sample_count;
    s_status.gaps         = s_store.gap_count;
    s_status.free_blocks  = log_store_free_blocks(&s_store);
    s_status.erased_ahead = (s_store.erased_end > s_store.wp) ?
                            (s_store.erased_end - s_store.wp) : 0U;
    s_status.prepare_done = s_prepare_done;
    k_spin_unlock(&s_st_lock, key);
}

/* Close the session. Caller holds s_lock. */
static log_status_t prv_stop_locked(uint8_t end_flags)
{
    sampling_chunk_t c;
    log_status_t     rc;
    k_spinlock_key_t key;

    (void)atomic_set(&s_accept, 0);
    rc = log_store_stop(&s_store, end_flags);
    if (rc != LOG_OK)
    {
        prv_note_error(rc);
    }
    timebase_session(false, false);
    /* Chunks that arrived after the last stored one are dropped. */
    while (k_msgq_get(&s_chunk_q, &c, K_NO_WAIT) == 0)
    {
    }
    s_prepare_done = false;  /* erase ahead again once idle */
    prv_refresh();

    key = k_spin_lock(&s_st_lock);
    s_status.end_flags = s_store.index.rec[s_store.pos].end_flags;
    k_spin_unlock(&s_st_lock, key);

    LOG_INF("session %u stopped: %u blocks, %u samples, %u gaps, "
            "end flags 0x%02X", s_status.session_id, s_status.blocks,
            s_status.samples, s_status.gaps, s_status.end_flags);
    return rc;
}

/* Store one chunk. Caller holds s_lock. */
static void prv_store_chunk(const sampling_chunk_t *c)
{
    log_sample_t     smp[SAMPLING_CHUNK_MAX];
    uint32_t         i;
    uint32_t         done;
    uint32_t         room;
    uint32_t         m;
    uint32_t         t0 = k_cycle_get_32();
    uint32_t         us;
    log_status_t     rc = LOG_OK;
    k_spinlock_key_t key;
    bool             at_start = false;

    if (!s_store.recording)
    {
        return;
    }

    /* Scheduled start (step R7): drop the samples timed before it, so the
     * session's first sample is the first at or after start_at. */
    done = 0U;
    if (s_start_at_us != 0)
    {
        done = samp_check_first_at(c->t_first_us, c->period_ns,
                                   (uint32_t)c->n, s_start_at_us);
        if (done >= (uint32_t)c->n)
        {
            return;
        }
        s_start_at_us = 0;
        at_start      = true;
    }

    for (i = 0U; i < (uint32_t)c->n; i++)
    {
        smp[i].x = c->s[i].x;
        smp[i].y = c->s[i].y;
        smp[i].z = c->s[i].z;
    }

    if (!s_have_start)
    {
        s_t_start_us = c->t_first_us +
                       (((int64_t)done * (int64_t)c->period_ns) / 1000LL);
        s_have_start = true;
    }

    /* Lost samples, or a time step back (GAP with 0 lost): close the block
     * so the next one starts at this chunk's time. Not at a scheduled
     * start: nothing is stored yet, and the kept samples are contiguous. */
    if ((!at_start) && ((c->lost_before > 0U) || c->time_step))
    {
        rc = log_store_gap(&s_store, c->lost_before);
    }
    /* A synced session past the holdover limit (step 9c): the blocks from
     * here on are SYNC_DEGRADED. */
    if (c->synced && timebase_session_degraded())
    {
        log_store_set_degraded(&s_store);
    }
    /* Split at block boundaries so each block's t0 is offset with the
     * measured period (the store would use the nominal rate). */
    while ((rc == LOG_OK) && (done < (uint32_t)c->n))
    {
        room = LOG_SAMPLES_PER_BLOCK - (uint32_t)s_store.hdr.sample_count;
        if (room == 0U)
        {
            room = LOG_SAMPLES_PER_BLOCK;  /* append writes the full block */
        }
        m = (uint32_t)c->n - done;
        if (m > room)
        {
            m = room;
        }
        rc = log_store_append(&s_store, &smp[done], m,
                              c->t_first_us +
                              (((int64_t)done * (int64_t)c->period_ns) /
                               1000LL),
                              c->synced);
        done += m;
    }

    us  = k_cyc_to_us_floor32(k_cycle_get_32() - t0);
    key = k_spin_lock(&s_st_lock);
    if (us > s_status.append_max_us)
    {
        s_status.append_max_us = us;
    }
    k_spin_unlock(&s_st_lock, key);

    if (rc == LOG_ERR_FULL)
    {
        LOG_WRN("log full");
        (void)prv_stop_locked(0U);  /* the store adds LOG_END_FULL */
    }
    else if (rc != LOG_OK)
    {
        prv_note_error(rc);
        LOG_ERR("append failed (%d)", (int)rc);
    }
    else if ((s_stop_after_us > 0) &&
             ((c->t_first_us - s_t_start_us) >= s_stop_after_us))
    {
        (void)prv_stop_locked(LOG_END_DURATION);
    }
    else
    {
        /* keep recording */
    }
}

/* One erase-ahead step while idle. Caller holds s_lock. */
static void prv_prepare_step(void)
{
    uint32_t     ahead;
    log_status_t rc;

    ahead = (s_store.erased_end > s_store.wp) ?
            (s_store.erased_end - s_store.wp) : 0U;
    if (ahead >= log_store_free_blocks(&s_store))
    {
        s_prepare_done = true;
        return;
    }

    rc = log_store_prepare(&s_store, ahead + REC_PREPARE_STEP);
    if (rc != LOG_OK)
    {
        prv_note_error(rc);
        LOG_ERR("erase ahead failed (%d)", (int)rc);
        s_prepare_done = true;  /* do not retry in a loop */
    }
}

static void prv_thread(void *p1, void *p2, void *p3)
{
    sampling_chunk_t c;
    bool             recording;
    bool             done;

    (void)p1;
    (void)p2;
    (void)p3;

    for (;;)
    {
        (void)k_mutex_lock(&s_lock, K_FOREVER);
        recording = s_store.recording;
        done      = s_prepare_done;
        (void)k_mutex_unlock(&s_lock);

        if (recording)
        {
            if (k_msgq_get(&s_chunk_q, &c, K_MSEC(REC_POLL_MS)) == 0)
            {
                (void)k_mutex_lock(&s_lock, K_FOREVER);
                prv_store_chunk(&c);
                prv_refresh();
                (void)k_mutex_unlock(&s_lock);
            }
        }
        else if (!done)
        {
            (void)k_mutex_lock(&s_lock, K_FOREVER);
            if (!s_store.recording)
            {
                prv_prepare_step();
                prv_refresh();
                if (s_prepare_done)
                {
                    LOG_INF("erase ahead done: %u free blocks ready",
                            s_status.free_blocks);
                }
            }
            (void)k_mutex_unlock(&s_lock);
            k_yield();
        }
        else
        {
            (void)k_msleep(REC_IDLE_MS);
        }
    }
}

/* ---- Public API -------------------------------------------------------- */

int32_t recorder_init(void)
{
    int32_t      rc;
    log_status_t ls;
    uint8_t      i;

    rc = log_flash_zephyr_init(&s_flash);
    if (rc != 0)
    {
        LOG_ERR("log partition not available (%d)", rc);
        return rc;
    }

    ls = log_store_init(&s_store, &s_flash);
    if (ls != LOG_OK)
    {
        LOG_ERR("log init failed (%d)", (int)ls);
        return (int32_t)ls;
    }

    LOG_INF("log on %s at 0x%06X: %u log blocks, %u sessions, %u free, "
            "next session ID %u", log_flash_zephyr_device(),
            log_flash_zephyr_offset(), s_store.log_blocks,
            log_store_session_count(&s_store),
            log_store_free_blocks(&s_store),
            log_index_next_id(&s_store.index));
    for (i = 0U; i < s_store.index.count; i++)
    {
        if ((s_store.index.rec[i].end_flags & LOG_END_RECOVERED) != 0U)
        {
            LOG_INF("session %u: recovered, %u blocks, %u samples",
                    s_store.index.rec[i].session_id,
                    s_store.index.rec[i].block_count,
                    s_store.index.rec[i].sample_count);
        }
    }

    s_status.queue_depth = REC_QUEUE_DEPTH;
    s_ready = true;
    prv_refresh();
    sampling_set_sink(prv_sink);

    k_thread_create(&s_thread, s_rec_stack, K_THREAD_STACK_SIZEOF(s_rec_stack),
                    prv_thread, NULL, NULL, NULL, REC_PRIORITY, 0, K_NO_WAIT);
    (void)k_thread_name_set(&s_thread, "flash");

    return 0;
}

int32_t recorder_start(uint32_t duration_s, const char *name,
                       uint32_t *session_id)
{
    log_start_t      p;
    log_status_t     rc;
    sampling_chunk_t c;
    size_t           len;
    k_spinlock_key_t key;

    if (!s_ready || (session_id == NULL))
    {
        return LOG_ERR_STATE;
    }

    (void)memset(&p, 0, sizeof(p));
    p.session_id  = 0U;  /* local Start: next ID (RD-3) */
    p.rate_hz     = sampling_rate_hz();
    p.range       = sampling_range();
    p.lsb_per_g   = sampling_lsb_per_g();
    p.node_id     = s_node_id;
    p.wheel       = s_wheel;
    p.start_us    = (int64_t)k_ticks_to_us_floor64((uint64_t)k_uptime_ticks());
    p.time_synced = false;
    if (name != NULL)
    {
        len = strlen(name);
        if (len > LOG_SESSION_NAME_LEN)
        {
            len = LOG_SESSION_NAME_LEN;
        }
        (void)memcpy(p.name, name, len);
    }

    (void)k_mutex_lock(&s_lock, K_FOREVER);
    timebase_session(true, false);  /* local Start: local time */
    rc = log_store_start(&s_store, &p, session_id);
    if (rc == LOG_OK)
    {
        while (k_msgq_get(&s_chunk_q, &c, K_NO_WAIT) == 0)
        {
        }
        s_pending_lost = 0U;
        s_pending_step = false;
        /* Duration in sensor time, not nominal samples: the ADXL313 runs
         * about 3 % fast (step 5). */
        s_stop_after_us = (int64_t)duration_s * 1000000LL;
        s_have_start    = false;

        key = k_spin_lock(&s_st_lock);
        s_status.session_id    = *session_id;
        s_status.dropped       = 0U;
        s_status.queue_max     = 0U;
        s_status.append_max_us = 0U;
        s_status.last_error    = 0;
        s_status.end_flags     = 0U;
        k_spin_unlock(&s_st_lock, key);

        prv_refresh();
        (void)atomic_set(&s_accept, 1);
        LOG_INF("session %u started (%u s, 0 = until stopped), %u free "
                "blocks, %u erased ahead", *session_id, duration_s,
                s_status.free_blocks, s_status.erased_ahead);
    }
    else
    {
        prv_note_error(rc);
        timebase_session(false, false);
    }
    (void)k_mutex_unlock(&s_lock);

    return (int32_t)rc;
}

int32_t recorder_stop(void)
{
    sampling_chunk_t c;
    log_status_t     rc;

    if (!s_ready)
    {
        return LOG_ERR_STATE;
    }

    (void)k_mutex_lock(&s_lock, K_FOREVER);
    if (!s_store.recording)
    {
        rc = LOG_ERR_STATE;
    }
    else
    {
        /* Store what was queued before Stop, then close. */
        (void)atomic_set(&s_accept, 0);
        while (s_store.recording &&
               (k_msgq_get(&s_chunk_q, &c, K_NO_WAIT) == 0))
        {
            prv_store_chunk(&c);
        }
        rc = s_store.recording ? prv_stop_locked(0U) : LOG_OK;
    }
    (void)k_mutex_unlock(&s_lock);

    return (int32_t)rc;
}

void recorder_status(recorder_status_t *status)
{
    k_spinlock_key_t key;

    if (status != NULL)
    {
        key     = k_spin_lock(&s_st_lock);
        *status = s_status;
        k_spin_unlock(&s_st_lock, key);
    }
}

log_store_t *recorder_lock(void)
{
    (void)k_mutex_lock(&s_lock, K_FOREVER);
    return &s_store;
}

void recorder_unlock(void)
{
    prv_refresh();
    (void)k_mutex_unlock(&s_lock);
}

void recorder_prepare_again(void)
{
    (void)k_mutex_lock(&s_lock, K_FOREVER);
    s_prepare_done = false;
    (void)k_mutex_unlock(&s_lock);
}

void recorder_attach(void)
{
    sampling_chunk_t c;
    k_spinlock_key_t key;

    (void)k_mutex_lock(&s_lock, K_FOREVER);
    while (k_msgq_get(&s_chunk_q, &c, K_NO_WAIT) == 0)
    {
    }
    s_pending_lost  = 0U;
    s_stop_after_us = 0;
    s_have_start    = false;

    key = k_spin_lock(&s_st_lock);
    s_status.session_id    = s_store.hdr.session_id;
    s_status.dropped       = 0U;
    s_status.queue_max     = 0U;
    s_status.append_max_us = 0U;
    s_status.last_error    = 0;
    s_status.end_flags     = 0U;
    k_spin_unlock(&s_st_lock, key);

    prv_refresh();
    (void)atomic_set(&s_accept, 1);
    LOG_INF("session %u started by command, %u free blocks, %u erased ahead",
            s_status.session_id, s_status.free_blocks, s_status.erased_ahead);
    (void)k_mutex_unlock(&s_lock);
}

void recorder_detach(void)
{
    sampling_chunk_t c;

    (void)k_mutex_lock(&s_lock, K_FOREVER);
    (void)atomic_set(&s_accept, 0);
    while (s_store.recording && (k_msgq_get(&s_chunk_q, &c, K_NO_WAIT) == 0))
    {
        prv_store_chunk(&c);
    }
    s_start_at_us = 0;
    s_prepare_done = false;  /* erase ahead again once idle */
    (void)k_mutex_unlock(&s_lock);
}

void recorder_set_start_at(int64_t start_at_us)
{
    (void)k_mutex_lock(&s_lock, K_FOREVER);
    s_start_at_us = start_at_us;
    (void)k_mutex_unlock(&s_lock);
}

void recorder_set_identity(uint8_t node_id, uint8_t wheel)
{
    (void)k_mutex_lock(&s_lock, K_FOREVER);
    s_node_id = node_id;
    s_wheel   = wheel;
    (void)k_mutex_unlock(&s_lock);
}
