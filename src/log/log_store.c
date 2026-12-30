/**
 * @file    log_store.c
 * @brief   Append-only block log: writing rules and recovery
 *          (docs/log_format.md 6 and 7).
 */

#include <string.h>

#include "log_store.h"

/* Blocks are programmed payload first and header page last, so a block
 * cut by power loss never has a valid magic + CRC. */
#define LOG_HEADER_PAGE     (256U)
#define LOG_US_PER_S        (1000000LL)

/* RD-2: one 64 KB block erase covers 16 log blocks. */
#define LOG_BIG_ERASE_BLOCKS (16U)
/* Blank check reads this many bytes at a time (on the stack). */
#define LOG_BLANK_CHUNK      (256U)

/* ---- Private helpers --------------------------------------------------- */

static uint32_t prv_block_ofs(uint32_t block)
{
    return (LOG_FIRST_LOG_BLOCK + block) * (uint32_t)LOG_BLOCK_SIZE;
}

/* Blank check of n blocks from `block`, in small reads: the block buffer
 * may hold the block being built. */
static log_status_t prv_blocks_blank(const log_store_t *st, uint32_t block,
                                     uint32_t n, bool *blank)
{
    uint8_t      chunk[LOG_BLANK_CHUNK];
    uint32_t     ofs = prv_block_ofs(block);
    uint32_t     end = ofs + (n * (uint32_t)LOG_BLOCK_SIZE);
    log_status_t rc  = LOG_OK;

    *blank = true;
    while ((ofs < end) && *blank && (rc == LOG_OK))
    {
        if (st->flash->read(st->flash->ctx, ofs, chunk, sizeof(chunk)) != 0)
        {
            rc = LOG_ERR_FLASH;
        }
        else
        {
            *blank = log_is_erased(chunk, sizeof(chunk));
            ofs   += (uint32_t)sizeof(chunk);
        }
    }
    return rc;
}

/*
 * Make every block up to and including `block` erased (RD-2):
 * - a block (or 64 KB group) that already reads blank is not erased;
 * - with allow_big, a 64 KB-aligned group of 16 blocks that lies wholly in
 *   the range is erased with one 64 KB block erase. The recording path
 *   passes false, so it never waits for a 64 KB erase.
 */
static log_status_t prv_ensure_erased(log_store_t *st, uint32_t block,
                                      bool allow_big)
{
    uint32_t     b;
    uint32_t     n;
    bool         blank = false;
    log_status_t rc    = LOG_OK;

    if (st->erased_end < st->wp)
    {
        st->erased_end = st->wp;
    }
    while ((st->erased_end <= block) && (rc == LOG_OK))
    {
        b = st->erased_end;
        n = 1U;
        if (allow_big &&
            (((LOG_FIRST_LOG_BLOCK + b) % LOG_BIG_ERASE_BLOCKS) == 0U) &&
            ((block - b) >= (LOG_BIG_ERASE_BLOCKS - 1U)))
        {
            n = LOG_BIG_ERASE_BLOCKS;
        }

        rc = prv_blocks_blank(st, b, n, &blank);
        if ((rc == LOG_OK) && blank)
        {
            st->stats.skipped += n;
        }
        else if (rc == LOG_OK)
        {
            if (st->flash->erase(st->flash->ctx, prv_block_ofs(b),
                                 (size_t)n * (size_t)LOG_BLOCK_SIZE) != 0)
            {
                rc = LOG_ERR_FLASH;
            }
            else if (n == 1U)
            {
                st->stats.erased_4k++;
            }
            else
            {
                st->stats.erased_64k++;
            }
        }
        else
        {
            /* flash error: returned below */
        }
        if (rc == LOG_OK)
        {
            st->erased_end += n;
        }
    }
    return rc;
}

/* Write the block being built at the write pointer. */
static log_status_t prv_write_block(log_store_t *st, uint16_t extra_flags)
{
    const log_flash_t *f = st->flash;
    uint32_t           ofs;
    log_status_t       rc;

    if (st->hdr.sample_count == 0U)
    {
        return LOG_OK;
    }
    if (st->wp >= st->log_blocks)
    {
        st->full = true;
        return LOG_ERR_FULL;
    }

    /* Keep the block after the last written one erased, so a header scan
     * always ends there. */
    rc = prv_ensure_erased(st, st->wp, false);
    if ((rc == LOG_OK) && ((st->wp + 1U) < st->log_blocks))
    {
        rc = prv_ensure_erased(st, st->wp + 1U, false);
    }

    if (rc == LOG_OK)
    {
        st->hdr.flags |= extra_flags;
        rc = log_block_finish(st->buf, &st->hdr);
    }
    if (rc == LOG_OK)
    {
        ofs = prv_block_ofs(st->wp);
        if ((f->program(f->ctx, ofs + LOG_HEADER_PAGE,
                        &st->buf[LOG_HEADER_PAGE],
                        (size_t)(LOG_BLOCK_SIZE - LOG_HEADER_PAGE)) != 0) ||
            (f->program(f->ctx, ofs, st->buf, (size_t)LOG_HEADER_PAGE) != 0))
        {
            /* The block may be half-programmed: erase it again before any
             * retry. The data stays in RAM. */
            st->erased_end = st->wp;
            rc = LOG_ERR_FLASH;
        }
    }
    if (rc == LOG_OK)
    {
        st->wp++;
        st->blocks_written++;
        st->samples_written += (uint32_t)st->hdr.sample_count;
        st->hdr.seq++;
        st->hdr.sample_count = 0U;
        log_block_clear(st->buf);
    }

    return rc;
}

/* Write pointer: end of the newest live session, or 0. */
static uint32_t prv_compute_wp(const log_store_t *st)
{
    const log_session_t *s;
    uint8_t              i = st->index.count;
    uint32_t             wp = 0U;
    bool                 found = false;

    while ((i > 0U) && !found)
    {
        i--;
        s = &st->index.rec[i];
        if (!s->deleted)
        {
            wp    = s->first_block + s->block_count;
            found = true;
        }
    }
    return wp;
}

/* Count the valid, consecutive blocks of a session from first_block. */
static log_status_t prv_scan_session(log_store_t *st, uint32_t first_block,
                                     uint32_t session_id, uint32_t *blocks,
                                     uint32_t *samples)
{
    log_block_hdr_t hdr;
    uint32_t        b   = first_block;
    uint32_t        seq = 0U;
    bool            run = true;
    log_status_t    rc  = LOG_OK;

    *blocks  = 0U;
    *samples = 0U;

    while (run && (b < st->log_blocks) && (rc == LOG_OK))
    {
        rc = log_store_read_block(st, b, st->buf);
        if (rc == LOG_OK)
        {
            if ((log_block_check(st->buf, &hdr) == LOG_OK) &&
                (hdr.session_id == session_id) && (hdr.seq == seq))
            {
                (*blocks)++;
                *samples += (uint32_t)hdr.sample_count;
                b++;
                seq++;
            }
            else
            {
                run = false;
            }
        }
    }
    return rc;
}

/* Index lost: rebuild the session list from the block headers. */
static log_status_t prv_rebuild(log_store_t *st)
{
    log_index_t    *idx = &st->index;
    log_session_t  *s;
    log_block_hdr_t hdr;
    uint32_t        b = 0U;
    uint32_t        next_seq = 0U;
    uint8_t         n = 0U;
    bool            run = true;
    log_status_t    rc = LOG_OK;

    while (run && (b < st->log_blocks) && (rc == LOG_OK))
    {
        rc = log_store_read_block(st, b, st->buf);
        if ((rc == LOG_OK) && (log_block_check(st->buf, &hdr) != LOG_OK))
        {
            run = false;  /* first erased or broken block: end of log */
        }
        else if (rc == LOG_OK)
        {
            if ((n > 0U) && (hdr.session_id == idx->rec[n - 1U].session_id) &&
                (hdr.seq == next_seq))
            {
                s = &idx->rec[n - 1U];
                s->block_count++;
                s->sample_count += (uint32_t)hdr.sample_count;
                next_seq++;
            }
            else if ((hdr.seq == 0U) && (n < LOG_INDEX_SLOTS))
            {
                s = &idx->rec[n];
                (void)memset(s, 0, sizeof(*s));
                s->session_id   = hdr.session_id;
                s->first_block  = b;
                s->rate_hz      = hdr.rate_hz;
                s->range        = hdr.range;
                s->node_id      = hdr.node_id;
                s->start_us     = hdr.t0_us;
                s->wheel        = LOG_WHEEL_UNSET;
                s->start_flags  = ((hdr.flags & LOG_FLAG_TIME_SYNCED) != 0U)
                                  ? LOG_START_TIME_SYNCED : 0U;
                s->closed       = true;
                s->block_count  = 1U;
                s->sample_count = (uint32_t)hdr.sample_count;
                s->end_flags    = LOG_END_RECOVERED;
                n++;
                next_seq = 1U;
            }
            else
            {
                run = false;  /* orphan block or too many sessions */
            }
            b++;
        }
        else
        {
            /* flash error: leave the loop with rc set */
        }
    }

    if (rc == LOG_OK)
    {
        rc = log_index_rewrite(idx, idx->rec, n);
    }
    return rc;
}

/* Close every session left open by a reset. */
static log_status_t prv_recover_open(log_store_t *st)
{
    log_session_t *s;
    uint32_t       blocks;
    uint32_t       samples;
    uint8_t        i;
    log_status_t   rc = LOG_OK;

    for (i = 0U; (i < st->index.count) && (rc == LOG_OK); i++)
    {
        s = &st->index.rec[i];
        if (!s->closed)
        {
            rc = prv_scan_session(st, s->first_block, s->session_id,
                                  &blocks, &samples);
            if (rc == LOG_OK)
            {
                rc = log_index_close(&st->index, i, blocks, samples,
                                     LOG_END_RECOVERED);
            }
        }
    }
    return rc;
}

static bool prv_find_live(const log_store_t *st, uint32_t session_id,
                          uint8_t *pos)
{
    uint8_t i;
    bool    found = false;

    for (i = 0U; (i < st->index.count) && !found; i++)
    {
        if ((st->index.rec[i].session_id == session_id) &&
            !st->index.rec[i].deleted)
        {
            *pos  = i;
            found = true;
        }
    }
    return found;
}

/* ---- Public API -------------------------------------------------------- */

log_status_t log_store_init(log_store_t *st, const log_flash_t *flash)
{
    log_status_t rc;
    uint32_t     blocks;

    if ((st == NULL) || (flash == NULL) || (flash->read == NULL) ||
        (flash->program == NULL) || (flash->erase == NULL))
    {
        return LOG_ERR_PARAM;
    }

    blocks = flash->size / (uint32_t)LOG_BLOCK_SIZE;
    if ((flash->size % (uint32_t)LOG_BLOCK_SIZE) != 0U ||
        (blocks <= (LOG_FIRST_LOG_BLOCK + 1U)))
    {
        return LOG_ERR_PARAM;
    }

    (void)memset(st, 0, sizeof(*st));
    st->flash      = flash;
    st->log_blocks = blocks - LOG_FIRST_LOG_BLOCK;
    log_block_clear(st->buf);

    rc = log_index_load(&st->index, flash);
    if (rc == LOG_ERR_EMPTY)
    {
        rc = prv_rebuild(st);
    }
    else if (rc == LOG_OK)
    {
        rc = prv_recover_open(st);
    }
    else
    {
        /* flash error: returned below */
    }

    if (rc == LOG_OK)
    {
        st->wp         = prv_compute_wp(st);
        st->erased_end = st->wp;  /* unknown: erase before use */
        log_block_clear(st->buf);
    }
    return rc;
}

log_status_t log_store_start(log_store_t *st, const log_start_t *start,
                             uint32_t *session_id)
{
    log_session_t rec;
    uint32_t      id;
    uint8_t       pos;
    log_status_t  rc;

    if ((st == NULL) || (start == NULL) || (session_id == NULL) ||
        (start->rate_hz == 0U) || (start->range > LOG_RANGE_MAX) ||
        (start->lsb_per_g == 0U))
    {
        return LOG_ERR_PARAM;
    }
    if (st->recording)
    {
        return LOG_ERR_STATE;
    }
    if (st->wp >= st->log_blocks)
    {
        return LOG_ERR_FULL;
    }

    id = start->session_id;
    if (id == 0U)
    {
        id = log_index_next_id(&st->index);  /* RD-3 */
        if (id == 0U)
        {
            return LOG_ERR_PARAM;  /* ID space exhausted */
        }
    }
    if (log_index_find(&st->index, id, &pos))
    {
        return LOG_ERR_EXISTS;
    }

    (void)memset(&rec, 0, sizeof(rec));
    rec.session_id  = id;
    rec.first_block = st->wp;
    rec.rate_hz     = start->rate_hz;
    rec.range       = start->range;
    rec.node_id     = start->node_id;
    rec.start_us    = start->start_us;
    rec.wheel       = start->wheel;
    rec.start_flags = start->time_synced ? LOG_START_TIME_SYNCED : 0U;
    (void)memcpy(rec.name, start->name, (size_t)LOG_SESSION_NAME_LEN);

    rc = log_index_add(&st->index, &rec, &pos);
    if (rc == LOG_OK)
    {
        (void)memset(&st->hdr, 0, sizeof(st->hdr));
        st->hdr.session_id = id;
        st->hdr.rate_hz    = start->rate_hz;
        st->hdr.lsb_per_g  = start->lsb_per_g;
        st->hdr.range      = start->range;
        st->hdr.node_id    = start->node_id;

        st->pos             = pos;
        st->recording       = true;
        st->full            = false;
        st->gap_pending     = false;
        st->sample_index    = 0U;
        st->blocks_written  = 0U;
        st->samples_written = 0U;
        st->gap_count       = 0U;
        st->degraded        = false;
        log_block_clear(st->buf);
        *session_id = id;
    }
    return rc;
}

log_status_t log_store_append(log_store_t *st, const log_sample_t *samples,
                              uint32_t n, int64_t t_first_us,
                              bool time_synced)
{
    uint32_t     i;
    log_status_t rc = LOG_OK;

    if ((st == NULL) || ((samples == NULL) && (n > 0U)))
    {
        return LOG_ERR_PARAM;
    }
    if (!st->recording)
    {
        return LOG_ERR_STATE;
    }
    if (st->full)
    {
        return LOG_ERR_FULL;
    }

    for (i = 0U; (i < n) && (rc == LOG_OK); i++)
    {
        if (st->hdr.sample_count == (uint16_t)LOG_SAMPLES_PER_BLOCK)
        {
            rc = prv_write_block(st, 0U);
        }
        if (rc == LOG_OK)
        {
            if (st->hdr.sample_count == 0U)
            {
                st->hdr.flags = time_synced ? LOG_FLAG_TIME_SYNCED : 0U;
                if (time_synced && st->degraded)
                {
                    st->hdr.flags |= LOG_FLAG_SYNC_DEGRADED;
                }
                if (st->gap_pending)
                {
                    st->hdr.flags  |= LOG_FLAG_GAP;
                    st->gap_pending = false;
                }
                st->hdr.t0_us = t_first_us +
                                (((int64_t)i * LOG_US_PER_S) /
                                 (int64_t)st->hdr.rate_hz);
                st->hdr.sample_index = st->sample_index;
            }
            log_block_put_sample(st->buf, st->hdr.sample_count, &samples[i]);
            st->hdr.sample_count++;
            st->sample_index++;
        }
    }
    return rc;
}

void log_store_set_degraded(log_store_t *st)
{
    if ((st != NULL) && st->recording)
    {
        st->degraded = true;
    }
}

log_status_t log_store_gap(log_store_t *st, uint32_t lost)
{
    log_status_t rc;

    if (st == NULL)
    {
        return LOG_ERR_PARAM;
    }
    if (!st->recording)
    {
        return LOG_ERR_STATE;
    }

    /* Samples of one block must be contiguous: close it first. */
    rc = prv_write_block(st, 0U);
    st->sample_index += lost;
    st->gap_pending   = true;
    st->gap_count++;
    return rc;
}

log_status_t log_store_stop(log_store_t *st, uint8_t end_flags)
{
    log_status_t rc;
    log_status_t rc_close;
    uint8_t      flags = end_flags;

    if (st == NULL)
    {
        return LOG_ERR_PARAM;
    }
    if (!st->recording)
    {
        return LOG_ERR_STATE;
    }

    rc = prv_write_block(st, LOG_FLAG_SESSION_END);
    if (rc == LOG_ERR_FULL)
    {
        rc = LOG_OK;  /* the RAM block is lost; reported by the flag */
    }
    if (st->full)
    {
        flags |= LOG_END_FULL;
    }

    rc_close = log_index_close(&st->index, st->pos, st->blocks_written,
                               st->samples_written, flags);
    st->recording = false;
    log_block_clear(st->buf);

    return (rc != LOG_OK) ? rc : rc_close;
}

log_status_t log_store_prepare(log_store_t *st, uint32_t n)
{
    uint32_t     target;
    log_status_t rc = LOG_OK;

    if (st == NULL)
    {
        return LOG_ERR_PARAM;
    }
    if ((n > 0U) && (st->wp < st->log_blocks))
    {
        /* Round up to the end of a 64 KB group: callers that step a few
         * blocks at a time then stay on the group grid (RD-2). */
        target = LOG_FIRST_LOG_BLOCK + st->wp + n;
        target = ((target + (LOG_BIG_ERASE_BLOCKS - 1U)) /
                  LOG_BIG_ERASE_BLOCKS) * LOG_BIG_ERASE_BLOCKS;
        target -= LOG_FIRST_LOG_BLOCK;
        if (target > st->log_blocks)
        {
            target = st->log_blocks;
        }
        rc = prv_ensure_erased(st, target - 1U, true);
    }
    return rc;
}

log_status_t log_store_erase_session(log_store_t *st, uint32_t session_id)
{
    uint8_t      pos;
    uint32_t     wp;
    log_status_t rc;

    if (st == NULL)
    {
        return LOG_ERR_PARAM;
    }
    if (st->recording)
    {
        return LOG_ERR_STATE;
    }
    if (!prv_find_live(st, session_id, &pos))
    {
        return LOG_ERR_NOT_FOUND;
    }

    rc = log_index_delete(&st->index, pos);
    if (rc == LOG_OK)
    {
        wp = prv_compute_wp(st);
        if (wp != st->wp)
        {
            st->wp         = wp;
            st->erased_end = wp;  /* old data there: erase before use */
        }
    }
    return rc;
}

log_status_t log_store_erase_all(log_store_t *st)
{
    log_status_t rc;

    if (st == NULL)
    {
        return LOG_ERR_PARAM;
    }
    if (st->recording)
    {
        return LOG_ERR_STATE;
    }

    /* Empty index first, then log block 0: the scan stops there. */
    rc = log_index_rewrite(&st->index, NULL, 0U);
    if (rc == LOG_OK)
    {
        st->wp         = 0U;
        st->erased_end = 0U;
        rc = prv_ensure_erased(st, 0U, false);
    }
    return rc;
}

uint8_t log_store_session_count(const log_store_t *st)
{
    uint8_t i;
    uint8_t n = 0U;

    for (i = 0U; i < st->index.count; i++)
    {
        if (!st->index.rec[i].deleted)
        {
            n++;
        }
    }
    return n;
}

const log_session_t *log_store_session_at(const log_store_t *st, uint8_t n)
{
    const log_session_t *found = NULL;
    uint8_t              i;
    uint8_t              live = 0U;

    for (i = 0U; (i < st->index.count) && (found == NULL); i++)
    {
        if (!st->index.rec[i].deleted)
        {
            if (live == n)
            {
                found = &st->index.rec[i];
            }
            live++;
        }
    }
    return found;
}

const log_session_t *log_store_session_find(const log_store_t *st,
                                            uint32_t session_id)
{
    uint8_t pos;

    return prv_find_live(st, session_id, &pos) ? &st->index.rec[pos] : NULL;
}

log_status_t log_store_read_block(const log_store_t *st, uint32_t block,
                                  uint8_t *buf)
{
    log_status_t rc = LOG_OK;

    if ((st == NULL) || (buf == NULL) || (block >= st->log_blocks))
    {
        return LOG_ERR_PARAM;
    }
    if (st->flash->read(st->flash->ctx, prv_block_ofs(block), buf,
                        (size_t)LOG_BLOCK_SIZE) != 0)
    {
        rc = LOG_ERR_FLASH;
    }
    return rc;
}

uint32_t log_store_free_blocks(const log_store_t *st)
{
    return (st->wp < st->log_blocks) ? (st->log_blocks - st->wp) : 0U;
}
