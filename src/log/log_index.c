/**
 * @file    log_index.c
 * @brief   Session index in two flash sectors (docs/log_format.md 5).
 */

#include <string.h>

#include <zephyr/sys/crc.h>

#include "log_index.h"
#include "sismo_le.h"

#define IDX_SECTOR_MAGIC     (0x48444953UL)  /* "SIDH" */
#define IDX_RECORD_MAGIC     (0x58444953UL)  /* "SIDX" */
#define IDX_VERSION          (1U)

#define IDX_SECTOR_HDR_LEN   (32U)
#define IDX_RECORD_LEN       (64U)

/* Sector header offsets. */
#define SH_OFS_MAGIC         (0U)
#define SH_OFS_VERSION       (4U)
#define SH_OFS_GENERATION    (8U)
#define SH_OFS_NEXT_ID       (12U)   /* RD-3: never decreases */
#define SH_OFS_CRC           (28U)

/* Record offsets (docs/log_format.md 5.2). */
#define RC_OFS_MAGIC         (0U)
#define RC_OFS_SESSION_ID    (4U)
#define RC_OFS_FIRST_BLOCK   (8U)
#define RC_OFS_RATE_HZ       (12U)
#define RC_OFS_RANGE         (14U)
#define RC_OFS_NODE_ID       (15U)
#define RC_OFS_START_US      (16U)
#define RC_OFS_WHEEL         (24U)
#define RC_OFS_START_FLAGS   (25U)
#define RC_OFS_NAME          (28U)
#define RC_OFS_START_CRC     (40U)
#define RC_START_LEN         (44U)   /* start part incl. its CRC */
#define RC_OFS_DELETED       (44U)
#define RC_OFS_END           (48U)
#define RC_OFS_BLOCK_COUNT   (48U)
#define RC_OFS_SAMPLE_COUNT  (52U)
#define RC_OFS_END_FLAGS     (56U)
#define RC_OFS_END_CRC       (60U)
#define RC_END_LEN           (16U)

#define IDX_DELETED_MARK     (0x00U)

/* ---- Private helpers --------------------------------------------------- */

static uint32_t prv_sector_ofs(uint8_t sector)
{
    return (uint32_t)sector * (uint32_t)LOG_BLOCK_SIZE;
}

static uint32_t prv_slot_ofs(uint8_t sector, uint8_t slot)
{
    return prv_sector_ofs(sector) + (uint32_t)IDX_SECTOR_HDR_LEN +
           ((uint32_t)slot * (uint32_t)IDX_RECORD_LEN);
}

static log_status_t prv_read(const log_index_t *idx, uint32_t ofs,
                             uint8_t *buf, size_t len)
{
    log_status_t st = LOG_OK;

    if (idx->flash->read(idx->flash->ctx, ofs, buf, len) != 0)
    {
        st = LOG_ERR_FLASH;
    }
    return st;
}

static log_status_t prv_program(const log_index_t *idx, uint32_t ofs,
                                const uint8_t *buf, size_t len)
{
    log_status_t st = LOG_OK;

    if (idx->flash->program(idx->flash->ctx, ofs, buf, len) != 0)
    {
        st = LOG_ERR_FLASH;
    }
    return st;
}

static log_status_t prv_erase_sector(const log_index_t *idx, uint8_t sector)
{
    log_status_t st = LOG_OK;

    if (idx->flash->erase(idx->flash->ctx, prv_sector_ofs(sector),
                          (size_t)LOG_BLOCK_SIZE) != 0)
    {
        st = LOG_ERR_FLASH;
    }
    return st;
}

static void prv_encode_start(const log_session_t *s, uint8_t *r)
{
    le_put_u32(&r[RC_OFS_MAGIC], IDX_RECORD_MAGIC);
    le_put_u32(&r[RC_OFS_SESSION_ID], s->session_id);
    le_put_u32(&r[RC_OFS_FIRST_BLOCK], s->first_block);
    le_put_u16(&r[RC_OFS_RATE_HZ], s->rate_hz);
    r[RC_OFS_RANGE]   = s->range;
    r[RC_OFS_NODE_ID] = s->node_id;
    le_put_i64(&r[RC_OFS_START_US], s->start_us);
    r[RC_OFS_WHEEL]       = s->wheel;
    r[RC_OFS_START_FLAGS] = s->start_flags;
    r[RC_OFS_START_FLAGS + 1U] = 0U;
    r[RC_OFS_START_FLAGS + 2U] = 0U;
    (void)memcpy(&r[RC_OFS_NAME], s->name, (size_t)LOG_SESSION_NAME_LEN);
    le_put_u32(&r[RC_OFS_START_CRC],
               crc32_ieee(r, (size_t)RC_OFS_START_CRC));
}

static void prv_encode_end(uint32_t block_count, uint32_t sample_count,
                           uint8_t end_flags, uint8_t *e)
{
    le_put_u32(&e[0], block_count);
    le_put_u32(&e[4], sample_count);
    e[8]  = end_flags;
    e[9]  = 0U;
    e[10] = 0U;
    e[11] = 0U;
    le_put_u32(&e[12], crc32_ieee(e, (size_t)12U));
}

/* Whole record as it should look in flash (used when rewriting a sector). */
static void prv_encode_full(const log_session_t *s, uint8_t *r)
{
    (void)memset(r, 0xFF, (size_t)IDX_RECORD_LEN);
    prv_encode_start(s, r);
    if (s->deleted)
    {
        r[RC_OFS_DELETED] = IDX_DELETED_MARK;
    }
    if (s->closed)
    {
        prv_encode_end(s->block_count, s->sample_count, s->end_flags,
                       &r[RC_OFS_END]);
    }
}

/* Decode a record read from flash. False if the start part is invalid. */
static bool prv_decode(const uint8_t *r, log_session_t *s)
{
    const uint8_t *e = &r[RC_OFS_END];

    if ((le_get_u32(&r[RC_OFS_MAGIC]) != IDX_RECORD_MAGIC) ||
        (le_get_u32(&r[RC_OFS_START_CRC]) !=
         crc32_ieee(r, (size_t)RC_OFS_START_CRC)))
    {
        return false;
    }

    (void)memset(s, 0, sizeof(*s));
    s->session_id  = le_get_u32(&r[RC_OFS_SESSION_ID]);
    s->first_block = le_get_u32(&r[RC_OFS_FIRST_BLOCK]);
    s->rate_hz     = le_get_u16(&r[RC_OFS_RATE_HZ]);
    s->range       = r[RC_OFS_RANGE];
    s->node_id     = r[RC_OFS_NODE_ID];
    s->start_us    = le_get_i64(&r[RC_OFS_START_US]);
    s->wheel       = r[RC_OFS_WHEEL];
    s->start_flags = r[RC_OFS_START_FLAGS];
    (void)memcpy(s->name, &r[RC_OFS_NAME], (size_t)LOG_SESSION_NAME_LEN);
    s->deleted     = (r[RC_OFS_DELETED] != 0xFFU);

    if (log_is_erased(e, (size_t)RC_END_LEN))
    {
        s->closed = false;  /* open: recording or interrupted */
    }
    else if (le_get_u32(&e[12]) == crc32_ieee(e, (size_t)12U))
    {
        s->closed       = true;
        s->block_count  = le_get_u32(&e[0]);
        s->sample_count = le_get_u32(&e[4]);
        s->end_flags    = e[8];
    }
    else
    {
        /* End part cut by power loss: treat as open; it can only be
         * fixed by rewriting the sector. */
        s->closed    = false;
        s->end_dirty = true;
    }

    return true;
}

/* Read a sector header. LOG_OK, *gen and *next_id if valid. */
static log_status_t prv_read_sector_hdr(const log_index_t *idx,
                                        uint8_t sector, uint32_t *gen,
                                        uint32_t *next_id)
{
    uint8_t      h[IDX_SECTOR_HDR_LEN];
    log_status_t st;

    st = prv_read(idx, prv_sector_ofs(sector), h, sizeof(h));
    if (st == LOG_OK)
    {
        if ((le_get_u32(&h[SH_OFS_MAGIC]) == IDX_SECTOR_MAGIC) &&
            (h[SH_OFS_VERSION] == (uint8_t)IDX_VERSION) &&
            (le_get_u32(&h[SH_OFS_CRC]) ==
             crc32_ieee(h, (size_t)SH_OFS_CRC)))
        {
            *gen = le_get_u32(&h[SH_OFS_GENERATION]);
            *next_id = le_get_u32(&h[SH_OFS_NEXT_ID]);
        }
        else
        {
            st = LOG_ERR_EMPTY;
        }
    }
    return st;
}

/* Remove deleted records from RAM and rewrite the sector. */
static log_status_t prv_compact(log_index_t *idx)
{
    uint8_t i;
    uint8_t n = 0U;

    for (i = 0U; i < idx->count; i++)
    {
        if (!idx->rec[i].deleted)
        {
            if (n != i)
            {
                idx->rec[n] = idx->rec[i];
            }
            n++;
        }
    }
    return log_index_rewrite(idx, idx->rec, n);
}

/* ---- Public API -------------------------------------------------------- */

log_status_t log_index_load(log_index_t *idx, const log_flash_t *flash)
{
    uint32_t     gen0 = 0U;
    uint32_t     gen1 = 0U;
    uint32_t     next0 = 0U;
    uint32_t     next1 = 0U;
    log_status_t st0;
    log_status_t st1;
    log_status_t st = LOG_OK;
    uint8_t      r[IDX_RECORD_LEN];
    uint8_t      slot;
    bool         done = false;

    if ((idx == NULL) || (flash == NULL))
    {
        return LOG_ERR_PARAM;
    }

    (void)memset(idx, 0, sizeof(*idx));
    idx->flash = flash;

    st0 = prv_read_sector_hdr(idx, 0U, &gen0, &next0);
    st1 = prv_read_sector_hdr(idx, 1U, &gen1, &next1);
    if ((st0 == LOG_ERR_FLASH) || (st1 == LOG_ERR_FLASH))
    {
        return LOG_ERR_FLASH;
    }
    if ((st0 != LOG_OK) && (st1 != LOG_OK))
    {
        return LOG_ERR_EMPTY;
    }

    /* Higher generation wins; the signed difference handles wrap-around. */
    if ((st0 == LOG_OK) &&
        ((st1 != LOG_OK) || ((int32_t)(gen0 - gen1) > 0)))
    {
        idx->sector     = 0U;
        idx->generation = gen0;
        idx->next_id    = next0;
    }
    else
    {
        idx->sector     = 1U;
        idx->generation = gen1;
        idx->next_id    = next1;
    }
    idx->valid = true;

    for (slot = 0U; (slot < LOG_INDEX_SLOTS) && !done && (st == LOG_OK);
         slot++)
    {
        st = prv_read(idx, prv_slot_ofs(idx->sector, slot), r, sizeof(r));
        if (st == LOG_OK)
        {
            if (log_is_erased(r, sizeof(r)))
            {
                done = true;  /* first never-written slot */
            }
            else
            {
                idx->next_slot = (uint8_t)(slot + 1U);
                if (prv_decode(r, &idx->rec[idx->count]))
                {
                    idx->rec[idx->count].slot = slot;
                    idx->count++;
                }
                /* else: slot cut by power loss, skipped and not reused */
            }
        }
    }

    return st;
}

log_status_t log_index_rewrite(log_index_t *idx, const log_session_t *recs,
                               uint8_t count)
{
    uint8_t      h[IDX_SECTOR_HDR_LEN];
    uint8_t      r[IDX_RECORD_LEN];
    uint8_t      new_sector;
    uint8_t      old_sector;
    uint32_t     new_gen;
    uint32_t     next_id;
    uint8_t      i;
    log_status_t st;

    if ((idx == NULL) || (count > LOG_INDEX_SLOTS) ||
        ((recs == NULL) && (count > 0U)))
    {
        return LOG_ERR_PARAM;
    }

    if (idx->valid)
    {
        new_sector = (uint8_t)(1U - idx->sector);
        new_gen    = idx->generation + 1U;
    }
    else
    {
        new_sector = 0U;
        new_gen    = 1U;
    }
    old_sector = (uint8_t)(1U - new_sector);

    /* RD-3: the counter never decreases. It covers every ID the current
     * index knows (also those being dropped, e.g. by Erase all) and the
     * records being written (e.g. rebuilt by a header scan). */
    next_id = log_index_next_id(idx);
    for (i = 0U; i < count; i++)
    {
        if (recs[i].session_id >= next_id)
        {
            next_id = recs[i].session_id + 1U;
        }
    }

    /* Records first, sector header last: the new sector only becomes
     * valid once it is complete. */
    st = prv_erase_sector(idx, new_sector);
    for (i = 0U; (i < count) && (st == LOG_OK); i++)
    {
        prv_encode_full(&recs[i], r);
        st = prv_program(idx, prv_slot_ofs(new_sector, i), r, sizeof(r));
    }
    if (st == LOG_OK)
    {
        (void)memset(h, 0, sizeof(h));
        le_put_u32(&h[SH_OFS_MAGIC], IDX_SECTOR_MAGIC);
        h[SH_OFS_VERSION] = (uint8_t)IDX_VERSION;
        le_put_u32(&h[SH_OFS_GENERATION], new_gen);
        le_put_u32(&h[SH_OFS_NEXT_ID], next_id);
        le_put_u32(&h[SH_OFS_CRC], crc32_ieee(h, (size_t)SH_OFS_CRC));
        st = prv_program(idx, prv_sector_ofs(new_sector), h, sizeof(h));
    }
    if (st == LOG_OK)
    {
        if (recs != idx->rec)
        {
            (void)memmove(idx->rec, recs, (size_t)count * sizeof(recs[0]));
        }
        for (i = 0U; i < count; i++)
        {
            idx->rec[i].slot      = i;
            idx->rec[i].end_dirty = false;
        }
        idx->count      = count;
        idx->next_slot  = count;
        idx->sector     = new_sector;
        idx->generation = new_gen;
        idx->next_id    = next_id;
        idx->valid      = true;

        /* Only now drop the old copy. */
        st = prv_erase_sector(idx, old_sector);
    }

    return st;
}

log_status_t log_index_add(log_index_t *idx, const log_session_t *start,
                           uint8_t *pos)
{
    uint8_t       r[IDX_RECORD_LEN];
    log_session_t *s;
    log_status_t  st = LOG_OK;

    if ((idx == NULL) || (start == NULL) || (pos == NULL))
    {
        return LOG_ERR_PARAM;
    }

    if (!idx->valid)
    {
        st = log_index_rewrite(idx, NULL, 0U);
    }
    if ((st == LOG_OK) && (idx->next_slot >= LOG_INDEX_SLOTS))
    {
        st = prv_compact(idx);
    }
    if ((st == LOG_OK) && (idx->next_slot >= LOG_INDEX_SLOTS))
    {
        st = LOG_ERR_INDEX_FULL;
    }

    if (st == LOG_OK)
    {
        s = &idx->rec[idx->count];
        *s = *start;
        s->deleted   = false;
        s->closed    = false;
        s->end_dirty = false;
        s->slot      = idx->next_slot;

        (void)memset(r, 0xFF, sizeof(r));
        prv_encode_start(s, r);
        st = prv_program(idx, prv_slot_ofs(idx->sector, s->slot), r,
                         (size_t)RC_START_LEN);
        /* The slot is used even if programming failed half-way. */
        idx->next_slot++;
        if (st == LOG_OK)
        {
            *pos = idx->count;
            idx->count++;
        }
    }

    return st;
}

log_status_t log_index_close(log_index_t *idx, uint8_t pos,
                             uint32_t block_count, uint32_t sample_count,
                             uint8_t end_flags)
{
    uint8_t        e[RC_END_LEN];
    log_session_t *s;
    log_status_t   st;

    if ((idx == NULL) || (pos >= idx->count) || idx->rec[pos].closed)
    {
        return LOG_ERR_PARAM;
    }

    s = &idx->rec[pos];
    s->block_count  = block_count;
    s->sample_count = sample_count;
    s->end_flags    = end_flags;
    s->closed       = true;

    if (s->end_dirty)
    {
        st = log_index_rewrite(idx, idx->rec, idx->count);
    }
    else
    {
        prv_encode_end(block_count, sample_count, end_flags, e);
        st = prv_program(idx,
                         prv_slot_ofs(idx->sector, s->slot) +
                         (uint32_t)RC_OFS_END,
                         e, sizeof(e));
    }

    return st;
}

log_status_t log_index_delete(log_index_t *idx, uint8_t pos)
{
    const uint8_t mark = IDX_DELETED_MARK;
    log_status_t  st;

    if ((idx == NULL) || (pos >= idx->count))
    {
        return LOG_ERR_PARAM;
    }

    st = prv_program(idx,
                     prv_slot_ofs(idx->sector, idx->rec[pos].slot) +
                     (uint32_t)RC_OFS_DELETED,
                     &mark, 1U);
    if (st == LOG_OK)
    {
        idx->rec[pos].deleted = true;
    }
    return st;
}

bool log_index_find(const log_index_t *idx, uint32_t session_id,
                    uint8_t *pos)
{
    uint8_t i;
    bool    found = false;

    for (i = 0U; (i < idx->count) && !found; i++)
    {
        if (idx->rec[i].session_id == session_id)
        {
            *pos  = i;
            found = true;
        }
    }
    return found;
}

uint32_t log_index_max_id(const log_index_t *idx)
{
    uint8_t  i;
    uint32_t max = 0U;

    for (i = 0U; i < idx->count; i++)
    {
        if (idx->rec[i].session_id > max)
        {
            max = idx->rec[i].session_id;
        }
    }
    return max;
}

uint32_t log_index_next_id(const log_index_t *idx)
{
    uint32_t next = idx->next_id;
    uint32_t max  = log_index_max_id(idx);

    if ((max + 1U) > next)
    {
        next = max + 1U;  /* 0 if max is 0xFFFFFFFF: ID space exhausted */
    }
    return next;
}
