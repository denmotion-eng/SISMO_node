/**
 * @file    log_format.c
 * @brief   Flash log block format v1: encode and check (no flash I/O).
 */

#include <string.h>

#include <zephyr/sys/crc.h>

#include "log_format.h"
#include "sismo_le.h"

/* Header field offsets (docs/log_format.md 3.1). */
#define HDR_OFS_MAGIC         (0U)
#define HDR_OFS_VERSION       (4U)
#define HDR_OFS_HEADER_LEN    (5U)
#define HDR_OFS_FLAGS         (6U)
#define HDR_OFS_SESSION_ID    (8U)
#define HDR_OFS_SEQ           (12U)
#define HDR_OFS_T0_US         (16U)
#define HDR_OFS_SAMPLE_INDEX  (24U)
#define HDR_OFS_RATE_HZ       (28U)
#define HDR_OFS_LSB_PER_G     (30U)
#define HDR_OFS_RANGE         (32U)
#define HDR_OFS_NODE_ID       (33U)
#define HDR_OFS_SAMPLE_COUNT  (34U)
#define HDR_OFS_CRC           (36U)

#define LOG_ERASED_WORD       (0xFFFFFFFFUL)

/* ---- Private helpers --------------------------------------------------- */

static uint32_t prv_block_crc(const uint8_t *block, uint16_t count)
{
    uint32_t crc;

    crc = crc32_ieee(block, (size_t)HDR_OFS_CRC);
    crc = crc32_ieee_update(crc, &block[LOG_HDR_LEN],
                            (size_t)count * (size_t)LOG_SAMPLE_LEN);
    return crc;
}

static size_t prv_sample_ofs(uint16_t index)
{
    return (size_t)LOG_HDR_LEN + ((size_t)index * (size_t)LOG_SAMPLE_LEN);
}

/* ---- Public API -------------------------------------------------------- */

void log_block_clear(uint8_t *block)
{
    (void)memset(block, 0xFF, (size_t)LOG_BLOCK_SIZE);
}

void log_block_put_sample(uint8_t *block, uint16_t index,
                          const log_sample_t *sample)
{
    uint8_t *p = &block[prv_sample_ofs(index)];

    le_put_i16(&p[0], sample->x);
    le_put_i16(&p[2], sample->y);
    le_put_i16(&p[4], sample->z);
}

void log_block_get_sample(const uint8_t *block, uint16_t index,
                          log_sample_t *sample)
{
    const uint8_t *p = &block[prv_sample_ofs(index)];

    sample->x = le_get_i16(&p[0]);
    sample->y = le_get_i16(&p[2]);
    sample->z = le_get_i16(&p[4]);
}

log_status_t log_block_finish(uint8_t *block, const log_block_hdr_t *hdr)
{
    if ((block == NULL) || (hdr == NULL) || (hdr->sample_count == 0U) ||
        (hdr->sample_count > LOG_SAMPLES_PER_BLOCK))
    {
        return LOG_ERR_PARAM;
    }

    le_put_u32(&block[HDR_OFS_MAGIC], LOG_BLOCK_MAGIC);
    block[HDR_OFS_VERSION]    = (uint8_t)LOG_FORMAT_VERSION;
    block[HDR_OFS_HEADER_LEN] = (uint8_t)LOG_HDR_LEN;
    le_put_u16(&block[HDR_OFS_FLAGS], hdr->flags);
    le_put_u32(&block[HDR_OFS_SESSION_ID], hdr->session_id);
    le_put_u32(&block[HDR_OFS_SEQ], hdr->seq);
    le_put_i64(&block[HDR_OFS_T0_US], hdr->t0_us);
    le_put_u32(&block[HDR_OFS_SAMPLE_INDEX], hdr->sample_index);
    le_put_u16(&block[HDR_OFS_RATE_HZ], hdr->rate_hz);
    le_put_u16(&block[HDR_OFS_LSB_PER_G], hdr->lsb_per_g);
    block[HDR_OFS_RANGE]   = hdr->range;
    block[HDR_OFS_NODE_ID] = hdr->node_id;
    le_put_u16(&block[HDR_OFS_SAMPLE_COUNT], hdr->sample_count);
    le_put_u32(&block[HDR_OFS_CRC], prv_block_crc(block, hdr->sample_count));

    return LOG_OK;
}

log_status_t log_block_check(const uint8_t *block, log_block_hdr_t *hdr)
{
    uint32_t magic;
    uint16_t count;

    if ((block == NULL) || (hdr == NULL))
    {
        return LOG_ERR_PARAM;
    }

    magic = le_get_u32(&block[HDR_OFS_MAGIC]);
    if (magic == LOG_ERASED_WORD)
    {
        return LOG_ERR_EMPTY;
    }
    if (magic != LOG_BLOCK_MAGIC)
    {
        return LOG_ERR_MAGIC;
    }
    if (block[HDR_OFS_VERSION] != (uint8_t)LOG_FORMAT_VERSION)
    {
        return LOG_ERR_VERSION;
    }

    count = le_get_u16(&block[HDR_OFS_SAMPLE_COUNT]);
    if ((block[HDR_OFS_HEADER_LEN] != (uint8_t)LOG_HDR_LEN) ||
        (count == 0U) || (count > LOG_SAMPLES_PER_BLOCK))
    {
        return LOG_ERR_FORMAT;
    }
    if (le_get_u32(&block[HDR_OFS_CRC]) != prv_block_crc(block, count))
    {
        return LOG_ERR_CRC;
    }

    hdr->flags        = le_get_u16(&block[HDR_OFS_FLAGS]);
    hdr->session_id   = le_get_u32(&block[HDR_OFS_SESSION_ID]);
    hdr->seq          = le_get_u32(&block[HDR_OFS_SEQ]);
    hdr->t0_us        = le_get_i64(&block[HDR_OFS_T0_US]);
    hdr->sample_index = le_get_u32(&block[HDR_OFS_SAMPLE_INDEX]);
    hdr->rate_hz      = le_get_u16(&block[HDR_OFS_RATE_HZ]);
    hdr->lsb_per_g    = le_get_u16(&block[HDR_OFS_LSB_PER_G]);
    hdr->range        = block[HDR_OFS_RANGE];
    hdr->node_id      = block[HDR_OFS_NODE_ID];
    hdr->sample_count = count;

    return LOG_OK;
}

bool log_is_erased(const uint8_t *buf, size_t len)
{
    size_t i;
    bool   erased = true;

    for (i = 0U; (i < len) && erased; i++)
    {
        if (buf[i] != 0xFFU)
        {
            erased = false;
        }
    }

    return erased;
}
