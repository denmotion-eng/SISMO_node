/**
 * @file    proto_cmd.c
 * @brief   Command parser and handlers (docs/protocol.md 5).
 */

#include <errno.h>
#include <string.h>

#include "dsp_defs.h"
#include "proto_cmd.h"
#include "sismo_le.h"

#define PROTO_RATE_LOW_HZ        (1600U)
#define PROTO_RATE_HIGH_HZ       (3200U)
#define PROTO_FFT_MAX_HZ         (200U)
#define PROTO_NODE_ID_MAX        (254U)
#define PROTO_DURATION_MAX_S     (7U * 24U * 3600U)
#define PROTO_MS_PER_S           (1000U)
#define PROTO_US_PER_MS          (1000LL)
/* A scheduled start (REC_START_ALL start_at_us, step R7): at least 10 ms and
 * at most 60 s ahead of the node's synced clock when the request arrives. */
#define PROTO_START_LEAD_MIN_US  (10000LL)
#define PROTO_START_LEAD_MAX_US  (60000000LL)

#define PROTO_LIST_ENTRY_LEN     (44U)
#define PROTO_BULK_DATA_HDR_LEN  (6U)    /* block u32, offset u16 */

#define PROTO_STATE_IDLE         (0U)
#define PROTO_STATE_RECORDING    (1U)
#define PROTO_STATE_WAITING      (2U)
#define PROTO_STATE_DOWNLOADING  (3U)
#define PROTO_STATE_DFU          (4U)    /* step 10b */

/* ---- Private helpers --------------------------------------------------- */

static uint8_t prv_map(log_status_t rc)
{
    uint8_t st;

    switch (rc)
    {
        case LOG_OK:             st = PROTO_ST_OK;          break;
        case LOG_ERR_FLASH:      st = PROTO_ST_FLASH_ERROR; break;
        case LOG_ERR_FULL:       st = PROTO_ST_FLASH_FULL;  break;
        case LOG_ERR_INDEX_FULL: st = PROTO_ST_FLASH_FULL;  break;
        case LOG_ERR_STATE:      st = PROTO_ST_RECORDING;   break;
        case LOG_ERR_EXISTS:     st = PROTO_ST_EXISTS;      break;
        case LOG_ERR_NOT_FOUND:  st = PROTO_ST_NOT_FOUND;   break;
        case LOG_ERR_PARAM:      st = PROTO_ST_BAD_PARAM;   break;
        default:                 st = PROTO_ST_INTERNAL;    break;
    }
    return st;
}

static uint32_t prv_now_ms(const proto_ctx_t *ctx)
{
    return ctx->ops.uptime_ms(ctx->ops.ctx);
}

static int64_t prv_now_us(const proto_ctx_t *ctx, bool *synced)
{
    int64_t t = 0;

    *synced = false;
    if (ctx->ops.now_us != NULL)
    {
        t = ctx->ops.now_us(ctx->ops.ctx, synced);
    }
    return t;
}

static bool prv_cacheable(uint8_t id)
{
    bool c;

    switch (id)
    {
        case PROTO_CMD_REC_START:
        case PROTO_CMD_REC_START_ALL:
        case PROTO_CMD_REC_STOP:
        case PROTO_CMD_SESS_ERASE:
        case PROTO_CMD_ERASE_ALL_PREPARE:
        case PROTO_CMD_ERASE_ALL_CONFIRM:
        case PROTO_CMD_SET_RATE:
        case PROTO_CMD_SET_RANGE:
        case PROTO_CMD_SET_PREVIEW:
        case PROTO_CMD_SET_IDENTITY:
        case PROTO_CMD_REBOOT:
        case PROTO_CMD_ENTER_DFU:
        case PROTO_CMD_PAIR_OPEN:
        case PROTO_CMD_UNPAIR:
            c = true;
            break;
        default:
            c = false;
            break;
    }
    return c;
}

static uint8_t prv_save(proto_ctx_t *ctx)
{
    uint8_t st = PROTO_ST_OK;

    if ((ctx->ops.config_save != NULL) &&
        (ctx->ops.config_save(ctx->ops.ctx, &ctx->cfg) != 0))
    {
        st = PROTO_ST_INTERNAL;
    }
    return st;
}

static void prv_clock_session(const proto_ctx_t *ctx, bool recording,
                              bool synced)
{
    if (ctx->ops.clock_session != NULL)
    {
        ctx->ops.clock_session(ctx->ops.ctx, recording, synced);
    }
}

/* Node clock locked to the receiver (GET_TIME sync_state, step 9c). */
static bool prv_locked(const proto_ctx_t *ctx)
{
    proto_time_t t;

    (void)memset(&t, 0, sizeof(t));
    return (ctx->ops.get_time != NULL) &&
           (ctx->ops.get_time(ctx->ops.ctx, &t) == 0) &&
           (t.sync_state == PROTO_SYNC_LOCKED);
}

static void prv_set_start_at(proto_ctx_t *ctx, int64_t start_at_us)
{
    ctx->start_at_us = start_at_us;
    if (ctx->ops.set_start_at != NULL)
    {
        ctx->ops.set_start_at(ctx->ops.ctx, start_at_us);
    }
}

/* A scheduled start not reached yet (REC_STATUS state 2). */
static bool prv_waiting(const proto_ctx_t *ctx)
{
    bool synced;

    return ctx->store->recording && (ctx->start_at_us != 0) &&
           (prv_now_us(ctx, &synced) < ctx->start_at_us);
}

static log_status_t prv_stop_recording(proto_ctx_t *ctx, uint8_t end_flags)
{
    log_status_t rc;

    if (ctx->ops.sampling_stop != NULL)
    {
        ctx->ops.sampling_stop(ctx->ops.ctx);
    }
    ctx->stop_at_valid = false;
    prv_set_start_at(ctx, 0);
    rc = log_store_stop(ctx->store, end_flags);
    prv_clock_session(ctx, false, false);
    return rc;
}

/* ---- Health ------------------------------------------------------------ */

static uint8_t prv_get_version(const proto_ctx_t *ctx, size_t max_frame,
                               uint8_t *out, uint16_t *out_len)
{
    out[0] = ctx->version.major;
    out[1] = ctx->version.minor;
    out[2] = ctx->version.patch;
    out[3] = (uint8_t)PROTO_VERSION;
    (void)memcpy(&out[4], ctx->version.extra, 8U);
    (void)memcpy(&out[12], ctx->version.git_hash, 8U);
    le_put_u16(&out[20], (uint16_t)max_frame);
    *out_len = 22U;
    return PROTO_ST_OK;
}

static uint8_t prv_get_environment(const proto_ctx_t *ctx, uint8_t *out,
                                   uint16_t *out_len)
{
    proto_env_t env;

    if (ctx->ops.read_environment == NULL)
    {
        return PROTO_ST_UNSUPPORTED;
    }
    (void)memset(&env, 0, sizeof(env));
    if (ctx->ops.read_environment(ctx->ops.ctx, &env) != 0)
    {
        return PROTO_ST_SENSOR_ERROR;
    }

    out[0] = env.temp_source;
    le_put_i16(&out[1], env.temp_centi_c);
    le_put_i16(&out[3], env.die_centi_c);
    out[5] = env.humidity_state;
    le_put_u16(&out[6], env.rh_centi_pct);
    *out_len = 8U;
    return PROTO_ST_OK;
}

static uint8_t prv_self_test(const proto_ctx_t *ctx, uint8_t *out,
                             uint16_t *out_len)
{
    proto_selftest_t res;

    if (ctx->ops.self_test == NULL)
    {
        return PROTO_ST_UNSUPPORTED;
    }
    (void)memset(&res, 0, sizeof(res));
    if (ctx->ops.self_test(ctx->ops.ctx, &res) != 0)
    {
        return PROTO_ST_INTERNAL;
    }

    le_put_u16(&out[0], res.failed_mask);
    out[2] = res.adxl_devid_ad;
    out[3] = res.adxl_devid_mst;
    out[4] = res.adxl_partid;
    (void)memcpy(&out[5], res.flash_jedec_id, 3U);
    out[8] = res.humidity_present;
    *out_len = 9U;
    return PROTO_ST_OK;
}

/* ---- Recording --------------------------------------------------------- */

static uint8_t prv_rec_start(proto_ctx_t *ctx, const proto_frame_t *req,
                             uint8_t *out, uint16_t *out_len)
{
    const bool           all = (req->id == PROTO_CMD_REC_START_ALL);
    const uint8_t       *p = req->payload;
    const log_session_t *s;
    log_start_t          start;
    uint32_t             duration_s;
    uint32_t             id = 0U;
    int64_t              start_at = 0;
    int64_t              now_us;
    int64_t              lead_us = 0;
    bool                 synced;
    bool                 locked;
    log_status_t         rc;
    uint8_t              flags = 0U;
    uint16_t             at_ofs;

    /* Old form (protocol 1): no start_flags, read as 0. New form: u8
     * start_flags after name, then start_at_us (step 9b). */
    if (req->payload_len == (all ? 29U : 21U))
    {
        flags  = p[20];
        at_ofs = 21U;
    }
    else if (req->payload_len == (all ? 28U : 20U))
    {
        at_ofs = 20U;
    }
    else
    {
        return PROTO_ST_BAD_LENGTH;
    }
    if ((flags & (uint8_t)~PROTO_START_FLAGS_KNOWN) != 0U)
    {
        return PROTO_ST_BAD_PARAM;
    }
    if (ctx->store->recording)
    {
        return PROTO_ST_RECORDING;
    }
    if (ctx->bulk.active || ctx->dfu_mode)
    {
        return PROTO_ST_BUSY;   /* a download, or DFU mode (step 10b) */
    }

    duration_s = le_get_u32(&p[4]);
    if (duration_s > PROTO_DURATION_MAX_S)
    {
        return PROTO_ST_BAD_PARAM;
    }

    /* Step 9c: a start while not locked to the receiver clock needs
     * allow_unsynced; a future start needs the lock whatever the flags. */
    locked = prv_locked(ctx);
    if (all)
    {
        start_at = le_get_i64(&p[at_ofs]);
    }
    if (start_at != 0)
    {
        /* Scheduled start (step R7): on the synced clock only, with the
         * same session ID on every node, 10 ms to 60 s ahead. */
        if (!locked)
        {
            return PROTO_ST_NOT_SYNCED;
        }
        if (le_get_u32(&p[0]) == 0U)
        {
            return PROTO_ST_BAD_PARAM;
        }
        now_us  = prv_now_us(ctx, &synced);
        lead_us = start_at - now_us;
        if ((lead_us < PROTO_START_LEAD_MIN_US) ||
            (lead_us > PROTO_START_LEAD_MAX_US))
        {
            return PROTO_ST_BAD_PARAM;
        }
    }
    else if (!locked && ((flags & PROTO_START_ALLOW_UNSYNCED) == 0U))
    {
        return PROTO_ST_NOT_SYNCED;
    }
    else
    {
        /* start now */
    }

    /* The session keeps this base to its end (handoff.md section 11): set
     * it before reading the start time. */
    prv_clock_session(ctx, true, locked);
    (void)memset(&start, 0, sizeof(start));
    start.start_us    = prv_now_us(ctx, &synced);
    if (start_at != 0)
    {
        start.start_us = start_at;
    }
    ctx->start_flags  = flags;
    start.session_id  = le_get_u32(&p[0]);
    start.rate_hz     = ctx->cfg.rate_hz;
    start.range       = ctx->cfg.range;
    start.lsb_per_g   = (uint16_t)PROTO_LSB_PER_G;
    start.node_id     = ctx->cfg.node_id;
    start.wheel       = ctx->cfg.wheel;
    start.time_synced = synced;
    (void)memcpy(start.name, &p[8], (size_t)LOG_SESSION_NAME_LEN);

    rc = log_store_start(ctx->store, &start, &id);
    if (rc != LOG_OK)
    {
        prv_clock_session(ctx, false, false);
        return prv_map(rc);
    }

    /* Before the samples flow, so none before start_at is stored. */
    prv_set_start_at(ctx, start_at);
    if ((ctx->ops.sampling_start != NULL) &&
        (ctx->ops.sampling_start(ctx->ops.ctx, start.rate_hz,
                                 start.range) != 0))
    {
        /* No data: drop the empty session again. */
        (void)log_store_stop(ctx->store, 0U);
        prv_set_start_at(ctx, 0);
        prv_clock_session(ctx, false, false);
        (void)log_store_erase_session(ctx->store, id);
        return PROTO_ST_SENSOR_ERROR;
    }

    /* Always set: a session stopped outside the protocol (log full in the
     * recorder) leaves its old stop time behind. The duration counts from
     * the scheduled start. */
    ctx->stop_at_valid = (duration_s > 0U);
    if (ctx->stop_at_valid)
    {
        ctx->stop_at_ms = prv_now_ms(ctx) +
                          (uint32_t)(lead_us / PROTO_US_PER_MS) +
                          (duration_s * PROTO_MS_PER_S);
    }

    s = log_store_session_find(ctx->store, id);
    le_put_u32(&out[0], id);
    le_put_u32(&out[4], (s != NULL) ? s->first_block : 0U);
    *out_len = 8U;
    return PROTO_ST_OK;
}

static uint8_t prv_rec_stop(proto_ctx_t *ctx, uint8_t *out, uint16_t *out_len)
{
    uint32_t     id;
    log_status_t rc;

    bool         waiting;

    if (!ctx->store->recording)
    {
        return PROTO_ST_NOT_RECORDING;
    }

    id      = ctx->store->hdr.session_id;
    waiting = prv_waiting(ctx) && (ctx->store->samples_written == 0U);
    rc = prv_stop_recording(ctx, 0U);
    if (rc != LOG_OK)
    {
        return prv_map(rc);
    }
    if (waiting)
    {
        /* Cancelled before its start: nothing to keep (step R7). */
        rc = log_store_erase_session(ctx->store, id);
        if (rc != LOG_OK)
        {
            return prv_map(rc);
        }
    }

    le_put_u32(&out[0], id);
    le_put_u32(&out[4], ctx->store->blocks_written);
    le_put_u32(&out[8], ctx->store->samples_written);
    *out_len = 12U;
    return PROTO_ST_OK;
}

static uint8_t prv_rec_status(const proto_ctx_t *ctx, uint8_t *out,
                              uint16_t *out_len)
{
    const log_store_t *st = ctx->store;
    bool               synced;
    uint8_t            state = PROTO_STATE_IDLE;

    if (prv_waiting(ctx))
    {
        state = PROTO_STATE_WAITING;
    }
    else if (st->recording)
    {
        state = PROTO_STATE_RECORDING;
    }
    else if (ctx->bulk.active)
    {
        state = PROTO_STATE_DOWNLOADING;
    }
    else if (ctx->dfu_mode)
    {
        state = PROTO_STATE_DFU;
    }
    else
    {
        /* idle */
    }
    (void)prv_now_us(ctx, &synced);

    out[0] = state;
    le_put_u32(&out[1], st->recording ? st->hdr.session_id : 0U);
    le_put_u32(&out[5], st->recording ? st->blocks_written : 0U);
    le_put_u32(&out[9], st->recording ? st->gap_count : 0U);
    le_put_u32(&out[13], log_store_free_blocks(st));
    le_put_u32(&out[17], st->log_blocks);
    le_put_u16(&out[21], ctx->cfg.rate_hz);
    out[23] = ctx->cfg.range;
    out[24] = synced ? 1U : 0U;
    *out_len = 25U;
    return PROTO_ST_OK;
}

/* ---- Sessions ---------------------------------------------------------- */

static uint8_t prv_sess_list(const proto_ctx_t *ctx, const proto_frame_t *req,
                             uint8_t *out, size_t cap, uint16_t *out_len)
{
    const log_store_t   *st = ctx->store;
    const log_session_t *s;
    uint8_t             *e;
    uint8_t              total = log_store_session_count(st);
    uint8_t              first;
    uint8_t              n = 0U;
    size_t               max_n;
    uint32_t             blocks;
    uint8_t              flags;
    bool                 current;

    if (req->payload_len != 1U)
    {
        return PROTO_ST_BAD_LENGTH;
    }
    first = req->payload[0];
    max_n = (cap - 2U) / (size_t)PROTO_LIST_ENTRY_LEN;

    while (((size_t)n < max_n) && (((uint16_t)first + n) < total))
    {
        s = log_store_session_at(st, (uint8_t)(first + n));
        e = &out[2U + ((size_t)n * (size_t)PROTO_LIST_ENTRY_LEN)];
        current = st->recording && (s->session_id == st->hdr.session_id);
        blocks  = current ? st->blocks_written : s->block_count;

        flags = 0U;
        if (!s->closed)
        {
            flags |= 0x01U;
        }
        if ((s->end_flags & LOG_END_RECOVERED) != 0U)
        {
            flags |= 0x02U;
        }
        if ((s->start_flags & LOG_START_TIME_SYNCED) != 0U)
        {
            flags |= 0x04U;
        }

        le_put_u32(&e[0], s->session_id);
        le_put_u32(&e[4], s->first_block);
        le_put_u32(&e[8], blocks);
        le_put_u32(&e[12], current ? st->samples_written : s->sample_count);
        le_put_i64(&e[16], s->start_us);
        le_put_u16(&e[24], s->rate_hz);
        e[26] = s->range;
        e[27] = flags;
        e[28] = s->node_id;
        e[29] = s->wheel;
        le_put_u16(&e[30], 0U);
        (void)memcpy(&e[32], s->name, (size_t)LOG_SESSION_NAME_LEN);
        n++;
    }

    out[0] = total;
    out[1] = n;
    *out_len = (uint16_t)(2U + ((size_t)n * (size_t)PROTO_LIST_ENTRY_LEN));
    return PROTO_ST_OK;
}

static uint8_t prv_sess_read(proto_ctx_t *ctx, uint8_t transport,
                             size_t max_frame, const proto_frame_t *req,
                             uint8_t *out, uint16_t *out_len)
{
    const log_store_t   *st = ctx->store;
    const log_session_t *s;
    const uint8_t       *p = req->payload;
    uint8_t              mode;
    uint32_t             a;
    uint32_t             b;
    uint32_t             count;
    uint32_t             first;
    uint32_t             avail;
    size_t               chunk;

    if (req->payload_len != 13U)
    {
        return PROTO_ST_BAD_LENGTH;
    }
    if (st->recording)
    {
        return PROTO_ST_RECORDING;
    }
    if (ctx->bulk.active)
    {
        return PROTO_ST_BUSY;
    }

    mode  = p[0];
    a     = le_get_u32(&p[1]);
    b     = le_get_u32(&p[5]);
    count = le_get_u32(&p[9]);

    if (mode == 0U)
    {
        s = log_store_session_find(st, a);
        if (s == NULL)
        {
            return PROTO_ST_NOT_FOUND;
        }
        if (b > s->block_count)
        {
            return PROTO_ST_BAD_PARAM;
        }
        first = s->first_block + b;
        avail = s->block_count - b;
    }
    else if (mode == 1U)
    {
        if (a >= st->log_blocks)
        {
            return PROTO_ST_BAD_PARAM;
        }
        first = a;
        avail = st->log_blocks - a;
    }
    else
    {
        return PROTO_ST_BAD_PARAM;
    }

    chunk = max_frame - (size_t)PROTO_RSP_OVERHEAD -
            (size_t)PROTO_BULK_DATA_HDR_LEN;
    if (chunk > (size_t)LOG_BLOCK_SIZE)
    {
        chunk = (size_t)LOG_BLOCK_SIZE;
    }
    if (count > avail)
    {
        count = avail;
    }

    ctx->bulk.active     = true;
    ctx->bulk.abort      = false;
    ctx->bulk.evt_seq    = 0U;   /* each download counts its events */
    ctx->bulk.transport  = transport;
    ctx->bulk.next_block = first;
    ctx->bulk.end_block  = first + count;
    ctx->bulk.sent       = 0U;
    ctx->bulk.offset     = 0U;
    ctx->bulk.chunk_len  = (uint16_t)chunk;
    ctx->bulk.loaded     = false;
    ctx->bulk.last_ms    = prv_now_ms(ctx);

    le_put_u32(&out[0], count);
    le_put_u16(&out[4], (uint16_t)chunk);
    *out_len = 6U;
    return PROTO_ST_OK;
}

static uint8_t prv_sess_erase(proto_ctx_t *ctx, const proto_frame_t *req)
{
    if (req->payload_len != 4U)
    {
        return PROTO_ST_BAD_LENGTH;
    }
    if (ctx->store->recording)
    {
        return PROTO_ST_RECORDING;
    }
    if (ctx->bulk.active)
    {
        return PROTO_ST_BUSY;
    }
    return prv_map(log_store_erase_session(ctx->store,
                                           le_get_u32(req->payload)));
}

static uint8_t prv_erase_prepare(proto_ctx_t *ctx, uint8_t *out,
                                 uint16_t *out_len)
{
    if (ctx->store->recording)
    {
        return PROTO_ST_RECORDING;
    }

    ctx->nonce       = ctx->ops.random32(ctx->ops.ctx);
    ctx->nonce_ms    = prv_now_ms(ctx);
    ctx->nonce_valid = true;

    le_put_u32(&out[0], ctx->nonce);
    *out_len = 4U;
    return PROTO_ST_OK;
}

static uint8_t prv_erase_confirm(proto_ctx_t *ctx, const proto_frame_t *req)
{
    bool ok;

    if (req->payload_len != 8U)
    {
        return PROTO_ST_BAD_LENGTH;
    }

    ok = ctx->nonce_valid &&
         ((prv_now_ms(ctx) - ctx->nonce_ms) < PROTO_NONCE_LIFETIME_MS) &&
         (le_get_u32(&req->payload[0]) == ctx->nonce) &&
         (le_get_u32(&req->payload[4]) == PROTO_ERASE_ALL_CODE);

    /* One attempt per nonce, right or wrong. */
    ctx->nonce_valid = false;

    if (!ok)
    {
        return PROTO_ST_BAD_CONFIRM;
    }
    if (ctx->store->recording)
    {
        return PROTO_ST_RECORDING;
    }
    if (ctx->bulk.active)
    {
        return PROTO_ST_BUSY;
    }
    return prv_map(log_store_erase_all(ctx->store));
}

/* ---- Config ------------------------------------------------------------ */

static uint8_t prv_set_rate(proto_ctx_t *ctx, const proto_frame_t *req)
{
    uint16_t rate;

    if (req->payload_len != 2U)
    {
        return PROTO_ST_BAD_LENGTH;
    }
    if (ctx->store->recording)
    {
        return PROTO_ST_RECORDING;
    }
    rate = le_get_u16(req->payload);
    if ((rate != PROTO_RATE_LOW_HZ) && (rate != PROTO_RATE_HIGH_HZ))
    {
        return PROTO_ST_BAD_PARAM;
    }
    ctx->cfg.rate_hz = rate;
    return prv_save(ctx);
}

static uint8_t prv_set_range(proto_ctx_t *ctx, const proto_frame_t *req)
{
    if (req->payload_len != 1U)
    {
        return PROTO_ST_BAD_LENGTH;
    }
    if (ctx->store->recording)
    {
        return PROTO_ST_RECORDING;
    }
    if (req->payload[0] > LOG_RANGE_MAX)
    {
        return PROTO_ST_BAD_PARAM;
    }
    ctx->cfg.range = req->payload[0];
    return prv_save(ctx);
}

static void prv_put_preview(const proto_config_t *cfg, uint8_t *out)
{
    out[0] = cfg->preview_mode;
    out[1] = cfg->preview_axes;
    le_put_u16(&out[2], cfg->fft_max_hz);
    out[4] = cfg->fft_scale;
    le_put_u16(&out[5], cfg->raw_rate_hz);
}

static uint8_t prv_set_preview(proto_ctx_t *ctx, const proto_frame_t *req)
{
    const uint8_t *p = req->payload;
    uint16_t       fft_max;
    uint16_t       raw_rate;

    if (req->payload_len != 7U)
    {
        return PROTO_ST_BAD_LENGTH;
    }
    fft_max  = le_get_u16(&p[2]);
    raw_rate = le_get_u16(&p[5]);
    if ((p[0] > 2U) || (p[1] > 7U) || ((p[0] != 0U) && (p[1] == 0U)) ||
        (fft_max == 0U) || (fft_max > PROTO_FFT_MAX_HZ) || (p[4] > 1U) ||
        !dsp_raw_rate_supported(raw_rate))
    {
        return PROTO_ST_BAD_PARAM;
    }
    ctx->cfg.preview_mode = p[0];
    ctx->cfg.preview_axes = p[1];
    ctx->cfg.fft_max_hz   = fft_max;
    ctx->cfg.fft_scale    = p[4];
    ctx->cfg.raw_rate_hz  = raw_rate;
    return prv_save(ctx);
}

static uint8_t prv_set_identity(proto_ctx_t *ctx, const proto_frame_t *req)
{
    const uint8_t *p = req->payload;

    if (req->payload_len != 2U)
    {
        return PROTO_ST_BAD_LENGTH;
    }
    if (ctx->store->recording)
    {
        return PROTO_ST_RECORDING;
    }
    if ((p[0] == 0U) || (p[0] > PROTO_NODE_ID_MAX) ||
        (p[1] < LOG_WHEEL_FL) || (p[1] > LOG_WHEEL_RR))
    {
        return PROTO_ST_BAD_PARAM;
    }
    ctx->cfg.node_id = p[0];
    ctx->cfg.wheel   = p[1];
    return prv_save(ctx);
}

/* ---- Sync and maintenance ---------------------------------------------- */

static uint8_t prv_get_time(const proto_ctx_t *ctx, uint8_t *out,
                            uint16_t *out_len)
{
    proto_time_t t;

    if (ctx->ops.get_time == NULL)
    {
        return PROTO_ST_UNSUPPORTED;
    }
    (void)memset(&t, 0, sizeof(t));
    if (ctx->ops.get_time(ctx->ops.ctx, &t) != 0)
    {
        return PROTO_ST_INTERNAL;
    }
    le_put_i64(&out[0], t.now_us);
    out[8] = t.sync_state;
    le_put_i32(&out[9], t.last_correction_us);
    le_put_u32(&out[13], t.ms_since_sync);
    le_put_i32(&out[17], t.rate_ppb);  /* appended 2027-01-01, same version */
    le_put_i32(&out[21], t.slew_ppb);
    *out_len = 25U;
    return PROTO_ST_OK;
}

static uint8_t prv_maintenance(proto_ctx_t *ctx, void (*hook)(void *ctx))
{
    if (hook == NULL)
    {
        return PROTO_ST_UNSUPPORTED;
    }
    if (ctx->store->recording)
    {
        (void)prv_stop_recording(ctx, 0U);
    }
    hook(ctx->ops.ctx);
    return PROTO_ST_OK;
}

/* ---- Firmware update (step 10b, docs/dfu.md 5) ------------------------- */

/* ENTER_DFU: refused while recording, waiting to start or downloading
 * (DFU-4); otherwise DFU mode, again if already in it (restarts the idle
 * time). */
static uint8_t prv_enter_dfu(proto_ctx_t *ctx, uint8_t transport)
{
    if ((ctx->ops.enter_dfu == NULL) || (ctx->ops.dfu_smp == NULL))
    {
        return PROTO_ST_UNSUPPORTED;
    }
    if (ctx->store->recording || ctx->bulk.active)
    {
        return PROTO_ST_BUSY;
    }
    ctx->dfu_mode      = true;
    ctx->dfu_last_ms   = prv_now_ms(ctx);
    ctx->dfu_transport = transport;
    ctx->ops.enter_dfu(ctx->ops.ctx);
    return PROTO_ST_OK;
}

/* DFU_SMP: one SMP packet to MCUmgr, its reply as the payload. */
static uint8_t prv_dfu_smp(proto_ctx_t *ctx, uint8_t transport,
                           const proto_frame_t *req, uint8_t *out, size_t cap,
                           uint16_t *out_len)
{
    size_t  n = 0U;
    int32_t rc;

    if (ctx->ops.dfu_smp == NULL)
    {
        return PROTO_ST_UNSUPPORTED;
    }
    if ((req->payload_len == 0U) || (req->payload_len > PROTO_DFU_SMP_MAX))
    {
        return PROTO_ST_BAD_LENGTH;
    }
    if (!ctx->dfu_mode)
    {
        return PROTO_ST_BUSY;
    }
    ctx->dfu_last_ms   = prv_now_ms(ctx);
    ctx->dfu_transport = transport;
    rc = ctx->ops.dfu_smp(ctx->ops.ctx, req->payload, req->payload_len, out,
                          cap, &n);
    if (rc == -ENOMEM)
    {
        return PROTO_ST_BUSY;
    }
    if ((rc != 0) || (n > cap) || (n > UINT16_MAX))
    {
        return PROTO_ST_INTERNAL;
    }
    *out_len = (uint16_t)n;
    return PROTO_ST_OK;
}

/* ---- Security (step 10a, docs/security.md 4) --------------------------- */

static uint8_t prv_pair_open(const proto_ctx_t *ctx, uint8_t transport,
                             const proto_frame_t *req, uint8_t *out,
                             uint16_t *out_len)
{
    uint16_t window_s;
    uint16_t left = 0U;

    if (transport != PROTO_TRANSPORT_USB)
    {
        return PROTO_ST_USB_ONLY;
    }
    if (req->payload_len != 2U)
    {
        return PROTO_ST_BAD_LENGTH;
    }
    window_s = le_get_u16(req->payload);
    if (window_s > PROTO_PAIR_WINDOW_MAX_S)
    {
        return PROTO_ST_BAD_PARAM;
    }
    if (ctx->ops.pair_open == NULL)
    {
        return PROTO_ST_UNSUPPORTED;
    }
    if (ctx->ops.pair_open(ctx->ops.ctx, window_s, &left) != 0)
    {
        return PROTO_ST_INTERNAL;
    }
    le_put_u16(out, left);
    *out_len = 2U;
    return PROTO_ST_OK;
}

static uint8_t prv_bond_list(const proto_ctx_t *ctx, uint8_t *out,
                             size_t cap, uint16_t *out_len)
{
    proto_bonds_t b;
    uint8_t       i;
    size_t        n;

    if (ctx->ops.bond_list == NULL)
    {
        return PROTO_ST_UNSUPPORTED;
    }
    (void)memset(&b, 0, sizeof(b));
    if ((ctx->ops.bond_list(ctx->ops.ctx, &b) != 0) ||
        (b.count > PROTO_BONDS_MAX))
    {
        return PROTO_ST_INTERNAL;
    }
    n = 5U + ((size_t)b.count * PROTO_BT_ADDR_LEN);
    if (n > cap)
    {
        return PROTO_ST_INTERNAL;
    }
    out[0] = b.count;
    out[1] = (uint8_t)PROTO_BONDS_MAX;
    le_put_u16(&out[2], b.window_s_left);
    out[4] = b.link_security;
    for (i = 0U; i < b.count; i++)
    {
        (void)memcpy(&out[5U + ((size_t)i * PROTO_BT_ADDR_LEN)], b.addr[i],
                     PROTO_BT_ADDR_LEN);
    }
    *out_len = (uint16_t)n;
    return PROTO_ST_OK;
}

static uint8_t prv_unpair(const proto_ctx_t *ctx, uint8_t transport,
                          const proto_frame_t *req, uint8_t *out,
                          uint16_t *out_len)
{
    uint8_t left = 0U;
    int32_t rc;

    if (transport != PROTO_TRANSPORT_USB)
    {
        return PROTO_ST_USB_ONLY;
    }
    if (req->payload_len != PROTO_BT_ADDR_LEN)
    {
        return PROTO_ST_BAD_LENGTH;
    }
    if (ctx->ops.unpair == NULL)
    {
        return PROTO_ST_UNSUPPORTED;
    }
    rc = ctx->ops.unpair(ctx->ops.ctx, req->payload, &left);
    if (rc == -ENOENT)
    {
        return PROTO_ST_NOT_FOUND;
    }
    if (rc != 0)
    {
        return PROTO_ST_INTERNAL;
    }
    out[0]   = left;
    *out_len = 1U;
    return PROTO_ST_OK;
}

/* ---- Dispatcher -------------------------------------------------------- */

static uint8_t prv_expect_empty(const proto_frame_t *req)
{
    return (req->payload_len == 0U) ? PROTO_ST_OK : PROTO_ST_BAD_LENGTH;
}

static uint8_t prv_dispatch(proto_ctx_t *ctx, uint8_t transport,
                            size_t max_frame, const proto_frame_t *req,
                            uint8_t *out, size_t cap, uint16_t *out_len)
{
    uint8_t st;

    *out_len = 0U;

    switch (req->id)
    {
        case PROTO_CMD_GET_VERSION:
            st = prv_expect_empty(req);
            if (st == PROTO_ST_OK)
            {
                st = prv_get_version(ctx, max_frame, out, out_len);
            }
            break;
        case PROTO_CMD_GET_BATTERY:
            st = prv_expect_empty(req);
            if (st == PROTO_ST_OK)
            {
                st = PROTO_ST_UNSUPPORTED;  /* no fuel gauge yet */
            }
            break;
        case PROTO_CMD_GET_ENVIRONMENT:
            st = prv_expect_empty(req);
            if (st == PROTO_ST_OK)
            {
                st = prv_get_environment(ctx, out, out_len);
            }
            break;
        case PROTO_CMD_SELF_TEST:
            st = prv_expect_empty(req);
            if (st == PROTO_ST_OK)
            {
                st = prv_self_test(ctx, out, out_len);
            }
            break;
        case PROTO_CMD_REC_START:
        case PROTO_CMD_REC_START_ALL:
            st = prv_rec_start(ctx, req, out, out_len);
            break;
        case PROTO_CMD_REC_STOP:
            st = prv_expect_empty(req);
            if (st == PROTO_ST_OK)
            {
                st = prv_rec_stop(ctx, out, out_len);
            }
            break;
        case PROTO_CMD_REC_STATUS:
            st = prv_expect_empty(req);
            if (st == PROTO_ST_OK)
            {
                st = prv_rec_status(ctx, out, out_len);
            }
            break;
        case PROTO_CMD_SESS_LIST:
            st = prv_sess_list(ctx, req, out, cap, out_len);
            break;
        case PROTO_CMD_SESS_READ:
            st = prv_sess_read(ctx, transport, max_frame, req, out, out_len);
            break;
        case PROTO_CMD_SESS_READ_ABORT:
            st = prv_expect_empty(req);
            if ((st == PROTO_ST_OK) && ctx->bulk.active)
            {
                ctx->bulk.abort = true;
            }
            break;
        case PROTO_CMD_SESS_ERASE:
            st = prv_sess_erase(ctx, req);
            break;
        case PROTO_CMD_ERASE_ALL_PREPARE:
            st = prv_expect_empty(req);
            if (st == PROTO_ST_OK)
            {
                st = prv_erase_prepare(ctx, out, out_len);
            }
            break;
        case PROTO_CMD_ERASE_ALL_CONFIRM:
            st = prv_erase_confirm(ctx, req);
            break;
        case PROTO_CMD_GET_RATE:
            st = prv_expect_empty(req);
            if (st == PROTO_ST_OK)
            {
                le_put_u16(out, ctx->cfg.rate_hz);
                *out_len = 2U;
            }
            break;
        case PROTO_CMD_SET_RATE:
            st = prv_set_rate(ctx, req);
            break;
        case PROTO_CMD_GET_RANGE:
            st = prv_expect_empty(req);
            if (st == PROTO_ST_OK)
            {
                out[0] = ctx->cfg.range;
                *out_len = 1U;
            }
            break;
        case PROTO_CMD_SET_RANGE:
            st = prv_set_range(ctx, req);
            break;
        case PROTO_CMD_GET_PREVIEW:
            st = prv_expect_empty(req);
            if (st == PROTO_ST_OK)
            {
                prv_put_preview(&ctx->cfg, out);
                *out_len = 7U;
            }
            break;
        case PROTO_CMD_SET_PREVIEW:
            st = prv_set_preview(ctx, req);
            break;
        case PROTO_CMD_GET_IDENTITY:
            st = prv_expect_empty(req);
            if (st == PROTO_ST_OK)
            {
                out[0] = ctx->cfg.node_id;
                out[1] = ctx->cfg.wheel;
                *out_len = 2U;
            }
            break;
        case PROTO_CMD_SET_IDENTITY:
            st = prv_set_identity(ctx, req);
            break;
        case PROTO_CMD_GET_TIME:
            st = prv_expect_empty(req);
            if (st == PROTO_ST_OK)
            {
                st = prv_get_time(ctx, out, out_len);
            }
            break;
        case PROTO_CMD_REBOOT:
            st = prv_expect_empty(req);
            if (st == PROTO_ST_OK)
            {
                st = prv_maintenance(ctx, ctx->ops.reboot);
            }
            break;
        case PROTO_CMD_ENTER_DFU:
            st = prv_expect_empty(req);
            if (st == PROTO_ST_OK)
            {
                st = prv_enter_dfu(ctx, transport);
            }
            break;
        case PROTO_CMD_DFU_SMP:
            st = prv_dfu_smp(ctx, transport, req, out, cap, out_len);
            break;
        case PROTO_CMD_PAIR_OPEN:
            st = prv_pair_open(ctx, transport, req, out, out_len);
            break;
        case PROTO_CMD_BOND_LIST:
            st = prv_expect_empty(req);
            if (st == PROTO_ST_OK)
            {
                st = prv_bond_list(ctx, out, cap, out_len);
            }
            break;
        case PROTO_CMD_UNPAIR:
            st = prv_unpair(ctx, transport, req, out, out_len);
            break;
        default:
            st = PROTO_ST_UNKNOWN_CMD;
            break;
    }

    if (st != PROTO_ST_OK)
    {
        *out_len = 0U;  /* errors carry no payload */
    }
    return st;
}

/* ---- Public API -------------------------------------------------------- */

void proto_config_default(proto_config_t *cfg)
{
    (void)memset(cfg, 0, sizeof(*cfg));
    cfg->rate_hz      = (uint16_t)PROTO_RATE_HIGH_HZ;
    cfg->range        = 2U;                 /* +/-2 g */
    cfg->node_id      = 0U;                 /* unset */
    cfg->wheel        = LOG_WHEEL_UNSET;
    cfg->preview_mode = 1U;                 /* FFT */
    cfg->preview_axes = 7U;
    cfg->fft_max_hz   = (uint16_t)PROTO_FFT_MAX_HZ;
    cfg->fft_scale    = 0U;
    cfg->raw_rate_hz  = 200U;
}

int32_t proto_init(proto_ctx_t *ctx, log_store_t *store,
                   const proto_ops_t *ops, const proto_config_t *cfg,
                   const proto_version_t *version)
{
    if ((ctx == NULL) || (store == NULL) || (ops == NULL) || (cfg == NULL) ||
        (version == NULL) || (ops->uptime_ms == NULL) ||
        (ops->random32 == NULL))
    {
        return -1;
    }

    (void)memset(ctx, 0, sizeof(*ctx));
    ctx->store   = store;
    ctx->ops     = *ops;
    ctx->cfg     = *cfg;
    ctx->version = *version;
    return 0;
}

bool proto_handle(proto_ctx_t *ctx, uint8_t transport, size_t max_frame,
                  const uint8_t *frame, size_t len,
                  uint8_t *rsp, size_t rsp_cap, size_t *rsp_len)
{
    proto_frame_t  req;
    proto_cache_t *c;
    size_t         cap;
    uint32_t       now;
    uint16_t       plen = 0U;
    uint8_t        st;
    bool           send = false;

    if ((ctx == NULL) || (rsp == NULL) || (rsp_len == NULL) ||
        (transport >= PROTO_TRANSPORT_COUNT))
    {
        return false;
    }

    cap = (rsp_cap < max_frame) ? rsp_cap : max_frame;
    if ((cap < (size_t)(PROTO_RSP_OVERHEAD + PROTO_LIST_ENTRY_LEN + 2U)) ||
        (proto_frame_parse_request(frame, len, &req) != PROTO_FRAME_OK))
    {
        return false;  /* dropped: the host retries after its timeout */
    }

    if (req.id == PROTO_CMD_SYNC_BEACON)
    {
        /* 20-byte form only (protocol 2); the 12-byte form is ignored. */
        if ((req.payload_len == PROTO_BEACON_LEN) &&
            (ctx->ops.sync_beacon != NULL))
        {
            proto_beacon_t b;

            b.central_us    = le_get_i64(&req.payload[0]);
            b.seq           = le_get_u32(&req.payload[8]);
            b.event_counter = le_get_u16(&req.payload[12]);
            b.epoch         = req.payload[14];
            b.flags         = req.payload[15];
            b.boot_id       = le_get_u32(&req.payload[16]);
            ctx->ops.sync_beacon(ctx->ops.ctx, &b);
        }
        return false;  /* never answered */
    }

    now = prv_now_ms(ctx);
    c   = &ctx->cache[transport];

    if (prv_cacheable(req.id) && c->valid && (c->id == req.id) &&
        (c->seq == req.seq) && ((now - c->time_ms) < PROTO_RETRY_WINDOW_MS) &&
        ((size_t)c->len <= cap))
    {
        /* Retry of a request already executed: same answer, no re-run. */
        (void)memcpy(rsp, c->frame, (size_t)c->len);
        *rsp_len = (size_t)c->len;
        return true;
    }

    st = prv_dispatch(ctx, transport, cap, &req, &rsp[PROTO_RSP_HDR_LEN],
                      cap - (size_t)PROTO_RSP_OVERHEAD, &plen);

    if (proto_frame_finish(rsp, cap, req.id, req.seq, st, plen, rsp_len) ==
        PROTO_FRAME_OK)
    {
        send = true;
        if (prv_cacheable(req.id) && (*rsp_len <= sizeof(c->frame)))
        {
            c->valid   = true;
            c->id      = req.id;
            c->seq     = req.seq;
            c->time_ms = now;
            c->len     = (uint16_t)*rsp_len;
            (void)memcpy(c->frame, rsp, *rsp_len);
        }
    }
    return send;
}

void proto_tick(proto_ctx_t *ctx)
{
    if (ctx == NULL)
    {
        return;
    }

    /* Host stopped reading a download: cancel it so the node is free. */
    if (ctx->bulk.active &&
        ((prv_now_ms(ctx) - ctx->bulk.last_ms) >= PROTO_BULK_STALL_MS))
    {
        ctx->bulk.active = false;
        ctx->bulk_stalls++;
    }

    /* DFU mode left when the host has gone quiet (step 10b). */
    if (ctx->dfu_mode &&
        ((prv_now_ms(ctx) - ctx->dfu_last_ms) >= PROTO_DFU_IDLE_MS))
    {
        ctx->dfu_mode = false;
    }

    if (!ctx->store->recording)
    {
        return;
    }

    if (ctx->store->full)
    {
        (void)prv_stop_recording(ctx, LOG_END_FULL);
    }
    else if (ctx->stop_at_valid &&
             ((int32_t)(prv_now_ms(ctx) - ctx->stop_at_ms) >= 0))
    {
        (void)prv_stop_recording(ctx, LOG_END_DURATION);
    }
    else
    {
        /* still recording */
    }
}

bool proto_bulk_next(proto_ctx_t *ctx, uint8_t transport, uint8_t *buf,
                     size_t cap, size_t *len)
{
    proto_bulk_t *b;
    uint8_t      *p;
    size_t        n;
    uint8_t       reason = PROTO_BULK_DONE;
    bool          end = false;

    if ((ctx == NULL) || (buf == NULL) || (len == NULL) ||
        !ctx->bulk.active || (ctx->bulk.transport != transport))
    {
        return false;
    }

    b = &ctx->bulk;
    p = &buf[PROTO_RSP_HDR_LEN];

    if (b->abort)
    {
        end    = true;
        reason = PROTO_BULK_ABORTED;
    }
    else if (b->next_block >= b->end_block)
    {
        end = true;
    }
    else if (!b->loaded)
    {
        if (log_store_read_block(ctx->store, b->next_block, b->buf) == LOG_OK)
        {
            b->loaded = true;
            b->offset = 0U;
        }
        else
        {
            end    = true;
            reason = PROTO_BULK_FLASH_ERROR;
        }
    }
    else
    {
        /* block already in RAM */
    }

    if (end)
    {
        if (cap < (size_t)(PROTO_RSP_OVERHEAD + 5U))
        {
            return false;
        }
        le_put_u32(&p[0], b->sent);
        p[4] = reason;
        b->active = false;
        return proto_frame_finish(buf, cap, PROTO_EVT_BULK_END, b->evt_seq++,
                                  PROTO_ST_OK, 5U, len) == PROTO_FRAME_OK;
    }

    n = (size_t)LOG_BLOCK_SIZE - (size_t)b->offset;
    if (n > (size_t)b->chunk_len)
    {
        n = (size_t)b->chunk_len;
    }
    if (cap < ((size_t)PROTO_RSP_OVERHEAD + (size_t)PROTO_BULK_DATA_HDR_LEN + n))
    {
        return false;
    }

    le_put_u32(&p[0], b->next_block);
    le_put_u16(&p[4], b->offset);
    (void)memcpy(&p[PROTO_BULK_DATA_HDR_LEN], &b->buf[b->offset], n);

    b->last_ms = prv_now_ms(ctx);
    b->offset  = (uint16_t)(b->offset + n);
    if (b->offset >= (uint16_t)LOG_BLOCK_SIZE)
    {
        b->next_block++;
        b->sent++;
        b->loaded = false;
    }

    return proto_frame_finish(buf, cap, PROTO_EVT_BULK_DATA, b->evt_seq++,
                              PROTO_ST_OK,
                              (uint16_t)(PROTO_BULK_DATA_HDR_LEN + n),
                              len) == PROTO_FRAME_OK;
}
