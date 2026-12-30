/**
 * @file    test_log.c
 * @brief   Block log tests on the in-memory NOR fake: format, append,
 *          power-loss recovery, header scan, CRC failures, erase, index
 *          compaction, full log.
 */

#include <string.h>

#include <zephyr/sys/crc.h>
#include <zephyr/ztest.h>

#include "flash_fake.h"
#include "log_format.h"
#include "log_store.h"

/* 4 index/reserved blocks + 124 log blocks = 512 KB. */
#define TEST_BLOCKS      (128U)
#define TEST_LOG_BLOCKS  (TEST_BLOCKS - LOG_FIRST_LOG_BLOCK)
#define TEST_SIZE        (TEST_BLOCKS * LOG_BLOCK_SIZE)
#define TEST_RATE_HZ     (3200U)
#define SPB              (LOG_SAMPLES_PER_BLOCK)

static uint8_t      g_mem[TEST_SIZE];
static flash_fake_t g_fake;
static log_flash_t  g_flash;
static log_store_t  g_store;
static uint8_t      g_blk[LOG_BLOCK_SIZE];

/* ---- Helpers ----------------------------------------------------------- */

static log_sample_t sample_of(uint32_t i)
{
    log_sample_t s;

    s.x = (int16_t)(i & 0x7FFFU);
    s.y = (int16_t)(-(int32_t)(i & 0x3FFFU));
    s.z = (int16_t)((i * 3U) & 0x7FFFU);
    return s;
}

static int64_t time_of(uint32_t i)
{
    return ((int64_t)i * 1000000LL) / (int64_t)TEST_RATE_HZ;
}

static void reboot(void)
{
    flash_fake_power_on(&g_fake);
    zassert_equal(log_store_init(&g_store, &g_flash), LOG_OK, "init");
}

static uint32_t start(uint32_t id)
{
    log_start_t s;
    uint32_t    got = 0U;

    (void)memset(&s, 0, sizeof(s));
    s.session_id = id;
    s.rate_hz    = TEST_RATE_HZ;
    s.range      = 2U;
    s.lsb_per_g  = 1024U;
    s.node_id    = 3U;
    s.wheel      = LOG_WHEEL_FL;
    s.start_us   = 1000;
    (void)memcpy(s.name, "drive-1", 7U);
    zassert_equal(log_store_start(&g_store, &s, &got), LOG_OK, "start");
    return got;
}

/* Append samples first..first+n-1 in chunks of 32, like FIFO drains. */
static log_status_t append(uint32_t first, uint32_t n)
{
    log_sample_t chunk[32];
    uint32_t     done = 0U;
    uint32_t     k;
    uint32_t     m;
    log_status_t rc = LOG_OK;

    while ((done < n) && (rc == LOG_OK))
    {
        m = n - done;
        if (m > 32U)
        {
            m = 32U;
        }
        for (k = 0U; k < m; k++)
        {
            chunk[k] = sample_of(first + done + k);
        }
        rc = log_store_append(&g_store, chunk, m, time_of(first + done),
                              false);
        done += m;
    }
    return rc;
}

static log_status_t check_block(uint32_t block, log_block_hdr_t *hdr)
{
    zassert_equal(log_store_read_block(&g_store, block, g_blk), LOG_OK,
                  "read");
    return log_block_check(g_blk, hdr);
}

static void before(void *fixture)
{
    ARG_UNUSED(fixture);
    flash_fake_init(&g_fake, g_mem, TEST_SIZE, &g_flash);
    zassert_equal(log_store_init(&g_store, &g_flash), LOG_OK, "init");
}

static void after(void *fixture)
{
    ARG_UNUSED(fixture);
    zassert_equal(g_fake.violations, 0U, "programmed over unerased bits");
}

ZTEST_SUITE(log, NULL, NULL, before, after, NULL);

/* ---- Format ------------------------------------------------------------ */

ZTEST(log, test_crc32_vector)
{
    const uint8_t v[] = "123456789";

    zassert_equal(crc32_ieee(v, 9U), 0xCBF43926UL, "CRC-32 IEEE");
}

ZTEST(log, test_block_roundtrip_and_crc)
{
    log_block_hdr_t in;
    log_block_hdr_t out;
    log_sample_t    s;
    uint16_t        i;

    zassert_equal(LOG_HDR_LEN + (SPB * LOG_SAMPLE_LEN), LOG_BLOCK_SIZE,
                  "block geometry");

    (void)memset(&in, 0, sizeof(in));
    in.flags = LOG_FLAG_TIME_SYNCED; in.session_id = 0x01020304UL;
    in.seq = 7U; in.t0_us = -123456789LL; in.sample_index = 4732U;
    in.rate_hz = 1600U; in.lsb_per_g = 1024U; in.range = 3U;
    in.node_id = 9U; in.sample_count = 100U;

    log_block_clear(g_blk);
    for (i = 0U; i < 100U; i++)
    {
        s = sample_of(i);
        log_block_put_sample(g_blk, i, &s);
    }
    zassert_equal(log_block_finish(g_blk, &in), LOG_OK, "finish");
    (void)memset(&out, 0, sizeof(out));  /* padding must match in memcmp */
    zassert_equal(log_block_check(g_blk, &out), LOG_OK, "check");
    zassert_mem_equal(&in, &out, sizeof(in), "header roundtrip");

    /* Little-endian magic in flash reads "SBLK". */
    zassert_mem_equal(g_blk, "SBLK", 4U, "magic bytes");

    /* Bytes after the last sample are not covered by the CRC. */
    g_blk[LOG_HDR_LEN + (100U * LOG_SAMPLE_LEN)] = 0x00U;
    zassert_equal(log_block_check(g_blk, &out), LOG_OK, "unused payload");

    g_blk[LOG_HDR_LEN + 10U] ^= 0x01U;
    zassert_equal(log_block_check(g_blk, &out), LOG_ERR_CRC, "payload bit");
    g_blk[LOG_HDR_LEN + 10U] ^= 0x01U;

    g_blk[8] ^= 0x80U;
    zassert_equal(log_block_check(g_blk, &out), LOG_ERR_CRC, "header bit");
    g_blk[8] ^= 0x80U;

    g_blk[4] = 2U;
    zassert_equal(log_block_check(g_blk, &out), LOG_ERR_VERSION, "version");
    g_blk[4] = 1U;

    g_blk[0] = 0x00U;
    zassert_equal(log_block_check(g_blk, &out), LOG_ERR_MAGIC, "magic");

    log_block_clear(g_blk);
    zassert_equal(log_block_check(g_blk, &out), LOG_ERR_EMPTY, "erased");

    in.sample_count = 0U;
    zassert_equal(log_block_finish(g_blk, &in), LOG_ERR_PARAM, "count 0");
    in.sample_count = SPB + 1U;
    zassert_equal(log_block_finish(g_blk, &in), LOG_ERR_PARAM, "count 677");
}

/* ---- Append ------------------------------------------------------------ */

ZTEST(log, test_fresh_flash)
{
    zassert_equal(log_store_session_count(&g_store), 0U, "no sessions");
    zassert_equal(g_store.wp, 0U, "wp");
    zassert_equal(g_store.log_blocks, TEST_LOG_BLOCKS, "log size");
    zassert_equal(log_store_free_blocks(&g_store), TEST_LOG_BLOCKS, "free");
    zassert_true(g_store.index.valid, "empty index written");

    reboot();
    zassert_true(g_store.index.valid, "index reloads");
}

ZTEST(log, test_append_blocks_and_read_back)
{
    const uint32_t       n = (3U * SPB) + 100U;
    const log_session_t *s;
    log_block_hdr_t      h;
    log_sample_t         got;
    log_sample_t         want;
    uint32_t             b;
    uint16_t             i;

    zassert_equal(start(100U), 100U, "id");
    zassert_equal(append(0U, n), LOG_OK, "append");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");
    zassert_equal(g_store.blocks_written, 4U, "blocks");
    zassert_equal(g_store.samples_written, n, "samples");

    for (b = 0U; b < 4U; b++)
    {
        zassert_equal(check_block(b, &h), LOG_OK, "block %u", b);
        zassert_equal(h.session_id, 100U, "id");
        zassert_equal(h.seq, b, "seq");
        zassert_equal(h.sample_index, b * SPB, "sample_index");
        zassert_equal(h.t0_us, time_of(b * SPB), "t0 of block %u", b);
        zassert_equal(h.rate_hz, TEST_RATE_HZ, "rate");
        zassert_equal(h.lsb_per_g, 1024U, "scale");
        zassert_equal(h.node_id, 3U, "node");
        zassert_equal(h.sample_count, (b < 3U) ? SPB : 100U, "count");
        zassert_equal((h.flags & LOG_FLAG_SESSION_END) != 0U, b == 3U,
                      "end flag");
        for (i = 0U; i < h.sample_count; i++)
        {
            log_block_get_sample(g_blk, i, &got);
            want = sample_of((b * SPB) + i);
            zassert_mem_equal(&got, &want, sizeof(got), "sample");
        }
    }
    zassert_equal(check_block(4U, &h), LOG_ERR_EMPTY, "erased after end");

    reboot();
    s = log_store_session_find(&g_store, 100U);
    zassert_not_null(s, "listed after reboot");
    zassert_true(s->closed, "closed");
    zassert_equal(s->block_count, 4U, "blocks");
    zassert_equal(s->sample_count, n, "samples");
    zassert_equal(s->end_flags, 0U, "normal stop");
    zassert_mem_equal(s->name, "drive-1", 7U, "name");
    zassert_equal(g_store.wp, 4U, "wp after reboot");
}

ZTEST(log, test_stop_on_exact_block_boundary)
{
    log_block_hdr_t h;

    (void)start(1U);
    zassert_equal(append(0U, SPB), LOG_OK, "append");
    zassert_equal(g_store.blocks_written, 0U, "full block waits in RAM");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");
    zassert_equal(check_block(0U, &h), LOG_OK, "block");
    zassert_equal(h.sample_count, SPB, "full");
    zassert_true((h.flags & LOG_FLAG_SESSION_END) != 0U, "end flag");
}

ZTEST(log, test_gap_starts_new_block)
{
    log_block_hdr_t h;

    (void)start(1U);
    zassert_equal(append(0U, 100U), LOG_OK, "append");
    zassert_equal(log_store_gap(&g_store, 50U), LOG_OK, "gap");
    zassert_equal(append(150U, 700U), LOG_OK, "append");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");

    zassert_equal(check_block(0U, &h), LOG_OK, "b0");
    zassert_equal(h.sample_count, 100U, "partial before gap");
    zassert_equal(h.flags & LOG_FLAG_GAP, 0U, "no gap flag");

    zassert_equal(check_block(1U, &h), LOG_OK, "b1");
    zassert_true((h.flags & LOG_FLAG_GAP) != 0U, "gap flag");
    zassert_equal(h.sample_index, 150U, "index jumps by 50");
    zassert_equal(h.sample_count, SPB, "full");

    zassert_equal(check_block(2U, &h), LOG_OK, "b2");
    zassert_equal(h.sample_index, 150U + SPB, "index");
    zassert_equal(h.sample_count, 700U - SPB, "rest");
    zassert_equal(g_store.gap_count, 1U, "gap count");
}

/* A time step back (handoff step 5 fix, SISMO-1 session 14): the block
 * closes, the next one starts at the edge time with GAP and no index jump. */
ZTEST(log, test_time_step_gap_with_zero_lost)
{
    log_block_hdr_t h;
    log_sample_t    smp[16];
    int64_t         t_step = time_of(100U - 8U);  /* 8 periods back */
    uint32_t        k;

    for (k = 0U; k < 16U; k++)
    {
        smp[k] = sample_of(100U + k);
    }
    (void)start(1U);
    zassert_equal(append(0U, 100U), LOG_OK, "append");
    zassert_equal(log_store_gap(&g_store, 0U), LOG_OK, "gap, 0 lost");
    zassert_equal(log_store_append(&g_store, smp, 16U, t_step, false),
                  LOG_OK, "append after step");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");

    zassert_equal(check_block(0U, &h), LOG_OK, "b0");
    zassert_equal(h.sample_count, 100U, "closed at the step");
    zassert_equal(h.flags & LOG_FLAG_GAP, 0U, "no gap flag");

    zassert_equal(check_block(1U, &h), LOG_OK, "b1");
    zassert_true((h.flags & LOG_FLAG_GAP) != 0U, "gap flag");
    zassert_equal(h.sample_index, 100U, "no index jump");
    zassert_equal(h.t0_us, t_step, "t0 is the edge time");
    zassert_equal(h.sample_count, 16U, "samples");
    zassert_equal(g_store.gap_count, 1U, "gap count");
}

/* Step 9c: a synced session past the holdover limit. Blocks begun after
 * log_store_set_degraded() get SYNC_DEGRADED to the end of the session;
 * the block already begun keeps its flags; a new session starts clear. */
static void append_synced(uint32_t first, uint32_t n)
{
    log_sample_t chunk[32];
    uint32_t     done = 0U;
    uint32_t     k;
    uint32_t     m;

    while (done < n)
    {
        m = MIN(n - done, 32U);
        for (k = 0U; k < m; k++)
        {
            chunk[k] = sample_of(first + done + k);
        }
        zassert_equal(log_store_append(&g_store, chunk, m,
                                       time_of(first + done), true),
                      LOG_OK, "append");
        done += m;
    }
}

ZTEST(log, test_sync_degraded_sticky_from_next_block)
{
    log_block_hdr_t h;

    log_store_set_degraded(&g_store);  /* not recording: no effect */
    (void)start(1U);
    zassert_false(g_store.degraded, "");
    append_synced(0U, SPB + 10U);
    log_store_set_degraded(&g_store);
    append_synced(SPB + 10U, (2U * SPB) + 10U);
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");

    zassert_equal(check_block(0U, &h), LOG_OK, "b0");
    zassert_equal(h.flags, LOG_FLAG_TIME_SYNCED, "b0 flags 0x%x", h.flags);
    zassert_equal(check_block(1U, &h), LOG_OK, "b1");
    zassert_equal(h.flags & LOG_FLAG_SYNC_DEGRADED, 0U, "begun before");
    zassert_equal(check_block(2U, &h), LOG_OK, "b2");
    zassert_equal(h.flags & (LOG_FLAG_TIME_SYNCED | LOG_FLAG_SYNC_DEGRADED),
                  LOG_FLAG_TIME_SYNCED | LOG_FLAG_SYNC_DEGRADED, "b2");
    zassert_equal(check_block(3U, &h), LOG_OK, "b3");
    zassert_true((h.flags & LOG_FLAG_SYNC_DEGRADED) != 0U, "sticky");
    zassert_true((h.flags & LOG_FLAG_SESSION_END) != 0U, "last");

    (void)start(2U);
    append_synced(0U, 10U);
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");
    zassert_equal(check_block(4U, &h), LOG_OK, "b4");
    zassert_equal(h.flags & LOG_FLAG_SYNC_DEGRADED, 0U, "new session clear");
}

/* ---- Recovery ---------------------------------------------------------- */

ZTEST(log, test_reset_mid_recording_recovers)
{
    const log_session_t *s;

    (void)start(42U);
    /* 5 full blocks reach flash, 10 samples stay in RAM. */
    zassert_equal(append(0U, (5U * SPB) + 10U), LOG_OK, "append");
    zassert_equal(g_store.blocks_written, 5U, "written");

    reboot();  /* RAM lost, no Stop */

    s = log_store_session_find(&g_store, 42U);
    zassert_not_null(s, "session kept");
    zassert_true(s->closed, "closed by recovery");
    zassert_equal(s->end_flags, LOG_END_RECOVERED, "recovered flag");
    zassert_equal(s->block_count, 5U, "blocks");
    zassert_equal(s->sample_count, 5U * SPB, "only RAM samples lost");
    zassert_equal(g_store.wp, 5U, "wp");

    zassert_equal(start(0U), 43U, "next id");
    zassert_equal(append(0U, 10U), LOG_OK, "append");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");
    zassert_equal(log_store_session_find(&g_store, 43U)->first_block, 5U,
                  "after the recovered one");
}

ZTEST(log, test_power_loss_while_programming_a_block)
{
    /* Cut in the payload pages, then in the header page. */
    static const int64_t budgets[] = { 1000, 3840 + 10 };
    const log_session_t *s;
    log_block_hdr_t      h;
    size_t               k;

    for (k = 0U; k < ARRAY_SIZE(budgets); k++)
    {
        before(NULL);
        (void)start(7U);
        zassert_equal(append(0U, (2U * SPB) + 1U), LOG_OK, "2 blocks");

        flash_fake_power_loss_after(&g_fake, budgets[k]);
        zassert_equal(append((2U * SPB) + 1U, SPB), LOG_ERR_FLASH,
                      "write of block 2 fails");

        reboot();
        zassert_not_equal(check_block(2U, &h), LOG_OK, "cut block invalid");
        s = log_store_session_find(&g_store, 7U);
        zassert_equal(s->block_count, 2U, "two good blocks");
        zassert_equal(s->sample_count, 2U * SPB, "samples");

        /* The cut block is erased again before reuse (after() checks). */
        (void)start(8U);
        zassert_equal(append(0U, SPB + 1U), LOG_OK, "reuse");
        zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");
        zassert_equal(check_block(2U, &h), LOG_OK, "rewritten");
        zassert_equal(h.session_id, 8U, "new owner");
        zassert_equal(g_fake.violations, 0U, "no write over data");
    }
}

ZTEST(log, test_index_lost_rebuilt_by_header_scan)
{
    const log_session_t *s;

    (void)start(7U);
    zassert_equal(append(0U, (2U * SPB) + 5U), LOG_OK, "s7");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");
    (void)start(9U);
    zassert_equal(append(0U, 100U), LOG_OK, "s9");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");

    /* Both index sectors wiped. */
    (void)memset(g_mem, 0xFF, LOG_INDEX_SECTORS * LOG_BLOCK_SIZE);
    reboot();

    zassert_equal(log_store_session_count(&g_store), 2U, "two sessions");
    s = log_store_session_at(&g_store, 0U);
    zassert_equal(s->session_id, 7U, "first");
    zassert_equal(s->first_block, 0U, "at 0");
    zassert_equal(s->block_count, 3U, "blocks");
    zassert_equal(s->sample_count, (2U * SPB) + 5U, "samples");
    zassert_equal(s->rate_hz, TEST_RATE_HZ, "rate from header");
    zassert_equal(s->node_id, 3U, "node from header");
    zassert_equal(s->end_flags, LOG_END_RECOVERED, "recovered");
    s = log_store_session_at(&g_store, 1U);
    zassert_equal(s->session_id, 9U, "second");
    zassert_equal(s->first_block, 3U, "at 3");
    zassert_equal(s->sample_count, 100U, "samples");
    zassert_equal(g_store.wp, 4U, "wp");

    reboot();  /* the rebuilt index is persisted */
    zassert_equal(log_store_session_count(&g_store), 2U, "kept");
    zassert_equal(start(0U), 10U, "next id");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");
}

ZTEST(log, test_corrupted_block_detected)
{
    const log_session_t *s;
    log_block_hdr_t      h;

    (void)start(5U);
    zassert_equal(append(0U, 3U * SPB), LOG_OK, "append");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");

    /* Flip one sample bit in block 1 (e.g. a bad flash cell). */
    g_mem[((LOG_FIRST_LOG_BLOCK + 1U) * LOG_BLOCK_SIZE) + 1000U] ^= 0x10U;
    zassert_equal(check_block(0U, &h), LOG_OK, "block 0 fine");
    zassert_equal(check_block(1U, &h), LOG_ERR_CRC, "block 1 CRC");
    zassert_equal(check_block(2U, &h), LOG_OK, "block 2 fine");

    /* With the index lost, the scan stops at the bad block. */
    (void)memset(g_mem, 0xFF, LOG_INDEX_SECTORS * LOG_BLOCK_SIZE);
    reboot();
    s = log_store_session_find(&g_store, 5U);
    zassert_not_null(s, "found");
    zassert_equal(s->block_count, 1U, "up to the bad block");
}

ZTEST(log, test_open_session_recovery_stops_at_bad_block)
{
    const log_session_t *s;

    (void)start(5U);
    zassert_equal(append(0U, (3U * SPB) + 1U), LOG_OK, "3 blocks");
    g_mem[((LOG_FIRST_LOG_BLOCK + 2U) * LOG_BLOCK_SIZE) + 100U] ^= 0x01U;

    reboot();
    s = log_store_session_find(&g_store, 5U);
    zassert_equal(s->block_count, 2U, "stops at the CRC failure");
}

/* ---- Erase ------------------------------------------------------------- */

ZTEST(log, test_erase_newest_session_reuses_space)
{
    (void)start(1U);
    zassert_equal(append(0U, 2U * SPB), LOG_OK, "A");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");
    (void)start(2U);
    zassert_equal(append(0U, 2U * SPB), LOG_OK, "B");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");
    zassert_equal(g_store.wp, 4U, "wp");

    zassert_equal(log_store_erase_session(&g_store, 2U), LOG_OK, "erase B");
    zassert_equal(g_store.wp, 2U, "wp moves back");
    zassert_equal(log_store_erase_session(&g_store, 2U), LOG_ERR_NOT_FOUND,
                  "already gone");

    (void)start(3U);
    zassert_equal(append(0U, 3U * SPB), LOG_OK, "C over B");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");
    zassert_equal(log_store_session_find(&g_store, 3U)->first_block, 2U,
                  "reuses B's blocks");

    zassert_equal(log_store_erase_session(&g_store, 1U), LOG_OK, "erase A");
    zassert_equal(g_store.wp, 5U, "older erase frees nothing");

    reboot();
    zassert_equal(log_store_session_count(&g_store), 1U, "only C");
    zassert_equal(log_store_session_at(&g_store, 0U)->session_id, 3U, "C");
}

ZTEST(log, test_erase_all)
{
    (void)start(1U);
    zassert_equal(append(0U, 2U * SPB), LOG_OK, "A");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");
    (void)start(2U);
    zassert_equal(log_store_erase_all(&g_store), LOG_ERR_STATE,
                  "refused while recording");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");

    zassert_equal(log_store_erase_all(&g_store), LOG_OK, "erase all");
    zassert_equal(log_store_session_count(&g_store), 0U, "empty");
    zassert_equal(g_store.wp, 0U, "wp");

    reboot();
    zassert_equal(log_store_session_count(&g_store), 0U, "still empty");

    zassert_equal(start(0U), 3U, "RD-3: IDs never restart");
    zassert_equal(append(0U, 10U), LOG_OK, "append");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");

    /* Stale blocks of the old sessions must not come back in a scan. */
    (void)memset(g_mem, 0xFF, LOG_INDEX_SECTORS * LOG_BLOCK_SIZE);
    reboot();
    zassert_equal(log_store_session_count(&g_store), 1U, "only the new one");
}

/* ---- Limits ------------------------------------------------------------ */

ZTEST(log, test_duplicate_id_and_state)
{
    (void)start(5U);
    zassert_equal(log_store_append(&g_store, NULL, 0U, 0, false), LOG_OK,
                  "empty append");
    {
        log_start_t s = { .session_id = 6U, .rate_hz = 3200U,
                          .lsb_per_g = 1024U };
        uint32_t    id;

        zassert_equal(log_store_start(&g_store, &s, &id), LOG_ERR_STATE,
                      "already recording");
        zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");
        s.session_id = 5U;
        zassert_equal(log_store_start(&g_store, &s, &id), LOG_ERR_EXISTS,
                      "duplicate id");
    }
    zassert_equal(log_store_stop(&g_store, 0U), LOG_ERR_STATE, "not rec");
}

ZTEST(log, test_index_full_then_compaction)
{
    uint32_t     i;
    uint32_t     gen;
    log_start_t  s = { .rate_hz = 3200U, .lsb_per_g = 1024U };
    uint32_t     id;

    for (i = 1U; i <= LOG_INDEX_SLOTS; i++)
    {
        zassert_equal(start(i), i, "start %u", i);
        zassert_equal(append(0U, 1U), LOG_OK, "append");
        zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");
    }
    zassert_equal(log_store_start(&g_store, &s, &id), LOG_ERR_INDEX_FULL,
                  "63 live sessions");

    for (i = 1U; i <= 10U; i++)
    {
        zassert_equal(log_store_erase_session(&g_store, i), LOG_OK, "del");
    }
    gen = g_store.index.generation;
    zassert_equal(start(0U), 64U, "start after compaction");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");
    zassert_equal(g_store.index.generation, gen + 1U, "compacted");

    reboot();
    zassert_equal(log_store_session_count(&g_store), 54U, "53 + 1");
    zassert_equal(log_store_session_at(&g_store, 0U)->session_id, 11U,
                  "oldest kept");
    zassert_equal(log_store_session_at(&g_store, 53U)->session_id, 64U,
                  "newest");
}

ZTEST(log, test_log_full)
{
    const log_session_t *s;
    uint32_t             id;
    log_start_t          st = { .rate_hz = 3200U, .lsb_per_g = 1024U };

    (void)start(1U);
    zassert_equal(append(0U, (TEST_LOG_BLOCKS + 1U) * SPB + 1U),
                  LOG_ERR_FULL, "log full");
    zassert_true(g_store.full, "flag");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");

    s = log_store_session_find(&g_store, 1U);
    zassert_equal(s->block_count, TEST_LOG_BLOCKS, "every block used");
    zassert_true((s->end_flags & LOG_END_FULL) != 0U, "full flag");
    zassert_equal(log_store_free_blocks(&g_store), 0U, "no space");
    zassert_equal(log_store_start(&g_store, &st, &id), LOG_ERR_FULL,
                  "cannot start");
}

/* ---- Erase ahead (RD-2) ------------------------------------------------ */

/* Fill the log area with a non-blank pattern, as old sessions would. */
static void dirty_log_area(void)
{
    (void)memset(&g_mem[LOG_FIRST_LOG_BLOCK * LOG_BLOCK_SIZE], 0x00,
                 TEST_LOG_BLOCKS * LOG_BLOCK_SIZE);
}

ZTEST(log, test_prepare_skips_blank_blocks)
{
    uint32_t calls = g_fake.erase_calls;

    zassert_equal(log_store_prepare(&g_store, 40U), LOG_OK, "prepare");
    zassert_equal(g_fake.erase_calls, calls, "fresh flash: no erase");
    /* 40 rounds up to the end of the 64 KB group: log block 43. */
    zassert_equal(g_store.stats.skipped, 44U, "44 blank blocks skipped");

    /* After a reboot the blank blocks are checked again, not erased. */
    reboot();
    calls = g_fake.erase_calls;
    zassert_equal(log_store_prepare(&g_store, 40U), LOG_OK, "prepare");
    zassert_equal(g_fake.erase_calls, calls, "still no erase");
}

ZTEST(log, test_prepare_uses_64k_erases)
{
    uint32_t i;
    uint32_t calls;

    dirty_log_area();
    reboot();
    calls = g_fake.erase_calls;
    zassert_equal(log_store_prepare(&g_store, TEST_LOG_BLOCKS), LOG_OK,
                  "prepare all");

    /* Log block b is partition block 4 + b: the first 64 KB boundary is
     * log block 12, then 7 groups of 16 up to block 123. */
    zassert_equal(g_store.stats.erased_4k, 12U, "12 single sectors");
    zassert_equal(g_store.stats.erased_64k, 7U, "7 block erases");
    zassert_equal(g_fake.erase_64k, 7U, "fake saw 7 block erases");
    zassert_equal(g_fake.erase_calls - calls, 19U, "19 erase calls");
    for (i = LOG_FIRST_LOG_BLOCK * LOG_BLOCK_SIZE; i < TEST_SIZE; i++)
    {
        zassert_equal(g_mem[i], 0xFFU, "byte %u not erased", i);
    }

    /* Everything is ready: a recording erases nothing. */
    calls = g_fake.erase_calls;
    (void)start(1U);
    zassert_equal(append(0U, 5U * SPB), LOG_OK, "append");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");
    zassert_equal(g_fake.erase_calls, calls, "no erase while recording");
}

/* The recorder erases ahead a few blocks per step: the steps must still
 * line up on 64 KB groups (found on the DK: steps of 16 from block 1 never
 * did, so everything was erased 4 KB at a time). */
ZTEST(log, test_prepare_in_steps_uses_64k_erases)
{
    uint32_t ahead;
    uint32_t steps = 0U;

    dirty_log_area();
    reboot();
    zassert_equal(log_store_erase_all(&g_store), LOG_OK, "erase all");
    zassert_equal(g_store.erased_end, 1U, "erase all clears block 0 only");
    g_store.stats.erased_4k  = 0U;
    g_store.stats.erased_64k = 0U;

    do
    {
        ahead = g_store.erased_end - g_store.wp;
        zassert_equal(log_store_prepare(&g_store, ahead + 16U), LOG_OK,
                      "prepare step");
        steps++;
    } while ((g_store.erased_end < TEST_LOG_BLOCKS) && (steps < 100U));

    /* Blocks 1..11 one by one, then 7 groups of 16 (blocks 12..123). */
    zassert_equal(g_store.stats.erased_4k, 11U, "11 single sectors");
    zassert_equal(g_store.stats.erased_64k, 7U, "7 block erases");
}

ZTEST(log, test_write_path_erases_4k_only)
{
    dirty_log_area();
    reboot();
    (void)start(1U);
    zassert_equal(append(0U, 20U * SPB), LOG_OK, "append 20 blocks");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");
    zassert_equal(g_fake.erase_64k, 0U, "never a 64 KB erase");
    zassert_equal(g_store.stats.erased_4k, 21U, "20 blocks + 1 ahead");
}

/* ---- Session IDs (RD-3) ------------------------------------------------ */

ZTEST(log, test_session_ids_never_reused)
{
    log_block_hdr_t hdr;

    zassert_equal(start(0U), 1U, "first");
    zassert_equal(append(0U, 4U * SPB), LOG_OK, "A, 4 blocks");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");
    zassert_equal(start(0U), 2U, "second");
    zassert_equal(append(0U, 2U * SPB), LOG_OK, "B");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");

    /* The counter survives Erase all and a reboot. */
    zassert_equal(log_store_erase_all(&g_store), LOG_OK, "erase all");
    reboot();
    zassert_equal(log_index_next_id(&g_store.index), 3U, "counter kept");
    zassert_equal(start(0U), 3U, "third, not 1");
    zassert_equal(append(0U, 10U), LOG_OK, "C, one short block");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");

    /* Stale blocks of A (session 1) are still there beyond C: none of
     * them can be taken for session 3. */
    zassert_equal(check_block(2U, &hdr), LOG_OK, "stale A block 2");
    zassert_equal(hdr.session_id, 1U, "belongs to A");

    /* Index lost: the header scan finds C only. */
    (void)memset(g_mem, 0xFF, LOG_INDEX_SECTORS * LOG_BLOCK_SIZE);
    reboot();
    zassert_equal(log_store_session_count(&g_store), 1U, "only C");
    zassert_equal(log_store_session_at(&g_store, 0U)->session_id, 3U, "C");
    zassert_equal(log_store_session_at(&g_store, 0U)->block_count, 1U,
                  "C has one block");
    zassert_equal(start(0U), 4U, "next after rebuild");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");

    /* An explicit ID (Start all) moves the counter on. */
    {
        log_start_t s = { .session_id = 1000U, .rate_hz = 3200U,
                          .lsb_per_g = 1024U };
        uint32_t    id;

        zassert_equal(log_store_start(&g_store, &s, &id), LOG_OK, "1000");
        zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");
    }
    zassert_equal(log_store_erase_all(&g_store), LOG_OK, "erase all");
    zassert_equal(start(0U), 1001U, "after 1000");
    zassert_equal(log_store_stop(&g_store, 0U), LOG_OK, "stop");
}
