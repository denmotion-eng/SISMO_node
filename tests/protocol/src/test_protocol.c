/**
 * @file    test_protocol.c
 * @brief   Protocol tests: framing, CRC-16, COBS, command handlers on top
 *          of the block log (in-memory NOR fake).
 */

#include <errno.h>
#include <string.h>

#include <zephyr/ztest.h>

#include "flash_fake.h"
#include "log_store.h"
#include "proto_cmd.h"
#include "proto_frame.h"
#include "sismo_le.h"

#define TEST_BLOCKS   (64U)
#define TEST_SIZE     (TEST_BLOCKS * LOG_BLOCK_SIZE)
#define USB_MAX       (PROTO_MAX_FRAME_LEN)
#define BLE_MAX       (244U)   /* ATT MTU 247 - 3 */

static uint8_t      g_mem[TEST_SIZE];
static flash_fake_t g_fake;
static log_flash_t  g_flash;
static log_store_t  g_store;
static proto_ctx_t  g_ctx;

static uint32_t g_now_ms;
static uint32_t g_rand;
static int32_t  g_sampling_rc;
static uint32_t g_sampling_starts;
static uint32_t g_sampling_stops;
static uint32_t g_beacons;

static uint8_t       g_req[USB_MAX];
static uint8_t       g_rsp[USB_MAX];
static size_t        g_rsp_len;
static proto_frame_t g_r;     /* last parsed response */
static uint8_t       g_seq;

/* ---- Fake hooks -------------------------------------------------------- */

static uint32_t fake_uptime(void *ctx)  { ARG_UNUSED(ctx); return g_now_ms; }
static uint32_t fake_random(void *ctx)  { ARG_UNUSED(ctx); return g_rand; }

static int32_t fake_sampling_start(void *ctx, uint16_t rate, uint8_t range)
{
    ARG_UNUSED(ctx); ARG_UNUSED(rate); ARG_UNUSED(range);
    g_sampling_starts++;
    return g_sampling_rc;
}

static void fake_sampling_stop(void *ctx)
{
    ARG_UNUSED(ctx);
    g_sampling_stops++;
}

static uint8_t  g_sync_state;      /* GET_TIME sync_state the hook gives */
static uint32_t g_sessions;        /* clock_session(true) calls          */
static uint32_t g_session_ends;    /* clock_session(false) calls         */
static bool     g_session_synced;  /* synced of the last start           */
static bool     g_clock_recording;

static int32_t fake_get_time(void *ctx, proto_time_t *t)
{
    ARG_UNUSED(ctx);
    t->now_us             = 0;
    t->sync_state         = g_sync_state;
    t->last_correction_us = -3;
    t->ms_since_sync      = 400U;
    t->rate_ppb           = 32700;
    t->slew_ppb           = -12;
    return 0;
}

static void fake_clock_session(void *ctx, bool recording, bool synced)
{
    ARG_UNUSED(ctx);
    g_clock_recording = recording;
    if (recording)
    {
        g_sessions++;
        g_session_synced = synced;
    }
    else
    {
        g_session_ends++;
    }
}

static int64_t g_now_us;      /* node synced clock the hook gives */
static int64_t g_start_at;    /* last set_start_at                 */

static int64_t fake_now_us(void *ctx, bool *synced)
{
    ARG_UNUSED(ctx);
    *synced = (g_sync_state == PROTO_SYNC_LOCKED);
    return g_now_us;
}

static void fake_set_start_at(void *ctx, int64_t start_at_us)
{
    ARG_UNUSED(ctx);
    g_start_at = start_at_us;
}

static proto_beacon_t g_beacon;   /* last beacon the hook got */

static void fake_beacon(void *ctx, const proto_beacon_t *b)
{
    ARG_UNUSED(ctx);
    g_beacon = *b;
    g_beacons++;
}

/* Security hooks (step 10a): a bond table the tests fill. */
static proto_bonds_t g_bonds;
static uint16_t      g_window_asked;   /* last pair_open window_s        */
static uint32_t      g_pair_opens;
static uint8_t       g_unpaired[PROTO_BT_ADDR_LEN];
static uint32_t      g_unpairs;

static int32_t fake_pair_open(void *ctx, uint16_t window_s, uint16_t *left)
{
    ARG_UNUSED(ctx);
    g_window_asked = window_s;
    g_pair_opens++;
    g_bonds.window_s_left = window_s;
    *left = window_s;
    return 0;
}

static int32_t fake_bond_list(void *ctx, proto_bonds_t *bonds)
{
    ARG_UNUSED(ctx);
    *bonds = g_bonds;
    return 0;
}

static int32_t fake_unpair(void *ctx, const uint8_t *addr, uint8_t *left)
{
    uint8_t i;

    ARG_UNUSED(ctx);
    g_unpairs++;
    (void)memcpy(g_unpaired, addr, PROTO_BT_ADDR_LEN);
    if (addr[6] == PROTO_UNPAIR_ALL)
    {
        g_bonds.count = 0U;
        *left = 0U;
        return 0;
    }
    for (i = 0U; i < g_bonds.count; i++)
    {
        if (memcmp(g_bonds.addr[i], addr, PROTO_BT_ADDR_LEN) == 0)
        {
            g_bonds.count--;
            (void)memmove(g_bonds.addr[i], g_bonds.addr[i + 1U],
                          (size_t)(g_bonds.count - i) * PROTO_BT_ADDR_LEN);
            *left = g_bonds.count;
            return 0;
        }
    }
    return -ENOENT;
}

/* DFU (step 10b): the SMP reply is the request with bit 0 of its first
 * byte set (an SMP read becomes a read response). */
static uint32_t g_dfu_enters;
static uint32_t g_dfu_calls;
static int32_t  g_dfu_rc;
static size_t   g_dfu_cap;

static void fake_enter_dfu(void *ctx)
{
    ARG_UNUSED(ctx);
    g_dfu_enters++;
}

static int32_t fake_dfu_smp(void *ctx, const uint8_t *req, size_t len,
                            uint8_t *rsp, size_t cap, size_t *rsp_len)
{
    ARG_UNUSED(ctx);
    g_dfu_calls++;
    g_dfu_cap = cap;
    if (g_dfu_rc != 0)
    {
        return g_dfu_rc;
    }
    if (len > cap)
    {
        return -E2BIG;
    }
    (void)memcpy(rsp, req, len);
    rsp[0] |= 0x01U;
    *rsp_len = len;
    return 0;
}
/* ---- Helpers ----------------------------------------------------------- */

/* Send one request; true if the node answered (response in g_r). */
static bool xfer_raw(uint8_t transport, size_t max, uint8_t id, uint8_t seq,
                     const uint8_t *payload, uint16_t len)
{
    size_t n;
    bool   answered;

    zassert_equal(proto_frame_build_request(g_req, sizeof(g_req), id, seq,
                                            payload, len, &n),
                  PROTO_FRAME_OK, "build");
    answered = proto_handle(&g_ctx, transport, max, g_req, n, g_rsp,
                            sizeof(g_rsp), &g_rsp_len);
    if (answered)
    {
        zassert_equal(proto_frame_parse_response(g_rsp, g_rsp_len, &g_r),
                      PROTO_FRAME_OK, "response parses");
        zassert_equal(g_r.id, id, "id echoed");
        zassert_equal(g_r.seq, seq, "seq echoed");
    }
    return answered;
}

/* Send with a fresh seq over USB; returns the status. */
static uint8_t cmd(uint8_t id, const uint8_t *payload, uint16_t len)
{
    g_seq++;
    zassert_true(xfer_raw(PROTO_TRANSPORT_USB, USB_MAX, id, g_seq, payload,
                          len), "answered");
    return g_r.status;
}

static uint8_t cmd0(uint8_t id)
{
    return cmd(id, NULL, 0U);
}

static uint8_t rec_start(uint32_t id, uint32_t duration_s)
{
    uint8_t p[20] = { 0 };

    le_put_u32(&p[0], id);
    le_put_u32(&p[4], duration_s);
    (void)memcpy(&p[8], "test", 4U);
    return cmd(PROTO_CMD_REC_START, p, sizeof(p));
}

static void record_samples(uint32_t n)
{
    log_sample_t s = { 1, 2, 3 };
    uint32_t     i;

    for (i = 0U; i < n; i++)
    {
        zassert_equal(log_store_append(&g_store, &s, 1U, (int64_t)i, false),
                      LOG_OK, "append");
    }
}

static void before(void *fixture)
{
    static const proto_version_t ver = { 0U, 1U, 0U, "dev", "abc1234" };
    proto_ops_t                  ops;
    proto_config_t               cfg;

    ARG_UNUSED(fixture);
    flash_fake_init(&g_fake, g_mem, TEST_SIZE, &g_flash);
    zassert_equal(log_store_init(&g_store, &g_flash), LOG_OK, "store");

    (void)memset(&ops, 0, sizeof(ops));
    ops.uptime_ms      = fake_uptime;
    ops.random32       = fake_random;
    ops.sampling_start = fake_sampling_start;
    ops.sampling_stop  = fake_sampling_stop;
    ops.sync_beacon    = fake_beacon;
    ops.get_time       = fake_get_time;
    ops.clock_session  = fake_clock_session;
    ops.now_us         = fake_now_us;
    ops.set_start_at   = fake_set_start_at;
    ops.pair_open      = fake_pair_open;
    ops.bond_list      = fake_bond_list;
    ops.unpair         = fake_unpair;
    proto_config_default(&cfg);
    zassert_equal(proto_init(&g_ctx, &g_store, &ops, &cfg, &ver), 0, "init");

    g_now_ms = 1000U;
    g_rand = 0xA5C3F00DUL;
    g_sampling_rc = 0;
    g_sampling_starts = 0U;
    g_sampling_stops = 0U;
    g_beacons = 0U;
    g_seq = 0U;
    g_sync_state = PROTO_SYNC_LOCKED;  /* most tests: a synced node */
    g_sessions = 0U;
    g_session_ends = 0U;
    g_session_synced = false;
    g_clock_recording = false;
    g_now_us = 0;
    g_start_at = -1;
    (void)memset(&g_bonds, 0, sizeof(g_bonds));
    g_window_asked = 0U;
    g_pair_opens = 0U;
    g_unpairs = 0U;
    g_dfu_enters = 0U;
    g_dfu_calls = 0U;
    g_dfu_rc = 0;
    g_dfu_cap = 0U;
}

ZTEST_SUITE(protocol, NULL, NULL, before, NULL, NULL);

/* ---- Framing ----------------------------------------------------------- */

ZTEST(protocol, test_crc16_vector)
{
    const uint8_t v[] = "123456789";

    zassert_equal(proto_crc16(v, 9U), 0x29B1U, "CRC-16/CCITT-FALSE");
}

ZTEST(protocol, test_frame_roundtrip_and_errors)
{
    const uint8_t pl[3] = { 0xAAU, 0x00U, 0x55U };
    proto_frame_t f;
    size_t        n;

    zassert_equal(proto_frame_build_request(g_req, sizeof(g_req), 0x23U, 7U,
                                            NULL, 0U, &n), PROTO_FRAME_OK,
                  "build");
    zassert_equal(n, 6U, "empty request is 6 bytes");
    zassert_equal(g_req[0], 6U, "len lo");
    zassert_equal(g_req[1], 0U, "len hi");

    zassert_equal(proto_frame_build_request(g_req, sizeof(g_req), 0x41U, 9U,
                                            pl, 3U, &n), PROTO_FRAME_OK, "");
    zassert_equal(proto_frame_parse_request(g_req, n, &f), PROTO_FRAME_OK, "");
    zassert_equal(f.id, 0x41U, "id");
    zassert_equal(f.seq, 9U, "seq");
    zassert_equal(f.payload_len, 3U, "len");
    zassert_mem_equal(f.payload, pl, 3U, "payload");

    g_req[5] ^= 0x01U;
    zassert_equal(proto_frame_parse_request(g_req, n, &f),
                  PROTO_FRAME_ERR_CRC, "bit flip");
    g_req[5] ^= 0x01U;
    zassert_equal(proto_frame_parse_request(g_req, n - 1U, &f),
                  PROTO_FRAME_ERR_LEN, "truncated");
    zassert_equal(proto_frame_parse_request(g_req, 3U, &f),
                  PROTO_FRAME_ERR_LEN, "too short");
}

ZTEST(protocol, test_cobs_vectors)
{
    static const uint8_t in2[] = { 0x11U, 0x22U, 0x00U, 0x33U };
    static const uint8_t ex2[] = { 0x03U, 0x11U, 0x22U, 0x02U, 0x33U };
    static const uint8_t in3[] = { 0x00U };
    static const uint8_t ex3[] = { 0x01U, 0x01U };
    uint8_t              in[300];
    uint8_t              enc[310];
    uint8_t              dec[310];
    size_t               n;
    size_t               m;
    size_t               i;

    zassert_equal(proto_cobs_encode(NULL, 0U, enc, sizeof(enc), &n),
                  PROTO_FRAME_OK, "");
    zassert_equal(n, 1U, "empty");
    zassert_equal(enc[0], 0x01U, "empty code");

    zassert_equal(proto_cobs_encode(in2, sizeof(in2), enc, sizeof(enc), &n),
                  PROTO_FRAME_OK, "");
    zassert_equal(n, sizeof(ex2), "len");
    zassert_mem_equal(enc, ex2, sizeof(ex2), "wikipedia vector");

    zassert_equal(proto_cobs_encode(in3, 1U, enc, sizeof(enc), &n),
                  PROTO_FRAME_OK, "");
    zassert_equal(n, 2U, "single zero");
    zassert_mem_equal(enc, ex3, 2U, "");

    /* 254 and 255 non-zero bytes: the 0xFF block boundary. */
    for (i = 0U; i < 255U; i++)
    {
        in[i] = (uint8_t)(i + 1U);
    }
    zassert_equal(proto_cobs_encode(in, 254U, enc, sizeof(enc), &n),
                  PROTO_FRAME_OK, "");
    zassert_equal(n, 255U, "254 bytes -> FF + 254");
    zassert_equal(enc[0], 0xFFU, "");
    zassert_equal(proto_cobs_encode(in, 255U, enc, sizeof(enc), &n),
                  PROTO_FRAME_OK, "");
    zassert_equal(n, 257U, "255 bytes -> FF + 254 + 02 + 1");
    zassert_equal(enc[255], 0x02U, "");

    /* Roundtrip with zeros everywhere, no 0x00 in the encoding. */
    for (m = 0U; m <= 300U; m += 7U)
    {
        for (i = 0U; i < m; i++)
        {
            in[i] = ((i % 5U) == 0U) ? 0U : (uint8_t)(i * 37U);
        }
        zassert_equal(proto_cobs_encode(in, m, enc, sizeof(enc), &n),
                      PROTO_FRAME_OK, "enc %u", m);
        zassert_is_null(memchr(enc, 0, n), "no zero in COBS output");
        zassert_equal(proto_cobs_decode(enc, n, dec, sizeof(dec), &i),
                      PROTO_FRAME_OK, "dec %u", m);
        zassert_equal(i, m, "length %u", m);
        zassert_mem_equal(dec, in, m, "data %u", m);
    }

    zassert_equal(proto_cobs_encode(in, 255U, enc, 100U, &n),
                  PROTO_FRAME_ERR_PARAM, "output too small");
    enc[0] = 0x05U;
    zassert_equal(proto_cobs_decode(enc, 3U, dec, sizeof(dec), &n),
                  PROTO_FRAME_ERR_COBS, "code past the end");
}

ZTEST(protocol, test_cobs_stream_resync)
{
    uint8_t         rxbuf[64];
    uint8_t         enc[32];
    uint8_t         dec[32];
    proto_cobs_rx_t rx;
    size_t          n;
    size_t          flen = 0U;
    size_t          i;
    uint32_t        frames = 0U;
    proto_frame_t   f;
    static const uint8_t garbage[] = { 0x13U, 0x37U, 0xFFU };

    proto_cobs_rx_init(&rx, rxbuf, sizeof(rxbuf));
    zassert_equal(proto_frame_build_request(g_req, sizeof(g_req), 0x10U, 1U,
                                            NULL, 0U, &n), PROTO_FRAME_OK, "");
    zassert_equal(proto_cobs_encode(g_req, n, enc, sizeof(enc), &n),
                  PROTO_FRAME_OK, "");

    /* Line noise, a delimiter, then a good frame. */
    for (i = 0U; i < sizeof(garbage); i++)
    {
        zassert_false(proto_cobs_rx_feed(&rx, garbage[i], &flen), "");
    }
    (void)proto_cobs_rx_feed(&rx, 0x00U, &flen);  /* noise "frame" */
    for (i = 0U; i < n; i++)
    {
        zassert_false(proto_cobs_rx_feed(&rx, enc[i], &flen), "");
    }
    if (proto_cobs_rx_feed(&rx, 0x00U, &flen))
    {
        zassert_equal(proto_cobs_decode(rxbuf, flen, dec, sizeof(dec), &n),
                      PROTO_FRAME_OK, "");
        zassert_equal(proto_frame_parse_request(dec, n, &f), PROTO_FRAME_OK,
                      "good frame after noise");
        frames++;
    }
    zassert_equal(frames, 1U, "one frame");

    /* An oversized frame is dropped at its delimiter. */
    for (i = 0U; i < 100U; i++)
    {
        (void)proto_cobs_rx_feed(&rx, 0x01U, &flen);
    }
    zassert_false(proto_cobs_rx_feed(&rx, 0x00U, &flen), "overflow dropped");
}

/* ---- Dispatcher -------------------------------------------------------- */

ZTEST(protocol, test_bad_frames_get_no_answer)
{
    size_t n;

    zassert_equal(proto_frame_build_request(g_req, sizeof(g_req),
                                            PROTO_CMD_REC_STATUS, 1U, NULL,
                                            0U, &n), PROTO_FRAME_OK, "");
    g_req[n - 1U] ^= 0xFFU;
    zassert_false(proto_handle(&g_ctx, PROTO_TRANSPORT_USB, USB_MAX, g_req,
                               n, g_rsp, sizeof(g_rsp), &g_rsp_len),
                  "bad CRC dropped");
    zassert_false(proto_handle(&g_ctx, PROTO_TRANSPORT_USB, USB_MAX, g_req,
                               2U, g_rsp, sizeof(g_rsp), &g_rsp_len),
                  "runt dropped");
}

ZTEST(protocol, test_unknown_unsupported_and_lengths)
{
    uint8_t x = 0U;

    zassert_equal(cmd0(0x7FU), PROTO_ST_UNKNOWN_CMD, "unknown");
    zassert_equal(cmd0(PROTO_CMD_GET_BATTERY), PROTO_ST_UNSUPPORTED,
                  "no gauge yet");
    zassert_equal(g_r.payload_len, 0U, "no payload on error");
    zassert_equal(cmd0(PROTO_CMD_GET_ENVIRONMENT), PROTO_ST_UNSUPPORTED,
                  "no hook");
    zassert_equal(cmd(PROTO_CMD_REC_STATUS, &x, 1U), PROTO_ST_BAD_LENGTH,
                  "payload on an empty command");
    zassert_equal(cmd0(PROTO_CMD_SET_RATE), PROTO_ST_BAD_LENGTH, "missing");
}

ZTEST(protocol, test_get_version)
{
    zassert_equal(cmd0(PROTO_CMD_GET_VERSION), PROTO_ST_OK, "");
    zassert_equal(g_r.payload_len, 22U, "len");
    zassert_equal(g_r.payload[1], 1U, "minor");
    zassert_equal(g_r.payload[3], PROTO_VERSION, "protocol version");
    zassert_mem_equal(&g_r.payload[4], "dev", 3U, "extra");
    zassert_equal(le_get_u16(&g_r.payload[20]), USB_MAX, "max frame");
}

ZTEST(protocol, test_sync_beacon_not_answered)
{
    uint8_t p[PROTO_BEACON_LEN] = { 0 };

    le_put_i64(&p[0], 1798570762227387LL);
    le_put_u32(&p[8], 0x11223344UL);
    le_put_u16(&p[12], 0xABCDU);
    p[14] = 7U;
    p[15] = PROTO_BEACON_SOURCE_GPS;
    le_put_u32(&p[16], 0xA44F79F5UL);
    g_seq++;
    zassert_false(xfer_raw(PROTO_TRANSPORT_BLE, BLE_MAX,
                           PROTO_CMD_SYNC_BEACON, g_seq, p, sizeof(p)),
                  "no response");
    zassert_equal(g_beacons, 1U, "hook called");
    zassert_equal(g_beacon.central_us, 1798570762227387LL, "time");
    zassert_equal(g_beacon.seq, 0x11223344UL, "seq");
    zassert_equal(g_beacon.event_counter, 0xABCDU, "event");
    zassert_equal(g_beacon.epoch, 7U, "epoch");
    zassert_equal(g_beacon.flags, PROTO_BEACON_SOURCE_GPS, "flags");
    zassert_equal(g_beacon.boot_id, 0xA44F79F5UL, "boot_id");
}

/* The 12-byte form of protocol 1 (and any other length) is ignored. */
ZTEST(protocol, test_sync_beacon_old_form_ignored)
{
    uint8_t p[PROTO_BEACON_LEN + 1U] = { 0 };

    g_seq++;
    zassert_false(xfer_raw(PROTO_TRANSPORT_BLE, BLE_MAX,
                           PROTO_CMD_SYNC_BEACON, g_seq, p, 12U), "");
    g_seq++;
    zassert_false(xfer_raw(PROTO_TRANSPORT_BLE, BLE_MAX,
                           PROTO_CMD_SYNC_BEACON, g_seq, p, sizeof(p)), "");
    zassert_equal(g_beacons, 0U, "hook not called");
}

/* ---- Recording --------------------------------------------------------- */

ZTEST(protocol, test_start_status_stop)
{
    zassert_equal(cmd0(PROTO_CMD_REC_STATUS), PROTO_ST_OK, "");
    zassert_equal(g_r.payload_len, 25U, "status length");
    zassert_equal(g_r.payload[0], 0U, "idle");

    zassert_equal(rec_start(1700000000UL, 0U), PROTO_ST_OK, "start");
    zassert_equal(le_get_u32(&g_r.payload[0]), 1700000000UL, "id");
    zassert_equal(le_get_u32(&g_r.payload[4]), 0U, "first block");
    zassert_equal(g_sampling_starts, 1U, "sampling started");

    zassert_equal(rec_start(5U, 0U), PROTO_ST_RECORDING, "second start");

    record_samples(LOG_SAMPLES_PER_BLOCK + 10U);
    zassert_equal(cmd0(PROTO_CMD_REC_STATUS), PROTO_ST_OK, "");
    zassert_equal(g_r.payload[0], 1U, "recording");
    zassert_equal(le_get_u32(&g_r.payload[1]), 1700000000UL, "session");
    zassert_equal(le_get_u32(&g_r.payload[5]), 1U, "blocks written");
    zassert_equal(le_get_u16(&g_r.payload[21]), 3200U, "rate");

    zassert_equal(cmd0(PROTO_CMD_REC_STOP), PROTO_ST_OK, "stop");
    zassert_equal(le_get_u32(&g_r.payload[4]), 2U, "blocks");
    zassert_equal(le_get_u32(&g_r.payload[8]), LOG_SAMPLES_PER_BLOCK + 10U,
                  "samples");
    zassert_equal(g_sampling_stops, 1U, "sampling stopped");
    zassert_equal(cmd0(PROTO_CMD_REC_STOP), PROTO_ST_NOT_RECORDING, "");

    zassert_equal(rec_start(1700000000UL, 0U), PROTO_ST_EXISTS, "dup id");
}

ZTEST(protocol, test_retry_is_not_executed_twice)
{
    uint8_t p[20] = { 0 };

    g_seq = 40U;
    zassert_true(xfer_raw(PROTO_TRANSPORT_USB, USB_MAX, PROTO_CMD_REC_START,
                          41U, p, sizeof(p)), "");
    zassert_equal(g_r.status, PROTO_ST_OK, "first try");
    zassert_equal(log_store_session_count(&g_store), 1U, "one session");

    /* The response was lost; the host sends the same frame again. */
    g_now_ms += 1000U;
    zassert_true(xfer_raw(PROTO_TRANSPORT_USB, USB_MAX, PROTO_CMD_REC_START,
                          41U, p, sizeof(p)), "");
    zassert_equal(g_r.status, PROTO_ST_OK, "same answer, not RECORDING");
    zassert_equal(log_store_session_count(&g_store), 1U, "still one");
    zassert_equal(g_sampling_starts, 1U, "not restarted");

    /* The same seq on the other transport is a different request. */
    zassert_true(xfer_raw(PROTO_TRANSPORT_BLE, BLE_MAX, PROTO_CMD_REC_START,
                          41U, p, sizeof(p)), "");
    zassert_equal(g_r.status, PROTO_ST_RECORDING, "BLE has its own cache");

    /* After the retry window the same seq is executed again. */
    zassert_true(xfer_raw(PROTO_TRANSPORT_USB, USB_MAX, PROTO_CMD_REC_STOP,
                          42U, NULL, 0U), "");
    g_now_ms += PROTO_RETRY_WINDOW_MS;
    zassert_true(xfer_raw(PROTO_TRANSPORT_USB, USB_MAX, PROTO_CMD_REC_STOP,
                          42U, NULL, 0U), "");
    zassert_equal(g_r.status, PROTO_ST_NOT_RECORDING, "re-executed");
}

ZTEST(protocol, test_duration_and_sensor_failure)
{
    zassert_equal(rec_start(0U, 2U), PROTO_ST_OK, "2 s session");
    g_now_ms += 1999U;
    proto_tick(&g_ctx);
    zassert_true(g_store.recording, "still recording");
    g_now_ms += 1U;
    proto_tick(&g_ctx);
    zassert_false(g_store.recording, "stopped by duration");
    zassert_true((log_store_session_at(&g_store, 0U)->end_flags &
                  LOG_END_DURATION) != 0U, "duration flag");

    g_sampling_rc = -5;
    zassert_equal(rec_start(0U, 0U), PROTO_ST_SENSOR_ERROR, "ADXL fails");
    zassert_false(g_store.recording, "not recording");
    zassert_equal(log_store_session_count(&g_store), 1U, "no empty session");

    {
        uint8_t p[28] = { 0 };

        le_put_i64(&p[20], 123456789LL);
        g_sampling_rc = 0;
        g_sync_state = PROTO_SYNC_ACQUIRING;
        zassert_equal(cmd(PROTO_CMD_REC_START_ALL, p, sizeof(p)),
                      PROTO_ST_NOT_SYNCED, "future start needs sync");
        g_sync_state = PROTO_SYNC_LOCKED;
        zassert_equal(cmd(PROTO_CMD_REC_START_ALL, p, sizeof(p)),
                      PROTO_ST_BAD_PARAM, "future start needs an id");
        le_put_i64(&p[20], 0);
        zassert_equal(cmd(PROTO_CMD_REC_START_ALL, p, sizeof(p)),
                      PROTO_ST_OK, "start all now");
    }
}

/* Protocol 2 (step 9b): u8 start_flags after name; the old forms stay
 * accepted, read as flags 0. Unknown bits: BAD_PARAM. */
ZTEST(protocol, test_start_flags)
{
    uint8_t p[29] = { 0 };

    (void)memcpy(&p[8], "flags", 5U);
    p[20] = PROTO_START_ALLOW_UNSYNCED;
    zassert_equal(cmd(PROTO_CMD_REC_START, p, 21U), PROTO_ST_OK, "new form");
    zassert_equal(g_ctx.start_flags, PROTO_START_ALLOW_UNSYNCED, "kept");
    zassert_equal(cmd0(PROTO_CMD_REC_STOP), PROTO_ST_OK, "");

    zassert_equal(cmd(PROTO_CMD_REC_START, p, 20U), PROTO_ST_OK, "old form");
    zassert_equal(g_ctx.start_flags, 0U, "old form reads as 0");
    zassert_equal(cmd0(PROTO_CMD_REC_STOP), PROTO_ST_OK, "");

    p[20] = 0x02U;
    zassert_equal(cmd(PROTO_CMD_REC_START, p, 21U), PROTO_ST_BAD_PARAM,
                  "unknown bit");
    zassert_false(g_store.recording, "nothing started");
    zassert_equal(cmd(PROTO_CMD_REC_START, p, 22U), PROTO_ST_BAD_LENGTH, "");

    /* REC_START_ALL: start_at_us after the flags, at offset 21. */
    p[20] = PROTO_START_ALLOW_UNSYNCED;
    le_put_i64(&p[21], 123456789LL);
    g_sync_state = PROTO_SYNC_ACQUIRING;
    zassert_equal(cmd(PROTO_CMD_REC_START_ALL, p, 29U), PROTO_ST_NOT_SYNCED,
                  "future start needs sync, flag or not");
    le_put_i64(&p[21], 0);
    zassert_equal(cmd(PROTO_CMD_REC_START_ALL, p, 29U), PROTO_ST_OK,
                  "start all now, new form");
    zassert_equal(g_ctx.start_flags, PROTO_START_ALLOW_UNSYNCED, "");
}

/* Step 9c: not locked and no allow_unsynced: NOT_SYNCED, nothing started.
 * The session tells the clock its base (synced = locked at the start) and
 * its end. */
ZTEST(protocol, test_start_needs_lock_or_flag)
{
    static const uint8_t states[] = { PROTO_SYNC_NONE, PROTO_SYNC_ACQUIRING };
    uint8_t              p[29] = { 0 };
    uint32_t             i;

    for (i = 0U; i < ARRAY_SIZE(states); i++)
    {
        g_sync_state = states[i];
        zassert_equal(cmd(PROTO_CMD_REC_START, p, 21U), PROTO_ST_NOT_SYNCED,
                      "state %u", states[i]);
        zassert_equal(cmd(PROTO_CMD_REC_START, p, 20U), PROTO_ST_NOT_SYNCED,
                      "old form: flags 0");
        zassert_equal(cmd(PROTO_CMD_REC_START_ALL, p, 29U),
                      PROTO_ST_NOT_SYNCED, "start all");
        zassert_false(g_store.recording, "nothing started");
        zassert_equal(g_sessions, 0U, "clock untouched");
    }

    p[20] = PROTO_START_ALLOW_UNSYNCED;
    zassert_equal(cmd(PROTO_CMD_REC_START, p, 21U), PROTO_ST_OK, "allowed");
    zassert_equal(g_sessions, 1U, "");
    zassert_false(g_session_synced, "started unsynced");
    zassert_true(g_clock_recording, "");
    zassert_equal(cmd0(PROTO_CMD_REC_STOP), PROTO_ST_OK, "");
    zassert_false(g_clock_recording, "session end told");

    g_sync_state = PROTO_SYNC_LOCKED;
    zassert_equal(cmd(PROTO_CMD_REC_START, p, 21U), PROTO_ST_OK,
                  "locked, flag set");
    zassert_true(g_session_synced, "synced: the flag only allows");
    zassert_equal(cmd0(PROTO_CMD_REC_STOP), PROTO_ST_OK, "");

    p[20] = 0U;
    zassert_equal(cmd(PROTO_CMD_REC_START_ALL, p, 29U), PROTO_ST_OK,
                  "locked, flag clear");
    zassert_true(g_session_synced, "");

    /* A start that fails after the clock was told ends the session too. */
    zassert_equal(cmd0(PROTO_CMD_REC_STOP), PROTO_ST_OK, "");
    g_sampling_rc = -5;
    zassert_equal(cmd(PROTO_CMD_REC_START, p, 21U), PROTO_ST_SENSOR_ERROR, "");
    zassert_false(g_clock_recording, "");
}

/* Step R7: REC_START_ALL with a future start_at_us. */
static uint8_t start_at(uint32_t id, uint32_t duration_s, int64_t at_us,
                        uint8_t flags)
{
    uint8_t p[29] = { 0 };

    le_put_u32(&p[0], id);
    le_put_u32(&p[4], duration_s);
    (void)memcpy(&p[8], "sched", 5U);
    p[20] = flags;
    le_put_i64(&p[21], at_us);
    return cmd(PROTO_CMD_REC_START_ALL, p, sizeof(p));
}

static uint8_t rec_state(void)
{
    zassert_equal(cmd0(PROTO_CMD_REC_STATUS), PROTO_ST_OK, "status");
    return g_r.payload[0];
}

/* Refused: not locked (allow_unsynced does not help), id 0, less than
 * 10 ms or more than 60 s ahead. Nothing starts. */
ZTEST(protocol, test_scheduled_start_refusals)
{
    const int64_t now = 1700000000000000LL;

    g_now_us = now;
    g_sync_state = PROTO_SYNC_ACQUIRING;
    zassert_equal(start_at(7U, 0U, now + 2000000LL,
                           PROTO_START_ALLOW_UNSYNCED),
                  PROTO_ST_NOT_SYNCED, "not locked");
    g_sync_state = PROTO_SYNC_LOCKED;
    zassert_equal(start_at(0U, 0U, now + 2000000LL, 0U), PROTO_ST_BAD_PARAM,
                  "id 0");
    zassert_equal(start_at(7U, 0U, now + 9999LL, 0U), PROTO_ST_BAD_PARAM,
                  "under 10 ms ahead");
    zassert_equal(start_at(7U, 0U, now - 1000LL, 0U), PROTO_ST_BAD_PARAM,
                  "in the past");
    zassert_equal(start_at(7U, 0U, now + 60000001LL, 0U), PROTO_ST_BAD_PARAM,
                  "over 60 s ahead");
    zassert_false(g_store.recording, "nothing started");
    zassert_equal(g_sessions, 0U, "clock untouched");
    zassert_equal(g_sampling_starts, 0U, "");
    zassert_equal(start_at(7U, 0U, now + 10000LL, 0U), PROTO_ST_OK,
                  "10 ms ahead");
    zassert_equal(cmd0(PROTO_CMD_REC_STOP), PROTO_ST_OK, "");
    zassert_equal(start_at(8U, 0U, now + 60000000LL, 0U), PROTO_ST_OK,
                  "60 s ahead");
}

/* Accepted: the session exists at once, with start_us = start_at, and the
 * recorder is told start_at before the samples flow. State 2 until then.
 * The duration counts from start_at. */
ZTEST(protocol, test_scheduled_start)
{
    const int64_t        now = 1700000000000000LL;
    const int64_t        at  = now + 2000000LL;
    const log_session_t *s;

    g_now_us = now;
    zassert_equal(start_at(7U, 3U, at, 0U), PROTO_ST_OK, "");
    zassert_equal(le_get_u32(&g_r.payload[0]), 7U, "id");
    zassert_equal(g_start_at, at, "recorder told");
    zassert_equal(g_sampling_starts, 1U, "");
    zassert_true(g_session_synced, "on the synced clock");
    s = log_store_session_find(&g_store, 7U);
    zassert_not_null(s, "session created");
    zassert_equal(s->start_us, at, "start_us is start_at");
    zassert_equal(rec_state(), 2U, "waiting");
    zassert_equal(le_get_u32(&g_r.payload[1]), 7U, "id while waiting");

    g_now_us = at;
    zassert_equal(rec_state(), 1U, "recording at start_at");

    g_now_ms += 2000U + 2999U;
    proto_tick(&g_ctx);
    zassert_true(g_store.recording, "3 s from start_at, not from the request");
    g_now_ms += 1U;
    proto_tick(&g_ctx);
    zassert_false(g_store.recording, "duration reached");
    zassert_equal(g_start_at, 0, "cleared at the end");
    s = log_store_session_find(&g_store, 7U);
    zassert_not_null(s, "kept");
    zassert_true((s->end_flags & LOG_END_DURATION) != 0U, "");
}

/* REC_STOP before start_at cancels: the empty session is erased. */
ZTEST(protocol, test_scheduled_start_cancel)
{
    const int64_t now = 1700000000000000LL;
    uint8_t       count;

    g_now_us = now;
    count = log_store_session_count(&g_store);
    zassert_equal(start_at(9U, 0U, now + 5000000LL, 0U), PROTO_ST_OK, "");
    zassert_equal(log_store_session_count(&g_store), count + 1U, "");
    g_now_us = now + 1000000LL;
    zassert_equal(cmd0(PROTO_CMD_REC_STOP), PROTO_ST_OK, "cancel");
    zassert_equal(le_get_u32(&g_r.payload[0]), 9U, "id");
    zassert_equal(le_get_u32(&g_r.payload[4]), 0U, "no blocks");
    zassert_false(g_store.recording, "");
    zassert_false(g_clock_recording, "session end told");
    zassert_equal(g_start_at, 0, "");
    zassert_is_null(log_store_session_find(&g_store, 9U), "erased");
    zassert_equal(log_store_session_count(&g_store), count, "");
    zassert_equal(rec_state(), 0U, "idle");
    /* The index keeps erased IDs: a cancelled ID is not used again. */
    zassert_equal(start_at(9U, 0U, now + 5000000LL, 0U), PROTO_ST_EXISTS,
                  "a cancelled id stays used");
    zassert_equal(start_at(10U, 0U, now + 5000000LL, 0U), PROTO_ST_OK, "");
}

/* A timed session stopped outside the protocol (the firmware's recorder
 * stops on log full) must not leave its stop time behind for the next,
 * untimed session (step 7). */
ZTEST(protocol, test_stale_duration_not_reused)
{
    zassert_equal(rec_start(0U, 2U), PROTO_ST_OK, "2 s session");
    zassert_equal(log_store_stop(&g_store, LOG_END_FULL), LOG_OK,
                  "stopped by the store, not the protocol");

    zassert_equal(rec_start(0U, 0U), PROTO_ST_OK, "untimed session");
    g_now_ms += 5000U;
    proto_tick(&g_ctx);
    zassert_true(g_store.recording, "old stop time ignored");
}

/* ---- Config ------------------------------------------------------------ */

ZTEST(protocol, test_rate_and_range_refused_while_recording)
{
    uint8_t p[2];

    le_put_u16(p, 1600U);
    zassert_equal(cmd(PROTO_CMD_SET_RATE, p, 2U), PROTO_ST_OK, "idle");
    zassert_equal(cmd0(PROTO_CMD_GET_RATE), PROTO_ST_OK, "");
    zassert_equal(le_get_u16(g_r.payload), 1600U, "rate set");

    le_put_u16(p, 1000U);
    zassert_equal(cmd(PROTO_CMD_SET_RATE, p, 2U), PROTO_ST_BAD_PARAM,
                  "1000 Hz");

    zassert_equal(rec_start(0U, 0U), PROTO_ST_OK, "start");
    le_put_u16(p, 3200U);
    zassert_equal(cmd(PROTO_CMD_SET_RATE, p, 2U), PROTO_ST_RECORDING,
                  "rate refused while recording");
    p[0] = 1U;
    zassert_equal(cmd(PROTO_CMD_SET_RANGE, p, 1U), PROTO_ST_RECORDING,
                  "range refused while recording");
    zassert_equal(cmd0(PROTO_CMD_GET_RATE), PROTO_ST_OK, "");
    zassert_equal(le_get_u16(g_r.payload), 1600U, "unchanged");
    zassert_equal(cmd0(PROTO_CMD_REC_STOP), PROTO_ST_OK, "stop");

    zassert_equal(cmd(PROTO_CMD_SET_RANGE, p, 1U), PROTO_ST_OK, "range");
    p[0] = 4U;
    zassert_equal(cmd(PROTO_CMD_SET_RANGE, p, 1U), PROTO_ST_BAD_PARAM, "");
    zassert_equal(cmd0(PROTO_CMD_GET_RANGE), PROTO_ST_OK, "");
    zassert_equal(g_r.payload[0], 1U, "range 1 kept");
}

ZTEST(protocol, test_identity_and_preview)
{
    uint8_t id[2] = { 3U, LOG_WHEEL_RL };
    uint8_t pv[7] = { 2U, 4U, 0U, 0U, 0U, 0U, 0U };

    zassert_equal(cmd(PROTO_CMD_SET_IDENTITY, id, 2U), PROTO_ST_OK, "");
    zassert_equal(cmd0(PROTO_CMD_GET_IDENTITY), PROTO_ST_OK, "");
    zassert_equal(g_r.payload[0], 3U, "node");
    zassert_equal(g_r.payload[1], LOG_WHEEL_RL, "wheel");
    id[1] = 5U;
    zassert_equal(cmd(PROTO_CMD_SET_IDENTITY, id, 2U), PROTO_ST_BAD_PARAM,
                  "wheel 5");

    le_put_u16(&pv[2], 150U);
    le_put_u16(&pv[5], 200U);
    zassert_equal(cmd(PROTO_CMD_SET_PREVIEW, pv, 7U), PROTO_ST_OK, "");
    zassert_equal(cmd0(PROTO_CMD_GET_PREVIEW), PROTO_ST_OK, "");
    zassert_mem_equal(g_r.payload, pv, 7U, "readback");
    le_put_u16(&pv[2], 201U);
    zassert_equal(cmd(PROTO_CMD_SET_PREVIEW, pv, 7U), PROTO_ST_BAD_PARAM,
                  "band above 200 Hz");
    le_put_u16(&pv[2], 150U);
    le_put_u16(&pv[5], 150U);
    zassert_equal(cmd(PROTO_CMD_SET_PREVIEW, pv, 7U), PROTO_ST_BAD_PARAM,
                  "raw rate without a filter table");
    le_put_u16(&pv[5], 400U);
    zassert_equal(cmd(PROTO_CMD_SET_PREVIEW, pv, 7U), PROTO_ST_OK, "400 Hz");
}

/* ---- Sessions ---------------------------------------------------------- */

ZTEST(protocol, test_erase_all_confirmation)
{
    uint8_t p[8];
    uint8_t i;

    for (i = 1U; i <= 2U; i++)
    {
        zassert_equal(rec_start(i, 0U), PROTO_ST_OK, "");
        record_samples(10U);
        zassert_equal(cmd0(PROTO_CMD_REC_STOP), PROTO_ST_OK, "");
    }

    /* Confirm without prepare. */
    le_put_u32(&p[0], g_rand);
    le_put_u32(&p[4], PROTO_ERASE_ALL_CODE);
    zassert_equal(cmd(PROTO_CMD_ERASE_ALL_CONFIRM, p, 8U),
                  PROTO_ST_BAD_CONFIRM, "no prepare");

    /* Wrong nonce burns the nonce: the right one then fails too. */
    zassert_equal(cmd0(PROTO_CMD_ERASE_ALL_PREPARE), PROTO_ST_OK, "");
    zassert_equal(le_get_u32(g_r.payload), g_rand, "nonce");
    le_put_u32(&p[0], g_rand ^ 1U);
    zassert_equal(cmd(PROTO_CMD_ERASE_ALL_CONFIRM, p, 8U),
                  PROTO_ST_BAD_CONFIRM, "wrong nonce");
    le_put_u32(&p[0], g_rand);
    zassert_equal(cmd(PROTO_CMD_ERASE_ALL_CONFIRM, p, 8U),
                  PROTO_ST_BAD_CONFIRM, "nonce already used");

    /* Wrong code. */
    zassert_equal(cmd0(PROTO_CMD_ERASE_ALL_PREPARE), PROTO_ST_OK, "");
    le_put_u32(&p[4], 0x12345678UL);
    zassert_equal(cmd(PROTO_CMD_ERASE_ALL_CONFIRM, p, 8U),
                  PROTO_ST_BAD_CONFIRM, "wrong code");
    le_put_u32(&p[4], PROTO_ERASE_ALL_CODE);

    /* Expired. */
    zassert_equal(cmd0(PROTO_CMD_ERASE_ALL_PREPARE), PROTO_ST_OK, "");
    g_now_ms += PROTO_NONCE_LIFETIME_MS;
    zassert_equal(cmd(PROTO_CMD_ERASE_ALL_CONFIRM, p, 8U),
                  PROTO_ST_BAD_CONFIRM, "expired");
    zassert_equal(log_store_session_count(&g_store), 2U, "nothing erased");

    /* Refused while recording. */
    zassert_equal(rec_start(3U, 0U), PROTO_ST_OK, "");
    zassert_equal(cmd0(PROTO_CMD_ERASE_ALL_PREPARE), PROTO_ST_RECORDING, "");
    zassert_equal(cmd0(PROTO_CMD_REC_STOP), PROTO_ST_OK, "");

    /* Right nonce, right code, in time. */
    zassert_equal(cmd0(PROTO_CMD_ERASE_ALL_PREPARE), PROTO_ST_OK, "");
    g_now_ms += 9000U;
    zassert_equal(cmd(PROTO_CMD_ERASE_ALL_CONFIRM, p, 8U), PROTO_ST_OK,
                  "erased");
    zassert_equal(log_store_session_count(&g_store), 0U, "empty");
}

ZTEST(protocol, test_session_list_paging_and_erase)
{
    uint8_t  first;
    uint8_t  seen = 0U;
    uint8_t  e[4];
    uint32_t i;

    for (i = 1U; i <= 7U; i++)
    {
        zassert_equal(rec_start(100U + i, 0U), PROTO_ST_OK, "");
        record_samples(i);
        zassert_equal(cmd0(PROTO_CMD_REC_STOP), PROTO_ST_OK, "");
    }

    /* BLE frames hold (244 - 7 - 2) / 44 = 5 entries: two pages. */
    first = 0U;
    while (first < 7U)
    {
        g_seq++;
        zassert_true(xfer_raw(PROTO_TRANSPORT_BLE, BLE_MAX,
                              PROTO_CMD_SESS_LIST, g_seq, &first, 1U), "");
        zassert_equal(g_r.status, PROTO_ST_OK, "");
        zassert_equal(g_r.payload[0], 7U, "total");
        zassert_true(g_rsp_len <= BLE_MAX, "fits the BLE frame");
        for (i = 0U; i < g_r.payload[1]; i++)
        {
            const uint8_t *en = &g_r.payload[2U + (i * 44U)];

            zassert_equal(le_get_u32(&en[0]), 101U + first + i, "id order");
            zassert_equal(le_get_u32(&en[12]), 1U + first + i, "samples");
            zassert_mem_equal(&en[32], "test", 4U, "name");
        }
        seen  += g_r.payload[1];
        first += g_r.payload[1];
    }
    zassert_equal(seen, 7U, "all listed");

    le_put_u32(e, 103U);
    zassert_equal(cmd(PROTO_CMD_SESS_ERASE, e, 4U), PROTO_ST_OK, "");
    zassert_equal(cmd(PROTO_CMD_SESS_ERASE, e, 4U), PROTO_ST_NOT_FOUND, "");
    first = 0U;
    zassert_equal(cmd(PROTO_CMD_SESS_LIST, &first, 1U), PROTO_ST_OK, "");
    zassert_equal(g_r.payload[0], 6U, "one fewer");
}

/* Download a session and rebuild its blocks from BULK_DATA events. */
static void download(uint8_t transport, size_t max, uint32_t session,
                     uint32_t expect_blocks)
{
    static uint8_t  blocks[4][LOG_BLOCK_SIZE];
    uint8_t         p[13] = { 0 };
    uint8_t         ev[USB_MAX];
    size_t          n;
    proto_frame_t   f;
    log_block_hdr_t h;
    uint32_t        events = 0U;
    uint32_t        blk;
    uint16_t        ofs;
    bool            ended = false;
    uint32_t        i;

    (void)memset(blocks, 0, sizeof(blocks));
    le_put_u32(&p[1], session);
    le_put_u32(&p[9], 0xFFFFFFFFUL);
    g_seq++;
    zassert_true(xfer_raw(transport, max, PROTO_CMD_SESS_READ, g_seq, p,
                          sizeof(p)), "");
    zassert_equal(g_r.status, PROTO_ST_OK, "read accepted");
    zassert_equal(le_get_u32(&g_r.payload[0]), expect_blocks, "blocks");

    zassert_equal(cmd0(PROTO_CMD_REC_STATUS), PROTO_ST_OK, "");
    zassert_equal(g_r.payload[0], 3U, "downloading");

    while (!ended)
    {
        zassert_true(proto_bulk_next(&g_ctx, transport, ev, max, &n),
                     "event");
        zassert_true(n <= max, "event fits");
        zassert_equal(proto_frame_parse_response(ev, n, &f), PROTO_FRAME_OK,
                      "event CRC");
        zassert_equal(f.seq, (uint8_t)events, "event seq counts");
        events++;
        if (f.id == PROTO_EVT_BULK_END)
        {
            zassert_equal(le_get_u32(f.payload), expect_blocks, "sent");
            zassert_equal(f.payload[4], PROTO_BULK_DONE, "reason");
            ended = true;
        }
        else
        {
            zassert_equal(f.id, PROTO_EVT_BULK_DATA, "data");
            blk = le_get_u32(&f.payload[0]);
            ofs = le_get_u16(&f.payload[4]);
            zassert_true(blk < 4U, "block in range");
            (void)memcpy(&blocks[blk][ofs], &f.payload[6],
                         f.payload_len - 6U);
        }
    }
    zassert_false(proto_bulk_next(&g_ctx, transport, ev, max, &n), "done");

    for (i = 0U; i < expect_blocks; i++)
    {
        zassert_equal(log_block_check(blocks[i], &h), LOG_OK,
                      "block %u CRC on the host", i);
        zassert_equal(h.seq, i, "seq");
    }
}

ZTEST(protocol, test_bulk_download_usb_and_ble)
{
    zassert_equal(rec_start(9U, 0U), PROTO_ST_OK, "");
    record_samples((2U * LOG_SAMPLES_PER_BLOCK) + 50U);
    zassert_equal(cmd(PROTO_CMD_SESS_READ, (const uint8_t[13]){ 0 }, 13U),
                  PROTO_ST_RECORDING, "no download while recording");
    zassert_equal(cmd0(PROTO_CMD_REC_STOP), PROTO_ST_OK, "");

    download(PROTO_TRANSPORT_USB, USB_MAX, 9U, 3U);  /* 1 event per block */
    download(PROTO_TRANSPORT_BLE, BLE_MAX, 9U, 3U);  /* 18 per block */
    download(PROTO_TRANSPORT_BLE, 495U, 9U, 3U);     /* MTU 498: 9 per block */
}

ZTEST(protocol, test_bulk_abort_and_busy)
{
    uint8_t p[13] = { 0 };
    uint8_t ev[USB_MAX];
    size_t  n;

    zassert_equal(rec_start(9U, 0U), PROTO_ST_OK, "");
    record_samples(3U * LOG_SAMPLES_PER_BLOCK);
    zassert_equal(cmd0(PROTO_CMD_REC_STOP), PROTO_ST_OK, "");

    le_put_u32(&p[1], 9U);
    le_put_u32(&p[9], 0xFFFFFFFFUL);
    zassert_equal(cmd(PROTO_CMD_SESS_READ, p, 13U), PROTO_ST_OK, "");
    zassert_equal(cmd(PROTO_CMD_SESS_READ, p, 13U), PROTO_ST_BUSY, "one");
    zassert_equal(rec_start(10U, 0U), PROTO_ST_BUSY, "no start meanwhile");
    zassert_false(proto_bulk_next(&g_ctx, PROTO_TRANSPORT_BLE, ev,
                                  sizeof(ev), &n), "other transport");

    zassert_true(proto_bulk_next(&g_ctx, PROTO_TRANSPORT_USB, ev,
                                 sizeof(ev), &n), "first block");
    zassert_equal(cmd0(PROTO_CMD_SESS_READ_ABORT), PROTO_ST_OK, "");
    zassert_true(proto_bulk_next(&g_ctx, PROTO_TRANSPORT_USB, ev,
                                 sizeof(ev), &n), "end");
    zassert_equal(ev[2], PROTO_EVT_BULK_END, "BULK_END");
    zassert_equal(le_get_u32(&ev[5]), 1U, "one block sent");
    zassert_equal(ev[9], PROTO_BULK_ABORTED, "aborted");
    zassert_equal(rec_start(10U, 0U), PROTO_ST_OK, "free again");
}

ZTEST(protocol, test_bulk_stall_cancels)
{
    uint8_t  p[13] = { 0 };
    uint8_t  ev[USB_MAX];
    size_t   n;
    uint32_t stalls = g_ctx.bulk_stalls;

    zassert_equal(rec_start(9U, 0U), PROTO_ST_OK, "");
    record_samples(3U * LOG_SAMPLES_PER_BLOCK);
    zassert_equal(cmd0(PROTO_CMD_REC_STOP), PROTO_ST_OK, "");

    le_put_u32(&p[1], 9U);
    le_put_u32(&p[9], 0xFFFFFFFFUL);
    zassert_equal(cmd(PROTO_CMD_SESS_READ, p, 13U), PROTO_ST_OK, "");
    zassert_true(proto_bulk_next(&g_ctx, PROTO_TRANSPORT_USB, ev,
                                 sizeof(ev), &n), "first block");

    /* Slow host: a chunk taken every 4.9 s keeps the download alive. */
    g_now_ms += PROTO_BULK_STALL_MS - 100U;
    proto_tick(&g_ctx);
    zassert_true(g_ctx.bulk.active, "still running at 4.9 s");
    zassert_true(proto_bulk_next(&g_ctx, PROTO_TRANSPORT_USB, ev,
                                 sizeof(ev), &n), "second block");
    g_now_ms += PROTO_BULK_STALL_MS - 100U;
    proto_tick(&g_ctx);
    zassert_true(g_ctx.bulk.active, "timer restarts at each chunk");

    /* Host gone: 5 s without a chunk cancels it, without BULK_END. */
    g_now_ms += 200U;
    proto_tick(&g_ctx);
    zassert_false(g_ctx.bulk.active, "cancelled after 5 s");
    zassert_equal(g_ctx.bulk_stalls, stalls + 1U, "counted");
    zassert_false(proto_bulk_next(&g_ctx, PROTO_TRANSPORT_USB, ev,
                                  sizeof(ev), &n), "nothing more to send");
    zassert_equal(cmd0(PROTO_CMD_REC_STATUS), PROTO_ST_OK, "");
    zassert_equal(g_r.payload[0], 0U, "idle");
    zassert_equal(cmd(PROTO_CMD_SESS_READ, p, 13U), PROTO_ST_OK,
                  "new download accepted");
}


/* ---- Security (step 10a, docs/security.md 4) --------------------------- */

static uint8_t ble_cmd(uint8_t id, const uint8_t *payload, uint16_t len)
{
    g_seq++;
    zassert_true(xfer_raw(PROTO_TRANSPORT_BLE, BLE_MAX, id, g_seq, payload,
                          len), "answered");
    return g_r.status;
}

ZTEST(protocol, test_pair_open_usb_only)
{
    uint8_t p[2];

    le_put_u16(p, 120U);
    zassert_equal(ble_cmd(PROTO_CMD_PAIR_OPEN, p, 2U), PROTO_ST_USB_ONLY,
                  "never over BLE");
    zassert_equal(g_pair_opens, 0U, "not opened");
    zassert_equal(cmd(PROTO_CMD_PAIR_OPEN, p, 2U), PROTO_ST_OK, "USB");
    zassert_equal(g_window_asked, 120U, "");
    zassert_equal(g_r.payload_len, 2U, "");
    zassert_equal(le_get_u16(g_r.payload), 120U, "seconds left");
    le_put_u16(p, 0U);
    zassert_equal(cmd(PROTO_CMD_PAIR_OPEN, p, 2U), PROTO_ST_OK, "0 closes");
    zassert_equal(g_window_asked, 0U, "");
    le_put_u16(p, PROTO_PAIR_WINDOW_MAX_S + 1U);
    zassert_equal(cmd(PROTO_CMD_PAIR_OPEN, p, 2U), PROTO_ST_BAD_PARAM, "");
    zassert_equal(cmd(PROTO_CMD_PAIR_OPEN, p, 1U), PROTO_ST_BAD_LENGTH, "");
    zassert_equal(g_pair_opens, 2U, "refusals call nothing");
}

ZTEST(protocol, test_pair_open_retry_not_rerun)
{
    uint8_t p[2];

    le_put_u16(p, 60U);
    g_seq++;
    zassert_true(xfer_raw(PROTO_TRANSPORT_USB, USB_MAX, PROTO_CMD_PAIR_OPEN,
                          g_seq, p, 2U), "");
    g_now_ms += 1000U;
    zassert_true(xfer_raw(PROTO_TRANSPORT_USB, USB_MAX, PROTO_CMD_PAIR_OPEN,
                          g_seq, p, 2U), "retry answered");
    zassert_equal(g_r.status, PROTO_ST_OK, "");
    zassert_equal(g_pair_opens, 1U, "the window is not opened again");
}

ZTEST(protocol, test_bond_list_any_transport)
{
    static const uint8_t a0[PROTO_BT_ADDR_LEN] = { 1, 2, 3, 4, 5, 0xC6, 1 };
    static const uint8_t a1[PROTO_BT_ADDR_LEN] = { 9, 8, 7, 6, 5, 4, 0 };

    zassert_equal(cmd0(PROTO_CMD_BOND_LIST), PROTO_ST_OK, "empty");
    zassert_equal(g_r.payload_len, 5U, "");
    zassert_equal(g_r.payload[0], 0U, "count");
    zassert_equal(g_r.payload[1], PROTO_BONDS_MAX, "max");

    g_bonds.count         = 2U;
    g_bonds.window_s_left = 42U;
    g_bonds.link_security = PROTO_LINK_BONDED;
    (void)memcpy(g_bonds.addr[0], a0, sizeof(a0));
    (void)memcpy(g_bonds.addr[1], a1, sizeof(a1));
    zassert_equal(ble_cmd(PROTO_CMD_BOND_LIST, NULL, 0U), PROTO_ST_OK,
                  "read-only: BLE too");
    zassert_equal(g_r.payload_len, 5U + (2U * PROTO_BT_ADDR_LEN), "");
    zassert_equal(g_r.payload[0], 2U, "");
    zassert_equal(le_get_u16(&g_r.payload[2]), 42U, "window left");
    zassert_equal(g_r.payload[4], PROTO_LINK_BONDED, "link security");
    zassert_mem_equal(&g_r.payload[5], a0, sizeof(a0), "");
    zassert_mem_equal(&g_r.payload[12], a1, sizeof(a1), "");
    zassert_equal(cmd(PROTO_CMD_BOND_LIST, a0, 1U), PROTO_ST_BAD_LENGTH, "");
}

ZTEST(protocol, test_unpair)
{
    static const uint8_t a0[PROTO_BT_ADDR_LEN] = { 1, 2, 3, 4, 5, 0xC6, 1 };
    static const uint8_t a1[PROTO_BT_ADDR_LEN] = { 9, 8, 7, 6, 5, 4, 0 };
    uint8_t              all[PROTO_BT_ADDR_LEN] = { 0 };

    g_bonds.count = 2U;
    (void)memcpy(g_bonds.addr[0], a0, sizeof(a0));
    (void)memcpy(g_bonds.addr[1], a1, sizeof(a1));
    zassert_equal(ble_cmd(PROTO_CMD_UNPAIR, a0, PROTO_BT_ADDR_LEN),
                  PROTO_ST_USB_ONLY, "never over BLE");
    zassert_equal(g_unpairs, 0U, "");
    zassert_equal(cmd(PROTO_CMD_UNPAIR, a0, PROTO_BT_ADDR_LEN), PROTO_ST_OK,
                  "");
    zassert_equal(g_r.payload[0], 1U, "bonds left");
    zassert_equal(cmd(PROTO_CMD_UNPAIR, a0, PROTO_BT_ADDR_LEN),
                  PROTO_ST_NOT_FOUND, "gone");
    zassert_equal(cmd(PROTO_CMD_UNPAIR, a0, 6U), PROTO_ST_BAD_LENGTH, "");
    all[6] = PROTO_UNPAIR_ALL;
    zassert_equal(cmd(PROTO_CMD_UNPAIR, all, PROTO_BT_ADDR_LEN), PROTO_ST_OK,
                  "every bond");
    zassert_equal(g_r.payload[0], 0U, "");
    zassert_equal(g_bonds.count, 0U, "");
}

ZTEST(protocol, test_security_without_hooks_is_unsupported)
{
    uint8_t p[PROTO_BT_ADDR_LEN] = { 0 };

    g_ctx.ops.pair_open = NULL;
    g_ctx.ops.bond_list = NULL;
    g_ctx.ops.unpair    = NULL;
    zassert_equal(cmd(PROTO_CMD_PAIR_OPEN, p, 2U), PROTO_ST_UNSUPPORTED, "");
    zassert_equal(cmd0(PROTO_CMD_BOND_LIST), PROTO_ST_UNSUPPORTED, "");
    zassert_equal(cmd(PROTO_CMD_UNPAIR, p, PROTO_BT_ADDR_LEN),
                  PROTO_ST_UNSUPPORTED, "");
}

/* ---- Firmware update (step 10b, docs/dfu.md 5) ------------------------- */

static void dfu_hooks(void)
{
    g_ctx.ops.enter_dfu = fake_enter_dfu;
    g_ctx.ops.dfu_smp   = fake_dfu_smp;
}

ZTEST(protocol, test_dfu_mode_and_smp)
{
    static const uint8_t smp[8] = { 0x02U, 0x00U, 0x00U, 0x00U,
                                    0x00U, 0x01U, 0x01U, 0x00U };
    static uint8_t       big[PROTO_DFU_SMP_MAX + 1U];

    zassert_equal(cmd0(PROTO_CMD_ENTER_DFU), PROTO_ST_UNSUPPORTED, "no hooks");
    dfu_hooks();
    zassert_equal(cmd(PROTO_CMD_DFU_SMP, smp, sizeof(smp)), PROTO_ST_BUSY,
                  "outside DFU mode");
    zassert_equal(g_dfu_calls, 0U, "");

    zassert_equal(cmd0(PROTO_CMD_ENTER_DFU), PROTO_ST_OK, "");
    zassert_equal(g_dfu_enters, 1U, "");
    zassert_equal(rec_state(), 4U, "REC_STATUS state 4: DFU mode");
    zassert_equal(g_ctx.dfu_transport, PROTO_TRANSPORT_USB, "entered over USB");
    zassert_equal(cmd(PROTO_CMD_DFU_SMP, smp, sizeof(smp)), PROTO_ST_OK, "");
    zassert_equal(g_r.payload_len, sizeof(smp), "SMP reply");
    zassert_equal(g_r.payload[0], 0x03U, "reply from the hook");
    zassert_mem_equal(&g_r.payload[1], &smp[1], sizeof(smp) - 1U, "");
    zassert_equal(g_dfu_cap, USB_MAX - 7U, "reply room: the frame less overhead");

    zassert_equal(rec_start(5U, 0U), PROTO_ST_BUSY, "no recording in DFU mode");
    zassert_equal(cmd0(PROTO_CMD_DFU_SMP), PROTO_ST_BAD_LENGTH, "empty");
    zassert_equal(cmd(PROTO_CMD_DFU_SMP, big, sizeof(big)), PROTO_ST_BAD_LENGTH,
                  "over 2048 bytes");
    zassert_equal(cmd(PROTO_CMD_DFU_SMP, big, PROTO_DFU_SMP_MAX), PROTO_ST_OK,
                  "2048 bytes");
    g_dfu_rc = -ENOMEM;
    zassert_equal(cmd(PROTO_CMD_DFU_SMP, smp, sizeof(smp)), PROTO_ST_BUSY,
                  "no SMP buffer");
    g_dfu_rc = -EIO;
    zassert_equal(cmd(PROTO_CMD_DFU_SMP, smp, sizeof(smp)), PROTO_ST_INTERNAL,
                  "");
    zassert_equal(g_r.payload_len, 0U, "errors carry no payload");
    g_dfu_rc = 0;

    /* Over BLE the reply room follows the link's frame size. */
    zassert_equal(ble_cmd(PROTO_CMD_DFU_SMP, smp, sizeof(smp)), PROTO_ST_OK, "");
    zassert_equal(g_dfu_cap, BLE_MAX - 7U, "");
    zassert_equal(g_ctx.dfu_transport, PROTO_TRANSPORT_BLE,
                  "the last DFU_SMP came over BLE: short interval (10b-3)");

    /* Each DFU_SMP restarts the idle time; then DFU mode ends. */
    g_now_ms += PROTO_DFU_IDLE_MS - 1U;
    proto_tick(&g_ctx);
    zassert_equal(rec_state(), 4U, "still in DFU mode");
    g_now_ms += 1U;
    proto_tick(&g_ctx);
    zassert_equal(rec_state(), 0U, "idle after 10 min without DFU_SMP");
    zassert_equal(cmd(PROTO_CMD_DFU_SMP, smp, sizeof(smp)), PROTO_ST_BUSY, "");
    zassert_equal(rec_start(5U, 0U), PROTO_ST_OK, "recording allowed again");
}

ZTEST(protocol, test_dfu_refused_while_recording)
{
    dfu_hooks();
    zassert_equal(rec_start(1U, 0U), PROTO_ST_OK, "");
    zassert_equal(cmd0(PROTO_CMD_ENTER_DFU), PROTO_ST_BUSY, "recording");
    zassert_equal(g_dfu_enters, 0U, "");
    zassert_true(g_store.recording, "the recording goes on");
    zassert_equal(cmd0(PROTO_CMD_REC_STOP), PROTO_ST_OK, "");
    zassert_equal(cmd0(PROTO_CMD_ENTER_DFU), PROTO_ST_OK, "after the stop");
    zassert_equal(cmd0(PROTO_CMD_ENTER_DFU), PROTO_ST_OK, "again: still OK");
}

ZTEST(protocol, test_dfu_refused_while_waiting)
{
    dfu_hooks();
    g_now_us = 1000000;
    zassert_equal(start_at(7U, 5U, 3000000, 0U), PROTO_ST_OK, "");
    zassert_equal(rec_state(), 2U, "waiting");
    zassert_equal(cmd0(PROTO_CMD_ENTER_DFU), PROTO_ST_BUSY, "waiting to start");
}
/* GET_TIME: 25 bytes since 2027-01-01, rate_ppb and slew_ppb appended to the
 * 17 of protocol 2 (same version: hosts read them by the length). */
ZTEST(protocol, test_get_time_has_rate_and_slew)
{
    g_sync_state = PROTO_SYNC_LOCKED;
    zassert_equal(cmd0(PROTO_CMD_GET_TIME), PROTO_ST_OK);
    zassert_equal(g_r.payload_len, 25U);
    zassert_equal(g_r.payload[8], PROTO_SYNC_LOCKED);
    zassert_equal((int32_t)le_get_u32(&g_r.payload[9]), -3);
    zassert_equal(le_get_u32(&g_r.payload[13]), 400U);
    zassert_equal((int32_t)le_get_u32(&g_r.payload[17]), 32700);
    zassert_equal((int32_t)le_get_u32(&g_r.payload[21]), -12);
}
