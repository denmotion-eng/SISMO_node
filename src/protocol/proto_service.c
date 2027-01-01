/**
 * @file    proto_service.c
 * @brief   Firmware side of the command protocol (steps 7 and 8).
 *
 * One thread runs everything protocol related, so proto_cmd needs no
 * locking of its own:
 * - bytes from the USB CDC-ACM transport are COBS-decoded into frames and
 *   handled by proto_handle();
 * - BLE requests (one frame per GATT write) are handled the same way and
 *   answered on the Response characteristic;
 * - proto_tick() runs every 100 ms (duration-limited sessions);
 * - a bulk download is pumped with proto_bulk_next() while the transport
 *   has room (USB: a whole encoded frame; BLE: a notification slot);
 * - the live preview follows the configuration, and runs only while a
 *   central listens to Preview and no download runs (P-4), and never in
 *   DFU mode (step 10b);
 * - DFU_SMP requests go to MCUmgr through dfu_smp (step 10b, docs/dfu.md 4).
 *
 * Every call into proto_cmd holds the recorder lock: the log store is
 * shared with the recorder's flash thread. A session started by command
 * is opened on the store by proto_cmd; the hooks then attach the recorder
 * (sampling_start) or detach it (sampling_stop).
 *
 * Configuration persists as one settings value, "sismo/cfg".
 */

#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <math.h>

#include <zephyr/drivers/flash.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/random/random.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/sys/util.h>

#include <app_version.h>


#include "anchor.h"
#include "ble_security.h"
#include "ble_transport.h"
#include "dfu_smp.h"
#include "preview.h"
#include "proto_frame.h"
#include "proto_service.h"
#include "recorder.h"
#include "sampling.h"
#include "temp_sensor.h"
#include "timebase.h"
#include "usb_transport.h"

LOG_MODULE_REGISTER(proto_service, LOG_LEVEL_INF);

#define PS_STACK_SIZE       (3072U)
#define PS_PRIORITY         (K_PRIO_PREEMPT(7))   /* below the recorder */
#define PS_TICK_MS          (100U)
#define PS_REBOOT_DELAY_MS  (100U)
#define PS_TX_TIMEOUT_MS    (500U)
#define PS_SELFTEST_WAIT_MS (20U)

/* USB frames: a whole log block per BULK_DATA event (protocol.md 3.1). */
#define PS_USB_MAX_FRAME    (PROTO_MAX_FRAME_LEN)
/* Encoded: COBS overhead, plus a leading and a trailing 0x00. */
#define PS_ENC_MAX          (PS_USB_MAX_FRAME + (PS_USB_MAX_FRAME / 254U) + 3U)
/* Requests: the largest is DFU_SMP with a 2,048-byte SMP packet (step 10b),
 * plus the frame header and CRC, encoded (COBS) with room to spare. */
#define PS_RX_FRAME_MAX     (2112U)
BUILD_ASSERT(PS_RX_FRAME_MAX >= (PROTO_DFU_SMP_MAX + PROTO_REQ_OVERHEAD +
                                 ((PROTO_DFU_SMP_MAX + PROTO_REQ_OVERHEAD) /
                                  254U) + 2U),
             "a whole DFU_SMP request fits the receive buffers");

#define PS_SETTINGS_KEY     "sismo/cfg"
#define PS_DIE_UNAVAILABLE  (INT16_MIN)

/* Expected flash JEDEC ID, from the devicetree of the log flash if given. */
#define PS_LOG_FLASH_NODE   DT_GPARENT(DT_NODELABEL(sismo_log))
#define PS_HAS_JEDEC        DT_NODE_HAS_PROP(PS_LOG_FLASH_NODE, jedec_id)

static K_THREAD_STACK_DEFINE(s_stack, PS_STACK_SIZE);
static struct k_thread   s_thread;
static K_SEM_DEFINE(s_rx_sem, 0, 1);

static proto_ctx_t       s_ctx;
static proto_config_t    s_cfg_loaded;
static bool              s_cfg_found;

static proto_cobs_rx_t   s_cobs;
static uint8_t           s_rx_enc[PS_RX_FRAME_MAX];
static uint8_t           s_rx_frame[PS_RX_FRAME_MAX];
static uint8_t           s_rsp[PS_USB_MAX_FRAME];
static uint8_t           s_enc[PS_ENC_MAX];
static uint8_t           s_ble_rx[BLE_RX_FRAME_MAX];
static bool              s_ble_ok;

static struct k_work_delayable s_reboot_work;

/* ---- Settings ---------------------------------------------------------- */

static int prv_settings_set(const char *name, size_t len,
                            settings_read_cb read_cb, void *cb_arg)
{
    const char *next;
    ssize_t     rd;

    if (settings_name_steq(name, "cfg", &next) && (next == NULL))
    {
        if (len != sizeof(s_cfg_loaded))
        {
            return -EINVAL;  /* older layout: keep the defaults */
        }
        rd = read_cb(cb_arg, &s_cfg_loaded, sizeof(s_cfg_loaded));
        s_cfg_found = (rd == (ssize_t)sizeof(s_cfg_loaded));
        return 0;
    }
    return -ENOENT;
}

SETTINGS_STATIC_HANDLER_DEFINE(sismo, "sismo", NULL, prv_settings_set, NULL,
                               NULL);

/* ---- Hooks ------------------------------------------------------------- */

static uint32_t prv_uptime_ms(void *ctx)
{
    (void)ctx;
    return k_uptime_get_32();
}

static uint32_t prv_random32(void *ctx)
{
    (void)ctx;
    return sys_rand32_get();
}

/* GET_TIME and session start times: the sample clock (HFXO timer), the
 * same base as block and preview times, not the uptime clock (LFXO), which
 * drifts from it (handoff.md section 11, 2026-12-25). */
static int64_t prv_now_us(void *ctx, bool *synced)
{
    (void)ctx;
    return timebase_from_local(sampling_local_us(), synced);
}

/*
 * SYNC_BEACON (step 9b, method D): find this link's own anchor of the
 * beacon's event and map it onto the sample clock, giving the pair (node
 * local time, receiver time) of one instant. Step 9c: the pair goes to the
 * node clock (timebase_beacon(): acquire, lock, track, holdover). A
 * queue-time beacon (flags bit 7, method B) is not a pair: ignored.
 */
static uint32_t s_beacons;
static uint32_t s_beacons_unmatched;
static uint8_t  s_sync_state;

static const char *const s_state_name[] = { "none", "acquiring", "locked" };

static void prv_sync_beacon(void *ctx, const proto_beacon_t *b)
{
    timebase_info_t info;
    uint64_t        anchor_us = 0U;
    int64_t         t_node    = 0;
    bool            paired;

    (void)ctx;
    paired = ((b->flags & PROTO_BEACON_QUEUE_TIME) == 0U) &&
             anchor_find(b->event_counter, &anchor_us) &&
             anchor_to_local(anchor_us, &t_node);
    s_beacons++;
    if (!paired)
    {
        s_beacons_unmatched++;
        return;
    }
    timebase_beacon(t_node, b->central_us, b->epoch, b->boot_id,
                    sampling_local_us(), &info);
    if ((info.state != s_sync_state) || (info.result == SC_RES_DROPPED))
    {
        LOG_INF("clock %s (%s), receiver 0x%08x epoch %u, %u pairs, "
                "rms %d ns, rate %d ppb, error %d ns",
                s_state_name[info.state],
                (info.result == SC_RES_DROPPED) ? "receiver changed" : "beacon",
                (unsigned int)b->boot_id, (unsigned int)b->epoch,
                (unsigned int)info.n, (int)(info.rms_us * 1000.0),
                (int)(info.rate * 1.0e9), (int)(info.err_us * 1000.0));
        s_sync_state = info.state;
    }
    if (IS_ENABLED(CONFIG_SISMO_ANCHOR_SPIKE_LOG))
    {
        LOG_INF("BCN seq %u ev %u central %lld node %lld age %lld epoch %u "
                "flags 0x%02x boot 0x%08x unmatched %u res %d state %u n %u "
                "err %d ns rms %d ns rate %d ppb spread %d ppb",
                (unsigned int)b->seq, (unsigned int)b->event_counter,
                (long long)b->central_us, (long long)t_node,
                (long long)(sampling_local_us() - t_node),
                (unsigned int)b->epoch, (unsigned int)b->flags,
                (unsigned int)b->boot_id, (unsigned int)s_beacons_unmatched,
                (int)info.result, (unsigned int)info.state,
                (unsigned int)info.n, (int)(info.err_us * 1000.0),
                (int)(info.rms_us * 1000.0), (int)(info.rate * 1.0e9),
                (int)(fmin(info.spread, 1.0e-3) * 1.0e9));
    }
}

static void prv_clock_session(void *ctx, bool recording, bool synced)
{
    (void)ctx;
    timebase_session(recording, synced);
}

static int32_t prv_sampling_start(void *ctx, uint16_t rate_hz, uint8_t range)
{
    int32_t rc;

    (void)ctx;
    /* Normally already set by the SET_RATE / SET_RANGE save. */
    rc = sampling_configure(rate_hz, range);
    if (rc == 0)
    {
        recorder_attach();
    }
    return rc;
}

static void prv_set_start_at(void *ctx, int64_t start_at_us)
{
    (void)ctx;
    recorder_set_start_at(start_at_us);
}

static void prv_sampling_stop(void *ctx)
{
    (void)ctx;
    recorder_detach();
}

static int32_t prv_read_environment(void *ctx, proto_env_t *env)
{
    int32_t milli = 0;

    (void)ctx;
    (void)memset(env, 0, sizeof(*env));
    /* The nRF5340 TEMP peripheral belongs to the network core: no die
     * temperature on the application core. */
    env->die_centi_c    = PS_DIE_UNAVAILABLE;
    env->humidity_state = 1U;  /* SHT40 not fitted */
    if (temp_sensor_read(&milli) == 0)
    {
        env->temp_source  = 1U;
        env->temp_centi_c = (int16_t)(milli / 10);
        return 0;
    }
    return -ENODEV;
}

static int32_t prv_self_test(void *ctx, proto_selftest_t *res)
{
    adxl313_id_t     id;
    sampling_stats_t a;
    sampling_stats_t b;
    uint8_t          blk[16];
    int32_t          milli;
    const log_store_t *st = s_ctx.store;

    (void)ctx;
    (void)memset(res, 0, sizeof(*res));

    if ((sampling_read_id(&id) != 0) ||
        (id.devid_0 != ADXL313_DEVID_0_VAL) ||
        (id.devid_1 != ADXL313_DEVID_1_VAL) ||
        (id.part_id != ADXL313_PART_ID_VAL))
    {
        res->failed_mask |= (uint16_t)BIT(0);
    }
    res->adxl_devid_ad  = id.devid_0;
    res->adxl_devid_mst = id.devid_1;
    res->adxl_partid    = id.part_id;

    /* Data flowing: samples arrive within 20 ms (64 at 3200 Hz). */
    sampling_stats_get(&a);
    (void)k_msleep(PS_SELFTEST_WAIT_MS);
    sampling_stats_get(&b);
    if ((b.samples <= a.samples) || (b.bus_errors != a.bus_errors))
    {
        res->failed_mask |= (uint16_t)BIT(1);
    }

#if defined(CONFIG_FLASH_JESD216_API)
    if (flash_read_jedec_id(DEVICE_DT_GET(PS_LOG_FLASH_NODE),
                            res->flash_jedec_id) != 0)
    {
        res->failed_mask |= (uint16_t)BIT(2);
    }
#if PS_HAS_JEDEC
    else
    {
        static const uint8_t exp[] = DT_PROP(PS_LOG_FLASH_NODE, jedec_id);

        if (memcmp(res->flash_jedec_id, exp, sizeof(exp)) != 0)
        {
            res->failed_mask |= (uint16_t)BIT(2);
        }
    }
#endif
#else
    res->failed_mask |= (uint16_t)BIT(2);
#endif

    if ((st == NULL) || (st->flash->read(st->flash->ctx, 0U, blk,
                                         sizeof(blk)) != 0))
    {
        res->failed_mask |= (uint16_t)BIT(3);
    }
    if (temp_sensor_read(&milli) != 0)
    {
        res->failed_mask |= (uint16_t)BIT(4);
    }
    if ((st == NULL) || !st->index.valid)
    {
        res->failed_mask |= (uint16_t)BIT(5);
    }
    res->humidity_present = 0U;
    return 0;
}

static int32_t prv_config_save(void *ctx, const proto_config_t *cfg)
{
    int     rc;
    int32_t src;

    (void)ctx;
    recorder_set_identity(cfg->node_id, cfg->wheel);
    /* Rate and range changes are refused while recording, so the sensor
     * can follow at once (main's rate check and the preview see it). */
    src = sampling_configure(cfg->rate_hz, cfg->range);
    if (src != 0)
    {
        LOG_ERR("sampling reconfigure failed (%d)", src);
    }
    rc = settings_save_one(PS_SETTINGS_KEY, cfg, sizeof(*cfg));
    if (rc != 0)
    {
        LOG_ERR("settings save failed (%d)", rc);
    }
    return ((rc != 0) || (src != 0)) ? -EIO : 0;
}

static int32_t prv_get_time(void *ctx, proto_time_t *t)
{
    bool              synced = false;
    int64_t           local  = sampling_local_us();
    timebase_status_t st;

    (void)ctx;
    timebase_status(local, &st);
    t->now_us             = timebase_from_local(local, &synced);
    t->sync_state         = st.state;
    t->last_correction_us = st.last_correction_us;
    t->ms_since_sync      = st.ms_since_sync;
    t->rate_ppb           = st.rate_ppb;
    t->slew_ppb           = st.slew_ppb;
    return 0;
}

static void prv_reboot_handler(struct k_work *work)
{
    (void)work;
    sys_reboot(SYS_REBOOT_COLD);
}

static void prv_reboot(void *ctx)
{
    (void)ctx;
    (void)k_work_schedule(&s_reboot_work, K_MSEC(PS_REBOOT_DELAY_MS));
}

/* DFU mode (step 10b): the preview stops (prv_follow_state), recording is
 * refused by proto_cmd. */
static void prv_enter_dfu(void *ctx)
{
    (void)ctx;
    LOG_INF("DFU mode");
}

/* ---- Transport --------------------------------------------------------- */

static void prv_send_usb(const uint8_t *frame, size_t len)
{
    size_t n = 0U;

    s_enc[0] = 0x00U;  /* lets a host that just opened the port resync */
    if (proto_cobs_encode(frame, len, &s_enc[1], sizeof(s_enc) - 2U, &n) !=
        PROTO_FRAME_OK)
    {
        return;
    }
    s_enc[n + 1U] = 0x00U;
    if (usb_transport_write(s_enc, n + 2U, K_MSEC(PS_TX_TIMEOUT_MS)) != 0)
    {
        LOG_DBG("USB frame dropped (no host reading)");
    }
}

static void prv_handle_usb_frame(size_t enc_len)
{
    size_t frame_len = 0U;
    size_t rsp_len   = 0U;
    bool   send;

    if (proto_cobs_decode(s_rx_enc, enc_len, s_rx_frame, sizeof(s_rx_frame),
                          &frame_len) != PROTO_FRAME_OK)
    {
        return;
    }
    (void)recorder_lock();
    send = proto_handle(&s_ctx, PROTO_TRANSPORT_USB, PS_USB_MAX_FRAME,
                        s_rx_frame, frame_len, s_rsp, sizeof(s_rsp),
                        &rsp_len);
    recorder_unlock();
    if (send)
    {
        prv_send_usb(s_rsp, rsp_len);
    }
}

static void prv_poll_usb(void)
{
    uint8_t tmp[64];
    size_t  n;
    size_t  i;
    size_t  enc_len;

    do
    {
        n = usb_transport_read(tmp, sizeof(tmp));
        for (i = 0U; i < n; i++)
        {
            if (proto_cobs_rx_feed(&s_cobs, tmp[i], &enc_len))
            {
                prv_handle_usb_frame(enc_len);
            }
        }
    } while (n > 0U);
}

/* BLE frame size for this connection, at most the response buffer. */
static size_t prv_ble_max_frame(void)
{
    size_t mf = ble_transport_max_frame();

    return (mf > sizeof(s_rsp)) ? sizeof(s_rsp) : mf;
}

static void prv_poll_ble(void)
{
    size_t n;
    size_t mf;
    size_t rsp_len = 0U;
    bool   send;
    int32_t rc;

    if (!s_ble_ok)
    {
        return;
    }
    while ((n = ble_transport_read(s_ble_rx, sizeof(s_ble_rx))) > 0U)
    {
        mf = prv_ble_max_frame();
        if (mf == 0U)
        {
            continue;   /* disconnected since the write */
        }
        (void)recorder_lock();
        send = proto_handle(&s_ctx, PROTO_TRANSPORT_BLE, mf, s_ble_rx, n,
                            s_rsp, sizeof(s_rsp), &rsp_len);
        recorder_unlock();
        if (send)
        {
            rc = ble_transport_send(BLE_CH_RESPONSE, s_rsp, rsp_len,
                                    K_MSEC(PS_TX_TIMEOUT_MS));
            if (rc != 0)
            {
                LOG_DBG("BLE response dropped (%d)", rc);
            }
        }
    }
}

/* Send the next bulk event if there is room. Returns true while a
 * download is running. */
static bool prv_pump_bulk(void)
{
    size_t len = 0U;
    bool   send;
    uint8_t tr = s_ctx.bulk.transport;

    if (!s_ctx.bulk.active)
    {
        return false;
    }
    if (tr == PROTO_TRANSPORT_USB)
    {
        if (usb_transport_tx_space() < PS_ENC_MAX)
        {
            usb_transport_wait_tx(K_MSEC(10));
            return true;
        }
    }
    else if (!ble_transport_tx_ready(BLE_CH_BULK))
    {
        /* Full, not subscribed or disconnected: if it lasts, proto_tick
         * cancels the download (PROTO_BULK_STALL_MS). */
        ble_transport_wait_tx(K_MSEC(10));
        return true;
    }
    else
    {
        /* room for one notification */
    }

    (void)recorder_lock();
    send = proto_bulk_next(&s_ctx, tr, s_rsp, sizeof(s_rsp), &len);
    recorder_unlock();
    if (send)
    {
        if (tr == PROTO_TRANSPORT_USB)
        {
            prv_send_usb(s_rsp, len);
        }
        else
        {
            (void)ble_transport_send(BLE_CH_BULK, s_rsp, len,
                                     K_MSEC(PS_TX_TIMEOUT_MS));
        }
    }
    return s_ctx.bulk.active;
}

/* Things that follow the protocol state: the preview settings and on/off
 * (P-4: paused while any download runs), the advertised name. */
static void prv_follow_state(void)
{
    static bool     s_was_bulk;
    static uint32_t s_bulk_ms;
    static bool     s_was_dfu;
    pv_config_t     pv;

    if (s_ctx.dfu_mode != s_was_dfu)
    {
        s_was_dfu = s_ctx.dfu_mode;
        if (!s_was_dfu)
        {
            LOG_INF("DFU mode left (no DFU_SMP for %u s)",
                    (unsigned int)(PROTO_DFU_IDLE_MS / 1000U));
        }
    }

    if (s_ctx.bulk.active != s_was_bulk)
    {
        s_was_bulk = s_ctx.bulk.active;
        if (s_was_bulk)
        {
            s_bulk_ms = k_uptime_get_32();
            LOG_INF("download over %s: %u blocks",
                    (s_ctx.bulk.transport == PROTO_TRANSPORT_USB) ? "USB" :
                                                                   "BLE",
                    (unsigned int)(s_ctx.bulk.end_block -
                                   s_ctx.bulk.next_block));
        }
        else
        {
            LOG_INF("download ended: %u blocks in %u ms",
                    (unsigned int)s_ctx.bulk.sent,
                    (unsigned int)(k_uptime_get_32() - s_bulk_ms));
        }
    }

    pv.mode        = s_ctx.cfg.preview_mode;
    pv.axes        = s_ctx.cfg.preview_axes;
    pv.fft_max_hz  = s_ctx.cfg.fft_max_hz;
    pv.fft_scale   = s_ctx.cfg.fft_scale;
    pv.raw_rate_hz = s_ctx.cfg.raw_rate_hz;
    preview_set_config(&pv);
    preview_set_active(s_ble_ok && (pv.mode != PV_MODE_OFF) &&
                       !s_ctx.bulk.active && !s_ctx.dfu_mode &&
                       ble_transport_subscribed(BLE_CH_PREVIEW));
    if (s_ble_ok)
    {
        ble_security_tick();
        ble_transport_set_node_id(s_ctx.cfg.node_id);
        /* Short interval for a download or a firmware update over BLE
         * (one SMP chunk per round trip, step 10b-3). */
        ble_transport_set_fast((s_ctx.bulk.active &&
                                (s_ctx.bulk.transport == PROTO_TRANSPORT_BLE)) ||
                               (s_ctx.dfu_mode &&
                                (s_ctx.dfu_transport == PROTO_TRANSPORT_BLE)));
    }
}

static void prv_thread(void *p1, void *p2, void *p3)
{
    uint32_t last_tick = k_uptime_get_32();
    uint32_t now;
    uint32_t stalls;
    bool     bulk      = false;

    (void)p1;
    (void)p2;
    (void)p3;

    for (;;)
    {
        (void)k_sem_take(&s_rx_sem, bulk ? K_NO_WAIT : K_MSEC(PS_TICK_MS));
        prv_poll_usb();
        prv_poll_ble();

        now = k_uptime_get_32();
        if ((now - last_tick) >= PS_TICK_MS)
        {
            last_tick = now;
            stalls    = s_ctx.bulk_stalls;
            (void)recorder_lock();
            proto_tick(&s_ctx);
            recorder_unlock();
            if (s_ctx.bulk_stalls != stalls)
            {
                LOG_WRN("download cancelled: host stopped reading for %u ms",
                        (unsigned int)PROTO_BULK_STALL_MS);
            }
        }

        bulk = prv_pump_bulk();
        prv_follow_state();
    }
}

/* ---- Public API -------------------------------------------------------- */

int32_t proto_service_load_config(proto_config_t *cfg)
{
    int rc;

    if (cfg == NULL)
    {
        return -EINVAL;
    }
    proto_config_default(cfg);
    rc = settings_subsys_init();
    if (rc == 0)
    {
        rc = settings_load_subtree("sismo");
    }
    if (rc != 0)
    {
        LOG_ERR("settings unavailable (%d): defaults", rc);
    }
    else if (s_cfg_found)
    {
        *cfg = s_cfg_loaded;
    }
    else
    {
        LOG_INF("no saved configuration: defaults");
    }
    s_cfg_loaded = *cfg;
    LOG_INF("config: %u Hz, range code %u, node %u, wheel %u", cfg->rate_hz,
            cfg->range, cfg->node_id, cfg->wheel);
    return (int32_t)rc;
}

int32_t proto_service_start(void)
{
    static const char extra[] = STRINGIFY(APP_EXTRAVERSION);
    static const char hash[]  = STRINGIFY(APP_BUILD_VERSION);
    proto_version_t   ver;
    proto_ops_t       ops;
    log_store_t      *st;
    int32_t           rc;

    /* Fixed 8-byte fields, zero-padded; the git hash is cut to 8. */
    (void)memset(&ver, 0, sizeof(ver));
    ver.major = (uint8_t)APP_VERSION_MAJOR;
    ver.minor = (uint8_t)APP_VERSION_MINOR;
    ver.patch = (uint8_t)APP_PATCHLEVEL;
    (void)memcpy(ver.extra, extra, MIN(sizeof(ver.extra), sizeof(extra) - 1U));
    (void)memcpy(ver.git_hash, hash,
                 MIN(sizeof(ver.git_hash), sizeof(hash) - 1U));

    (void)memset(&ops, 0, sizeof(ops));
    ops.uptime_ms        = prv_uptime_ms;
    ops.random32         = prv_random32;
    ops.now_us           = prv_now_us;
    ops.sampling_start   = prv_sampling_start;
    ops.sampling_stop    = prv_sampling_stop;
    ops.set_start_at     = prv_set_start_at;
    ops.read_environment = prv_read_environment;
    ops.self_test        = prv_self_test;
    ops.config_save      = prv_config_save;
    ops.get_time         = prv_get_time;
    ops.reboot           = prv_reboot;
    ops.sync_beacon      = prv_sync_beacon;
    ops.clock_session    = prv_clock_session;
    /* BLE bonds and pairing window (step 10a); USB only for the changing
     * ones, which proto_cmd enforces. */
    ops.pair_open        = ble_security_pair_open;
    ops.bond_list        = ble_security_bond_list;
    ops.unpair           = ble_security_unpair;
    /* Firmware update (step 10b, docs/dfu.md): DFU mode and SMP. */
    if (dfu_smp_init() == 0)
    {
        ops.enter_dfu = prv_enter_dfu;
        ops.dfu_smp   = dfu_smp_request;
    }

    k_work_init_delayable(&s_reboot_work, prv_reboot_handler);
    proto_cobs_rx_init(&s_cobs, s_rx_enc, sizeof(s_rx_enc));

    recorder_set_identity(s_cfg_loaded.node_id, s_cfg_loaded.wheel);
    st = recorder_lock();
    rc = proto_init(&s_ctx, st, &ops, &s_cfg_loaded, &ver);
    recorder_unlock();
    if (rc != 0)
    {
        LOG_ERR("protocol init failed (%d)", rc);
        return rc;
    }

    rc = usb_transport_init(&s_rx_sem);
    if (rc != 0)
    {
        return rc;
    }
    /* BLE failing leaves USB working. */
    s_ble_ok = (ble_transport_init(&s_rx_sem, s_cfg_loaded.node_id) == 0);
    if (!s_ble_ok)
    {
        LOG_ERR("BLE transport not available");
    }

    k_thread_create(&s_thread, s_stack, K_THREAD_STACK_SIZEOF(s_stack),
                    prv_thread, NULL, NULL, NULL, PS_PRIORITY, 0, K_NO_WAIT);
    (void)k_thread_name_set(&s_thread, "protocol");
    return 0;
}
