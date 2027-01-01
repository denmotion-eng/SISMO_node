/**
 * @file    proto_cmd.h
 * @brief   Command parser and handlers (docs/protocol.md 5), shared by the
 *          BLE and USB transports.
 *
 * Hardware lives behind proto_ops_t hooks so the whole command set runs on
 * native_sim. A NULL hook makes its command answer UNSUPPORTED.
 *
 * Not thread-safe: the caller serialises proto_handle(), proto_tick() and
 * proto_bulk_next() (one protocol thread in the firmware).
 */

#ifndef PROTO_CMD_H
#define PROTO_CMD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "log_store.h"
#include "proto_defs.h"
#include "proto_frame.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Transports, each with its own retry cache. */
#define PROTO_TRANSPORT_USB     (0U)
#define PROTO_TRANSPORT_BLE     (1U)
#define PROTO_TRANSPORT_COUNT   (2U)

/** Retried state-changing requests within this window are not re-run. */
#define PROTO_RETRY_WINDOW_MS   (5000U)
/** ERASE_ALL_PREPARE nonce lifetime. */
#define PROTO_NONCE_LIFETIME_MS (10000U)

/** Scale in full-resolution mode, used for every range. */
#define PROTO_LSB_PER_G         (1024U)

typedef struct
{
    uint8_t  temp_source;     /**< 0 none, 1 TMP1075, 2 nRF die       */
    int16_t  temp_centi_c;
    int16_t  die_centi_c;
    uint8_t  humidity_state;  /**< 0 OK, 1 not present, 2 error       */
    uint16_t rh_centi_pct;
} proto_env_t;

typedef struct
{
    uint16_t failed_mask;
    uint8_t  adxl_devid_ad;
    uint8_t  adxl_devid_mst;
    uint8_t  adxl_partid;
    uint8_t  flash_jedec_id[3];
    uint8_t  humidity_present;
} proto_selftest_t;

typedef struct
{
    int64_t  now_us;
    uint8_t  sync_state;      /**< PROTO_SYNC_*: none, acquiring, locked */
    int32_t  last_correction_us;
    uint32_t ms_since_sync;
    int32_t  rate_ppb;        /**< Rate applied to follow the receiver; INT32_MIN none */
    int32_t  slew_ppb;        /**< Its tracking slew; INT32_MIN none                 */
} proto_time_t;

/** Persisted configuration (Zephyr settings in the firmware). */
typedef struct
{
    uint16_t rate_hz;
    uint8_t  range;
    uint8_t  node_id;
    uint8_t  wheel;
    uint8_t  preview_mode;    /**< 0 off, 1 FFT, 2 decimated raw     */
    uint8_t  preview_axes;    /**< bit 0 x, 1 y, 2 z                 */
    uint16_t fft_max_hz;
    uint8_t  fft_scale;       /**< 0 linear, 1 log                   */
    uint16_t raw_rate_hz;
} proto_config_t;

typedef struct
{
    uint8_t major;
    uint8_t minor;
    uint8_t patch;
    char    extra[8];
    char    git_hash[8];
} proto_version_t;

/** A SYNC_BEACON (20-byte form, docs/protocol.md 5.5): "event event_counter
 *  of this link was at receiver time central_us". */
typedef struct
{
    int64_t  central_us;
    uint32_t seq;
    uint16_t event_counter;
    uint8_t  epoch;
    uint8_t  flags;
    uint32_t boot_id;
} proto_beacon_t;

/** BLE bonds and pairing window (BOND_LIST, step 10a). */
typedef struct
{
    uint8_t  count;
    uint16_t window_s_left;   /**< 0: the pairing window is closed     */
    uint8_t  link_security;   /**< PROTO_LINK_*                        */
    uint8_t  addr[PROTO_BONDS_MAX][PROTO_BT_ADDR_LEN]; /**< u8[6], type */
} proto_bonds_t;

/** Hardware and system hooks. uptime_ms and random32 are required. */
typedef struct
{
    uint32_t (*uptime_ms)(void *ctx);
    uint32_t (*random32)(void *ctx);
    /** Current time for session start; *synced tells the time base. */
    int64_t  (*now_us)(void *ctx, bool *synced);
    int32_t  (*sampling_start)(void *ctx, uint16_t rate_hz, uint8_t range);
    void     (*sampling_stop)(void *ctx);
    int32_t  (*read_environment)(void *ctx, proto_env_t *env);
    int32_t  (*self_test)(void *ctx, proto_selftest_t *res);
    int32_t  (*config_save)(void *ctx, const proto_config_t *cfg);
    void     (*sync_beacon)(void *ctx, const proto_beacon_t *b);
    int32_t  (*get_time)(void *ctx, proto_time_t *t);
    /** A session starts (synced: on receiver time) or stops (step 9c). */
    void     (*clock_session)(void *ctx, bool recording, bool synced);
    /** Before sampling_start: drop samples timed before start_at_us (log
     *  time base); 0 keeps every sample (step R7). */
    void     (*set_start_at)(void *ctx, int64_t start_at_us);
    /** Pairing window (step 10a): open for window_s seconds, 0 closes;
     *  *left gets the seconds left. */
    int32_t  (*pair_open)(void *ctx, uint16_t window_s, uint16_t *left);
    int32_t  (*bond_list)(void *ctx, proto_bonds_t *bonds);
    /** Delete a bond (addr: u8[6] + type; type PROTO_UNPAIR_ALL = every
     *  bond), disconnecting it. -ENOENT if unknown; *left: bonds left. */
    int32_t  (*unpair)(void *ctx, const uint8_t *addr, uint8_t *left);
    void     (*reboot)(void *ctx);     /**< Must defer ~100 ms        */
    /** DFU mode entered (step 10b); NULL: ENTER_DFU answers UNSUPPORTED. */
    void     (*enter_dfu)(void *ctx);
    /** One SMP packet (DFU_SMP, DFU mode only): its SMP reply in rsp, at
     *  most cap bytes. 0 OK, -ENOMEM no SMP buffer free (BUSY), other
     *  negative values an internal error. */
    int32_t  (*dfu_smp)(void *ctx, const uint8_t *req, size_t len,
                        uint8_t *rsp, size_t cap, size_t *rsp_len);
    void     *ctx;
} proto_ops_t;

typedef struct
{
    bool     valid;
    uint8_t  id;
    uint8_t  seq;
    uint32_t time_ms;
    uint16_t len;
    uint8_t  frame[32];
} proto_cache_t;

typedef struct
{
    bool     active;
    bool     abort;
    uint8_t  transport;
    uint8_t  evt_seq;
    uint32_t next_block;
    uint32_t end_block;      /**< One past the last block to send    */
    uint32_t sent;
    uint16_t offset;         /**< In the current block               */
    uint16_t chunk_len;
    bool     loaded;         /**< buf holds next_block               */
    uint32_t last_ms;        /**< Uptime of the last chunk handed out */
    uint8_t  buf[LOG_BLOCK_SIZE];
} proto_bulk_t;

typedef struct
{
    log_store_t     *store;
    proto_ops_t      ops;
    proto_config_t   cfg;
    proto_version_t  version;

    bool             nonce_valid;
    uint32_t         nonce;
    uint32_t         nonce_ms;

    bool             stop_at_valid;
    uint32_t         stop_at_ms;
    int64_t          start_at_us;   /**< Scheduled start, 0 none (R7)    */

    uint8_t          start_flags;   /**< Of the last REC_START(_ALL)    */

    proto_cache_t    cache[PROTO_TRANSPORT_COUNT];
    proto_bulk_t     bulk;
    uint32_t         bulk_stalls;   /**< Downloads cancelled by stall    */

    /* DFU mode (step 10b, docs/dfu.md 5): entered by ENTER_DFU, left on
     * reset or PROTO_DFU_IDLE_MS after the last ENTER_DFU or DFU_SMP. */
    bool             dfu_mode;
    uint32_t         dfu_last_ms;
    /** Transport of the last ENTER_DFU or DFU_SMP: over BLE the node asks
     *  for the short connection interval while in DFU mode (step 10b-3). */
    uint8_t          dfu_transport;
} proto_ctx_t;

/** Initialise; cfg is the persisted configuration loaded by the caller. */
int32_t proto_init(proto_ctx_t *ctx, log_store_t *store,
                   const proto_ops_t *ops, const proto_config_t *cfg,
                   const proto_version_t *version);

/** Default configuration (3200 Hz, +/-2 g, FFT preview 0-200 Hz). */
void proto_config_default(proto_config_t *cfg);

/**
 * Handle one received frame. max_frame is the transport's maximum frame
 * length (<= rsp_cap). Returns true if *rsp_len bytes of rsp must be sent;
 * false for dropped frames (bad CRC or length) and SYNC_BEACON.
 */
bool proto_handle(proto_ctx_t *ctx, uint8_t transport, size_t max_frame,
                  const uint8_t *frame, size_t len,
                  uint8_t *rsp, size_t rsp_cap, size_t *rsp_len);

/** Periodic work: duration-limited sessions, log full, stalled downloads
 *  (PROTO_BULK_STALL_MS). Call every ~100 ms. */
void proto_tick(proto_ctx_t *ctx);

/**
 * Next bulk download event for this transport (BULK_DATA, then BULK_END).
 * Returns true if *len bytes of buf must be sent.
 */
bool proto_bulk_next(proto_ctx_t *ctx, uint8_t transport, uint8_t *buf,
                     size_t cap, size_t *len);

#ifdef __cplusplus
}
#endif

#endif /* PROTO_CMD_H */
