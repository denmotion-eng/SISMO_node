/**
 * @file    ble_transport.c
 * @brief   BLE GATT transport for the command protocol (plan step 8).
 *
 * Service UUID 60160001-02fa-4f83-9fde-2e1481c4853a; characteristics
 * 6016000n-... with n = 2 command, 3 response, 4 preview, 5 bulk
 * (docs/protocol.md 3.2).
 *
 * Threads: GATT writes arrive in the Bluetooth RX thread and are queued
 * (s_rx_q) for the protocol thread. Notifications are sent from the
 * protocol thread (responses, bulk) and the preview thread; s_inflight
 * counts those the stack still holds. A notification sent on an older
 * connection carries that connection's generation, so its late callback
 * cannot free a slot of the current one.
 *
 * Security (step 10a, docs/security.md 3): Command writes and the three
 * CCCs need an encrypted link. While the pairing window is closed the node
 * advertises with the filter accept list for connections, filled from its
 * bonds (ble_security.c); scan requests stay open, so scanners still see it.
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/atomic.h>

#include "ble_transport.h"
#include "ble_security.h"
#include "anchor.h"

LOG_MODULE_REGISTER(ble_transport, LOG_LEVEL_INF);

/* Notifications the stack may hold for us: below CONFIG_BT_CONN_TX_MAX
 * and CONFIG_BT_ATT_TX_COUNT, so bt_gatt_notify_cb() never waits. */
#define BLE_TX_SLOTS        (8)
#define BLE_RX_DEPTH        (8U)
#define BLE_ATT_OVERHEAD    (3U)
#define BLE_NAME_MAX        (16U)

/* Advertising interval 100-150 ms (BT_GAP_ADV_FAST_INT_*_2). Open to all
 * while the pairing window is open; else connections from bonds only. */
#define BLE_ADV_PARAM \
    BT_LE_ADV_PARAM(BT_LE_ADV_OPT_CONN, BT_GAP_ADV_FAST_INT_MIN_2, \
                    BT_GAP_ADV_FAST_INT_MAX_2, NULL)
#define BLE_ADV_PARAM_BONDED \
    BT_LE_ADV_PARAM(BT_LE_ADV_OPT_CONN | BT_LE_ADV_OPT_FILTER_CONN, \
                    BT_GAP_ADV_FAST_INT_MIN_2, BT_GAP_ADV_FAST_INT_MAX_2, \
                    NULL)

#define BLE_UUID(n) \
    BT_UUID_128_ENCODE(0x60160000U + (n), 0x02faU, 0x4f83U, 0x9fdeU, \
                       0x2e1481c4853aULL)

static const struct bt_uuid_128 s_uuid_svc  = BT_UUID_INIT_128(BLE_UUID(1U));
static const struct bt_uuid_128 s_uuid_cmd  = BT_UUID_INIT_128(BLE_UUID(2U));
static const struct bt_uuid_128 s_uuid_rsp  = BT_UUID_INIT_128(BLE_UUID(3U));
static const struct bt_uuid_128 s_uuid_prev = BT_UUID_INIT_128(BLE_UUID(4U));
static const struct bt_uuid_128 s_uuid_bulk = BT_UUID_INIT_128(BLE_UUID(5U));

typedef struct
{
    uint16_t len;
    uint8_t  data[BLE_RX_FRAME_MAX];
} ble_rx_msg_t;

K_MSGQ_DEFINE(s_rx_q, sizeof(ble_rx_msg_t), BLE_RX_DEPTH, 4);
static K_SEM_DEFINE(s_tx_sem, 0, 1);

static struct k_sem     *s_rx_sem;
static struct k_spinlock s_lock;
static struct bt_conn   *s_conn;        /* under s_lock */
static atomic_t          s_mtu;         /* ATT MTU, 0 when not connected */
static atomic_t          s_inflight;
static atomic_t          s_gen;         /* connection generation         */
static atomic_t          s_subscribed;  /* bit per ble_channel_t         */
static uint8_t           s_node_id;
static char              s_name[BLE_NAME_MAX];
static struct k_work     s_adv_work;
static uint32_t          s_rx_drops;
static bool              s_fast;        /* short interval asked for     */
/* Set by a disconnection: the next recycled connection object restarts
 * advertising. Not on every recycle: stopping connectable advertising frees
 * the advertiser's connection object too, and restarting from that looped
 * (seen in step 10a, a restart every ~16 ms). */
static atomic_t          s_adv_after_disc;

/* ---- GATT service ------------------------------------------------------ */

static ssize_t prv_cmd_write(struct bt_conn *conn,
                             const struct bt_gatt_attr *attr,
                             const void *buf, uint16_t len, uint16_t offset,
                             uint8_t flags)
{
    ble_rx_msg_t msg;

    (void)conn;
    (void)attr;
    (void)flags;
    if (offset != 0U)
    {
        return BT_GATT_ERR(BT_ATT_ERR_INVALID_OFFSET);
    }
    if ((len == 0U) || (len > BLE_RX_FRAME_MAX))
    {
        return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
    }
    msg.len = len;
    (void)memcpy(msg.data, buf, len);
    if (k_msgq_put(&s_rx_q, &msg, K_NO_WAIT) != 0)
    {
        s_rx_drops++;   /* host retries after its timeout */
    }
    if (s_rx_sem != NULL)
    {
        k_sem_give(s_rx_sem);
    }
    return (ssize_t)len;
}

static void prv_ccc(ble_channel_t ch, uint16_t value)
{
    if (value == BT_GATT_CCC_NOTIFY)
    {
        (void)atomic_set_bit(&s_subscribed, (int)ch);
    }
    else
    {
        (void)atomic_clear_bit(&s_subscribed, (int)ch);
    }
    LOG_INF("channel %d notifications %s", (int)ch,
            (value == BT_GATT_CCC_NOTIFY) ? "on" : "off");
}

static void prv_rsp_ccc(const struct bt_gatt_attr *attr, uint16_t value)
{
    (void)attr;
    prv_ccc(BLE_CH_RESPONSE, value);
}

static void prv_prev_ccc(const struct bt_gatt_attr *attr, uint16_t value)
{
    (void)attr;
    prv_ccc(BLE_CH_PREVIEW, value);
}

static void prv_bulk_ccc(const struct bt_gatt_attr *attr, uint16_t value)
{
    (void)attr;
    prv_ccc(BLE_CH_BULK, value);
}

BT_GATT_SERVICE_DEFINE(s_svc,
    BT_GATT_PRIMARY_SERVICE(&s_uuid_svc),
    BT_GATT_CHARACTERISTIC(&s_uuid_cmd.uuid,
                           BT_GATT_CHRC_WRITE_WITHOUT_RESP |
                           BT_GATT_CHRC_WRITE,
                           BT_GATT_PERM_WRITE_ENCRYPT, NULL, prv_cmd_write,
                           NULL),
    BT_GATT_CHARACTERISTIC(&s_uuid_rsp.uuid, BT_GATT_CHRC_NOTIFY,
                           BT_GATT_PERM_NONE, NULL, NULL, NULL),
    BT_GATT_CCC(prv_rsp_ccc, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE_ENCRYPT),
    BT_GATT_CHARACTERISTIC(&s_uuid_prev.uuid, BT_GATT_CHRC_NOTIFY,
                           BT_GATT_PERM_NONE, NULL, NULL, NULL),
    BT_GATT_CCC(prv_prev_ccc, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE_ENCRYPT),
    BT_GATT_CHARACTERISTIC(&s_uuid_bulk.uuid, BT_GATT_CHRC_NOTIFY,
                           BT_GATT_PERM_NONE, NULL, NULL, NULL),
    BT_GATT_CCC(prv_bulk_ccc, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE_ENCRYPT),
);

/* Value attributes of the notify characteristics, by ble_channel_t:
 * [0] service, [1-2] command, [3-5] response, [6-8] preview, [9-11] bulk. */
static const struct bt_gatt_attr *prv_attr(ble_channel_t ch)
{
    static const uint8_t idx[BLE_CH_COUNT] = { 4U, 7U, 10U };

    return &s_svc.attrs[idx[ch]];
}

/* ---- Advertising ------------------------------------------------------- */

/* Scan response: the service UUID, so centrals can filter on it. */
static const struct bt_data s_sd[] = {
    BT_DATA_BYTES(BT_DATA_UUID128_ALL, BLE_UUID(1U)),
};

static void prv_adv_start(void)
{
    static const uint8_t flags = BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR;
    struct bt_data ad[2];
    int            rc;
    bool           bonds_only;
    uint8_t        n_accept = 0U;

    if (s_node_id == 0U)
    {
        (void)snprintf(s_name, sizeof(s_name), "SISMO");
    }
    else
    {
        (void)snprintf(s_name, sizeof(s_name), "SISMO-%u",
                       (unsigned int)s_node_id);
    }
    rc = bt_set_name(s_name);
    if (rc != 0)
    {
        LOG_WRN("bt_set_name failed (%d)", rc);
    }
    ad[0].type     = BT_DATA_FLAGS;
    ad[0].data_len = 1U;
    ad[0].data     = &flags;
    ad[1].type     = BT_DATA_NAME_COMPLETE;
    ad[1].data_len = (uint8_t)strlen(s_name);
    ad[1].data     = (const uint8_t *)s_name;

    if (ble_security_window_open())
    {
        rc = bt_le_adv_start(BLE_ADV_PARAM, ad, ARRAY_SIZE(ad), s_sd,
                             ARRAY_SIZE(s_sd));
        bonds_only = false;
    }
    else
    {
        /* Not advertising here (stopped by the caller, or not yet started). */
        n_accept = ble_security_fill_accept_list();
        rc = bt_le_adv_start(BLE_ADV_PARAM_BONDED, ad, ARRAY_SIZE(ad), s_sd,
                             ARRAY_SIZE(s_sd));
        bonds_only = true;
    }
    if ((rc != 0) && (rc != -EALREADY))
    {
        LOG_ERR("advertising failed (%d)", rc);
    }
    else if (bonds_only)
    {
        LOG_INF("advertising as %s, %u bonded centrals only", s_name,
                (unsigned int)n_accept);
    }
    else
    {
        LOG_INF("advertising as %s, pairing window open", s_name);
    }
}

static void prv_adv_work(struct k_work *work)
{
    k_spinlock_key_t key;
    bool             connected;

    (void)work;
    key       = k_spin_lock(&s_lock);
    connected = (s_conn != NULL);
    k_spin_unlock(&s_lock, key);
    if (!connected)
    {
        (void)bt_le_adv_stop();
        prv_adv_start();
    }
}

/* ---- Connection -------------------------------------------------------- */

static void prv_connected(struct bt_conn *conn, uint8_t err)
{
    k_spinlock_key_t key;
    int              rc;

    if (err != 0U)
    {
        LOG_WRN("connection failed (0x%02x)", err);
        return;
    }
    key = k_spin_lock(&s_lock);
    if (s_conn == NULL)
    {
        s_conn = bt_conn_ref(conn);
    }
    k_spin_unlock(&s_lock, key);

    (void)atomic_inc(&s_gen);
    atomic_set(&s_inflight, 0);
    atomic_set(&s_subscribed, 0);
    atomic_set(&s_mtu, (atomic_val_t)bt_gatt_get_mtu(conn));
    LOG_INF("connected, ATT MTU %u", (unsigned int)bt_gatt_get_mtu(conn));

    rc = bt_conn_le_phy_update(conn, BT_CONN_LE_PHY_PARAM_2M);
    if (rc != 0)
    {
        LOG_WRN("2M PHY request failed (%d)", rc);
    }
    rc = bt_conn_le_data_len_update(conn, BT_LE_DATA_LEN_PARAM_MAX);
    if (rc != 0)
    {
        LOG_WRN("data length request failed (%d)", rc);
    }
}

static void prv_disconnected(struct bt_conn *conn, uint8_t reason)
{
    k_spinlock_key_t key;
    struct bt_conn  *old = NULL;

    key = k_spin_lock(&s_lock);
    if (s_conn == conn)
    {
        old    = s_conn;
        s_conn = NULL;
    }
    k_spin_unlock(&s_lock, key);
    if (old != NULL)
    {
        bt_conn_unref(old);
    }
    atomic_set(&s_mtu, 0);
    atomic_set(&s_subscribed, 0);
    (void)atomic_inc(&s_gen);
    s_fast = false;   /* a new connection starts at the normal interval */
    anchor_forget();  /* the next link counts its events from 0 */
    atomic_set(&s_adv_after_disc, 1);
    k_sem_give(&s_tx_sem);
    LOG_INF("disconnected (reason 0x%02x)", reason);
}

static void prv_recycled(void)
{
    if (atomic_cas(&s_adv_after_disc, 1, 0))
    {
        (void)k_work_submit(&s_adv_work);
    }
}

static void prv_param_updated(struct bt_conn *conn, uint16_t interval,
                              uint16_t latency, uint16_t timeout)
{
    (void)conn;
    /* interval in 1.25 ms units, timeout in 10 ms units */
    LOG_INF("connection interval %u.%02u ms, latency %u, timeout %u ms",
            (unsigned int)((interval * 125U) / 100U),
            (unsigned int)((interval * 125U) % 100U),
            (unsigned int)latency, (unsigned int)timeout * 10U);
}

static void prv_phy_updated(struct bt_conn *conn,
                            struct bt_conn_le_phy_info *param)
{
    (void)conn;
    LOG_INF("PHY tx %u rx %u (1 = 1M, 2 = 2M)", param->tx_phy,
            param->rx_phy);
}

static void prv_security_changed(struct bt_conn *conn, bt_security_t level,
                                 enum bt_security_err err)
{
    (void)conn;
    if (err != BT_SECURITY_ERR_SUCCESS)
    {
        LOG_WRN("security failed (%d), level %d", (int)err, (int)level);
    }
    else
    {
        LOG_INF("link encrypted, security level %d", (int)level);
    }
}

static void prv_data_len_updated(struct bt_conn *conn,
                                 struct bt_conn_le_data_len_info *info)
{
    (void)conn;
    LOG_INF("data length tx %u B / %u us, rx %u B / %u us",
            info->tx_max_len, info->tx_max_time, info->rx_max_len,
            info->rx_max_time);
}

BT_CONN_CB_DEFINE(s_conn_cb) = {
    .connected           = prv_connected,
    .disconnected        = prv_disconnected,
    .recycled            = prv_recycled,
    .le_param_updated    = prv_param_updated,
    .le_phy_updated      = prv_phy_updated,
    .le_data_len_updated = prv_data_len_updated,
    .security_changed    = prv_security_changed,
};

static void prv_mtu_updated(struct bt_conn *conn, uint16_t tx, uint16_t rx)
{
    (void)tx;
    (void)rx;
    atomic_set(&s_mtu, (atomic_val_t)bt_gatt_get_mtu(conn));
    LOG_INF("ATT MTU %u (max frame %u)", (unsigned int)bt_gatt_get_mtu(conn),
            (unsigned int)(bt_gatt_get_mtu(conn) - BLE_ATT_OVERHEAD));
}

static struct bt_gatt_cb s_gatt_cb = {
    .att_mtu_updated = prv_mtu_updated,
};

/* ---- Transmit ---------------------------------------------------------- */

static void prv_sent(struct bt_conn *conn, void *user_data)
{
    (void)conn;
    if ((atomic_val_t)(uintptr_t)user_data == atomic_get(&s_gen))
    {
        (void)atomic_dec(&s_inflight);
    }
    k_sem_give(&s_tx_sem);
}

static struct bt_conn *prv_conn_get(void)
{
    k_spinlock_key_t key  = k_spin_lock(&s_lock);
    struct bt_conn  *conn = NULL;

    if (s_conn != NULL)
    {
        conn = bt_conn_ref(s_conn);
    }
    k_spin_unlock(&s_lock, key);
    return conn;
}

/* ---- Public API -------------------------------------------------------- */

int32_t ble_transport_init(struct k_sem *rx_sem, uint8_t node_id)
{
    int rc;

    s_rx_sem  = rx_sem;
    s_node_id = node_id;
    k_work_init(&s_adv_work, prv_adv_work);
    bt_gatt_cb_register(&s_gatt_cb);

    (void)ble_security_register();
    rc = bt_enable(NULL);
    if (rc != 0)
    {
        LOG_ERR("Bluetooth enable failed (%d)", rc);
        return (int32_t)rc;
    }
    /* Bonds (step 10a): the settings subsystem is up (proto_service). */
    rc = settings_load_subtree("bt");
    if (rc != 0)
    {
        LOG_ERR("bonds not loaded (%d)", rc);
    }
    ble_security_start();
    /* Anchor point reports (step 9): the node runs on without them. */
    (void)anchor_init();
    prv_adv_start();
    return 0;
}

void ble_transport_adv_refresh(void)
{
    (void)k_work_submit(&s_adv_work);
}

uint8_t ble_transport_link_security(void)
{
    struct bt_conn *conn = prv_conn_get();
    uint8_t         sec  = PROTO_LINK_NONE;

    if (conn != NULL)
    {
        if (bt_conn_get_security(conn) >= BT_SECURITY_L2)
        {
            sec = bt_le_bond_exists(BT_ID_DEFAULT, bt_conn_get_dst(conn)) ?
                  PROTO_LINK_BONDED : PROTO_LINK_ENCRYPTED;
        }
        bt_conn_unref(conn);
    }
    return sec;
}

size_t ble_transport_read(uint8_t *buf, size_t cap)
{
    ble_rx_msg_t msg;

    if ((buf == NULL) || (k_msgq_get(&s_rx_q, &msg, K_NO_WAIT) != 0))
    {
        return 0U;
    }
    if ((size_t)msg.len > cap)
    {
        return 0U;
    }
    (void)memcpy(buf, msg.data, msg.len);
    return (size_t)msg.len;
}

size_t ble_transport_max_frame(void)
{
    atomic_val_t mtu = atomic_get(&s_mtu);

    return (mtu > (atomic_val_t)BLE_ATT_OVERHEAD) ?
           (size_t)(mtu - (atomic_val_t)BLE_ATT_OVERHEAD) : 0U;
}

bool ble_transport_subscribed(ble_channel_t ch)
{
    return (ch < BLE_CH_COUNT) && atomic_test_bit(&s_subscribed, (int)ch);
}

bool ble_transport_tx_ready(ble_channel_t ch)
{
    return (ble_transport_max_frame() > 0U) && ble_transport_subscribed(ch) &&
           (atomic_get(&s_inflight) < BLE_TX_SLOTS);
}

int32_t ble_transport_send(ble_channel_t ch, const uint8_t *frame,
                           size_t len, k_timeout_t timeout)
{
    struct bt_gatt_notify_params params;
    struct bt_conn              *conn;
    k_timepoint_t                end = sys_timepoint_calc(timeout);
    atomic_val_t                 gen;
    int                          rc;

    if ((frame == NULL) || (ch >= BLE_CH_COUNT))
    {
        return -EINVAL;
    }
    if (!ble_transport_subscribed(ch))
    {
        return (ble_transport_max_frame() == 0U) ? -ENOTCONN : -EACCES;
    }
    if (len > ble_transport_max_frame())
    {
        return -EMSGSIZE;
    }
    /* Reserve a slot, waiting for one to free up if needed. */
    while (atomic_inc(&s_inflight) >= BLE_TX_SLOTS)
    {
        (void)atomic_dec(&s_inflight);
        if (k_sem_take(&s_tx_sem, sys_timepoint_timeout(end)) != 0)
        {
            return -EAGAIN;
        }
        if (ble_transport_max_frame() == 0U)
        {
            return -ENOTCONN;
        }
    }

    conn = prv_conn_get();
    if (conn == NULL)
    {
        (void)atomic_dec(&s_inflight);
        return -ENOTCONN;
    }
    gen = atomic_get(&s_gen);
    (void)memset(&params, 0, sizeof(params));
    params.attr      = prv_attr(ch);
    params.data      = frame;
    params.len       = (uint16_t)len;
    params.func      = prv_sent;
    params.user_data = (void *)(uintptr_t)gen;
    rc = bt_gatt_notify_cb(conn, &params);
    bt_conn_unref(conn);
    if (rc != 0)
    {
        (void)atomic_dec(&s_inflight);
    }
    return (int32_t)rc;
}

void ble_transport_wait_tx(k_timeout_t timeout)
{
    (void)k_sem_take(&s_tx_sem, timeout);
}

void ble_transport_set_fast(bool fast)
{
    struct bt_conn  *conn;
    int              rc;
    /* Units of 1.25 ms; supervision timeout 4 s. */
    const struct bt_le_conn_param *p = fast ?
        BT_LE_CONN_PARAM(6, 12, 0, 400) :
        BT_LE_CONN_PARAM(CONFIG_BT_PERIPHERAL_PREF_MIN_INT,
                         CONFIG_BT_PERIPHERAL_PREF_MAX_INT,
                         CONFIG_BT_PERIPHERAL_PREF_LATENCY,
                         CONFIG_BT_PERIPHERAL_PREF_TIMEOUT);

    if (fast == s_fast)
    {
        return;
    }
    s_fast = fast;
    conn   = prv_conn_get();
    if (conn == NULL)
    {
        return;
    }
    rc = bt_conn_le_param_update(conn, p);
    bt_conn_unref(conn);
    if (rc != 0)
    {
        LOG_WRN("connection interval request failed (%d)", rc);
    }
}

void ble_transport_set_node_id(uint8_t node_id)
{
    if (node_id != s_node_id)
    {
        s_node_id = node_id;
        (void)k_work_submit(&s_adv_work);
    }
}
