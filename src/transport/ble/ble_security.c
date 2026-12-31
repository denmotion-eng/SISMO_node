/**
 * @file    ble_security.c
 * @brief   BLE bonding with an accept list (step 10a, docs/security.md 3).
 *
 * Threads: pairing callbacks run in the Bluetooth RX thread; the hooks and
 * the tick in the protocol thread. The window is under s_lock.
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#include <errno.h>
#include <string.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "ble_security.h"
#include "ble_transport.h"
#include "pair_window.h"

LOG_MODULE_REGISTER(ble_security, LOG_LEVEL_INF);

static struct k_spinlock s_lock;
static pair_window_t     s_pw;          /* under s_lock */
static bool              s_pairing_new; /* the pairing under way is a new bond */

/* ---- Bonds ------------------------------------------------------------- */

static void prv_count_cb(const struct bt_bond_info *info, void *user_data)
{
    uint8_t *n = (uint8_t *)user_data;

    (void)info;
    (*n)++;
}

uint8_t ble_security_bond_count(void)
{
    uint8_t n = 0U;

    bt_foreach_bond(BT_ID_DEFAULT, prv_count_cb, &n);
    return n;
}

typedef struct
{
    proto_bonds_t *out;
} prv_list_t;

static void prv_list_cb(const struct bt_bond_info *info, void *user_data)
{
    prv_list_t *l = (prv_list_t *)user_data;
    uint8_t    *a;

    if (l->out->count < PROTO_BONDS_MAX)
    {
        a = l->out->addr[l->out->count];
        (void)memcpy(a, info->addr.a.val, 6U);
        a[6] = info->addr.type;
        l->out->count++;
    }
}

static void prv_accept_cb(const struct bt_bond_info *info, void *user_data)
{
    uint8_t *n = (uint8_t *)user_data;
    int      rc;

    rc = bt_le_filter_accept_list_add(&info->addr);
    if (rc == 0)
    {
        (*n)++;
    }
    else
    {
        LOG_WRN("accept list add failed (%d)", rc);
    }
}

uint8_t ble_security_fill_accept_list(void)
{
    uint8_t n = 0U;
    int     rc;

    rc = bt_le_filter_accept_list_clear();
    if (rc != 0)
    {
        LOG_WRN("accept list clear failed (%d)", rc);
    }
    bt_foreach_bond(BT_ID_DEFAULT, prv_accept_cb, &n);
    return n;
}

/* ---- Pairing callbacks ------------------------------------------------- */

static enum bt_security_err prv_pairing_accept(
    struct bt_conn *conn, const struct bt_conn_pairing_feat *const feat)
{
    const bt_addr_le_t *peer   = bt_conn_get_dst(conn);
    bool                bonded = bt_le_bond_exists(BT_ID_DEFAULT, peer);
    uint8_t             bonds  = ble_security_bond_count();
    pw_verdict_t        v;
    k_spinlock_key_t    key;
    char                addr[BT_ADDR_LE_STR_LEN];

    (void)feat;
    key = k_spin_lock(&s_lock);
    v   = pw_pairing(&s_pw, k_uptime_get_32(), bonded, bonds,
                     (uint8_t)PROTO_BONDS_MAX);
    s_pairing_new = !bonded;
    k_spin_unlock(&s_lock, key);

    bt_addr_le_to_str(peer, addr, sizeof(addr));
    if (v == PW_REFUSE_CLOSED)
    {
        LOG_WRN("pairing from %s refused: window closed", addr);
        return BT_SECURITY_ERR_PAIR_NOT_ALLOWED;
    }
    if (v == PW_REFUSE_FULL)
    {
        LOG_WRN("pairing from %s refused: %u bonds, unpair one first", addr,
                (unsigned int)bonds);
        return BT_SECURITY_ERR_PAIR_NOT_ALLOWED;
    }
    LOG_INF("pairing with %s (%s)", addr, bonded ? "again" : "new");
    return BT_SECURITY_ERR_SUCCESS;
}

static void prv_pairing_complete(struct bt_conn *conn, bool bonded)
{
    k_spinlock_key_t key;
    bool             closed = false;

    (void)conn;
    if (bonded)
    {
        key    = k_spin_lock(&s_lock);
        closed = pw_bonded(&s_pw, s_pairing_new);
        k_spin_unlock(&s_lock, key);
    }
    LOG_INF("paired, %s, %u bonds%s", bonded ? "bonded" : "not bonded",
            (unsigned int)ble_security_bond_count(),
            closed ? ", pairing window closed" : "");
}

static void prv_pairing_failed(struct bt_conn *conn, enum bt_security_err reason)
{
    (void)conn;
    LOG_WRN("pairing failed (%d)", (int)reason);
}

static void prv_bond_deleted(uint8_t id, const bt_addr_le_t *peer)
{
    char addr[BT_ADDR_LE_STR_LEN];

    (void)id;
    bt_addr_le_to_str(peer, addr, sizeof(addr));
    LOG_INF("bond with %s deleted", addr);
}

/* Just Works: no passkey or confirmation callbacks (NoInputNoOutput). */
static struct bt_conn_auth_cb s_auth_cb = {
    .pairing_accept = prv_pairing_accept,
};

static struct bt_conn_auth_info_cb s_auth_info_cb = {
    .pairing_complete = prv_pairing_complete,
    .pairing_failed   = prv_pairing_failed,
    .bond_deleted     = prv_bond_deleted,
};

/* ---- Public API -------------------------------------------------------- */

int32_t ble_security_register(void)
{
    int rc;

    rc = bt_conn_auth_cb_register(&s_auth_cb);
    if (rc == 0)
    {
        rc = bt_conn_auth_info_cb_register(&s_auth_info_cb);
    }
    if (rc != 0)
    {
        LOG_ERR("pairing callbacks not registered (%d)", rc);
    }
    return (int32_t)rc;
}

void ble_security_start(void)
{
    uint8_t          bonds = ble_security_bond_count();
    k_spinlock_key_t key;
    bool             open;

    key = k_spin_lock(&s_lock);
    pw_init(&s_pw, k_uptime_get_32(), bonds);
    open = s_pw.open;
    k_spin_unlock(&s_lock, key);
    if (open)
    {
        LOG_INF("no bond: pairing window open for %u s", (unsigned int)PW_BOOT_S);
    }
    else
    {
        LOG_INF("%u bonds: bonded centrals only", (unsigned int)bonds);
    }
}

void ble_security_tick(void)
{
    k_spinlock_key_t key;
    bool             closed;

    key    = k_spin_lock(&s_lock);
    closed = pw_tick(&s_pw, k_uptime_get_32());
    k_spin_unlock(&s_lock, key);
    if (closed)
    {
        LOG_INF("pairing window closed");
        ble_transport_adv_refresh();
    }
}

bool ble_security_window_open(void)
{
    k_spinlock_key_t key = k_spin_lock(&s_lock);
    bool             open = pw_is_open(&s_pw, k_uptime_get_32());

    k_spin_unlock(&s_lock, key);
    return open;
}

int32_t ble_security_pair_open(void *ctx, uint16_t window_s, uint16_t *left)
{
    k_spinlock_key_t key;
    uint32_t         now = k_uptime_get_32();

    (void)ctx;
    key = k_spin_lock(&s_lock);
    pw_open(&s_pw, now, window_s);
    *left = pw_left_s(&s_pw, now);
    k_spin_unlock(&s_lock, key);
    LOG_INF("pairing window %s (%u s)", (window_s != 0U) ? "open" : "closed",
            (unsigned int)*left);
    ble_transport_adv_refresh();
    return 0;
}

int32_t ble_security_bond_list(void *ctx, proto_bonds_t *bonds)
{
    k_spinlock_key_t key;
    prv_list_t       l;

    (void)ctx;
    (void)memset(bonds, 0, sizeof(*bonds));
    l.out = bonds;
    bt_foreach_bond(BT_ID_DEFAULT, prv_list_cb, &l);
    key = k_spin_lock(&s_lock);
    bonds->window_s_left = pw_left_s(&s_pw, k_uptime_get_32());
    k_spin_unlock(&s_lock, key);
    bonds->link_security = ble_transport_link_security();
    return 0;
}

int32_t ble_security_unpair(void *ctx, const uint8_t *addr, uint8_t *left)
{
    bt_addr_le_t peer;
    int          rc;

    (void)ctx;
    if (addr[6] == PROTO_UNPAIR_ALL)
    {
        rc = bt_unpair(BT_ID_DEFAULT, NULL);   /* every bond */
    }
    else
    {
        peer.type = addr[6];
        (void)memcpy(peer.a.val, addr, 6U);
        if (!bt_le_bond_exists(BT_ID_DEFAULT, &peer))
        {
            return -ENOENT;
        }
        rc = bt_unpair(BT_ID_DEFAULT, &peer);  /* disconnects it too */
    }
    if (rc != 0)
    {
        LOG_ERR("unpair failed (%d)", rc);
        return (int32_t)rc;
    }
    *left = ble_security_bond_count();
    ble_transport_adv_refresh();   /* the accept list changed */
    return 0;
}
