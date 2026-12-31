/**
 * @file    dfu_smp.c
 * @brief   MCUmgr transport behind DFU_SMP (step 10b, docs/dfu.md 4).
 *
 * The protocol thread copies the SMP packet into an MCUmgr buffer, tags it
 * with a request number (net_buf user data, copied by MCUmgr into the
 * reply), queues it with smp_rx_req() and waits. MCUmgr handles it on its
 * own work queue (flash writes included) and calls prv_output() with the
 * reply, which is copied out for the waiting caller. A reply that comes
 * after its caller gave up carries an old number and is dropped.
 *
 * The caller holds the recorder lock while it waits: in DFU mode nothing
 * records (proto_cmd refuses it), so nothing waits on that lock.
 */

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/mgmt/mcumgr/smp/smp.h>
#include <zephyr/mgmt/mcumgr/transport/smp.h>
#include <zephyr/net_buf.h>
#include <zephyr/spinlock.h>

/* smp_rx_req(): MCUmgr's transport-side header, the one Zephyr's own SMP
 * transports (UART, Bluetooth, shell) include. */
#include <mgmt/mcumgr/transport/smp_internal.h>

#include "dfu_smp.h"

LOG_MODULE_REGISTER(dfu_smp, LOG_LEVEL_INF);

/* Longest wait for one reply. An upload chunk writes at most a few 4 KB
 * sectors (erased progressively); an image state write updates the
 * slot's trailer. */
#define DFU_SMP_TIMEOUT_MS  (5000U)

BUILD_ASSERT(CONFIG_MCUMGR_TRANSPORT_NETBUF_USER_DATA_SIZE >= sizeof(uint32_t),
             "the request number lives in the net_buf user data");

static struct smp_transport s_smpt;
static K_SEM_DEFINE(s_done, 0, 1);
static struct k_spinlock    s_lock;

/* The waiting request, under s_lock. */
static uint32_t s_req_no;
static bool     s_waiting;
static uint8_t *s_rsp;
static size_t   s_cap;
static size_t   s_rsp_len;
static int32_t  s_rsp_rc;
static uint16_t s_mtu;

static uint32_t prv_tag(const struct net_buf *nb)
{
    uint32_t tag;

    (void)memcpy(&tag, net_buf_user_data(nb), sizeof(tag));
    return tag;
}

static int prv_output(struct net_buf *nb)
{
    k_spinlock_key_t key = k_spin_lock(&s_lock);

    if (s_waiting && (prv_tag(nb) == s_req_no))
    {
        if (nb->len <= s_cap)
        {
            (void)memcpy(s_rsp, nb->data, nb->len);
            s_rsp_len = nb->len;
            s_rsp_rc  = 0;
        }
        else
        {
            s_rsp_rc = -E2BIG;
        }
        s_waiting = false;
        k_sem_give(&s_done);
    }
    k_spin_unlock(&s_lock, key);
    smp_packet_free(nb);
    return 0;
}

/* Largest reply the waiting request can take. */
static uint16_t prv_get_mtu(const struct net_buf *nb)
{
    (void)nb;
    return s_mtu;
}

int32_t dfu_smp_init(void)
{
    int rc;

    s_smpt.functions.output  = prv_output;
    s_smpt.functions.get_mtu = prv_get_mtu;
    rc = smp_transport_init(&s_smpt);
    if (rc != 0)
    {
        LOG_ERR("SMP transport init failed (%d)", rc);
    }
    return (int32_t)rc;
}

int32_t dfu_smp_request(void *ctx, const uint8_t *req, size_t len,
                        uint8_t *rsp, size_t cap, size_t *rsp_len)
{
    struct net_buf  *nb;
    k_spinlock_key_t key;
    uint32_t         tag;
    int32_t          rc;

    (void)ctx;
    if ((req == NULL) || (rsp == NULL) || (rsp_len == NULL) || (len == 0U))
    {
        return -EINVAL;
    }
    nb = smp_packet_alloc();
    if (nb == NULL)
    {
        return -ENOMEM;
    }
    if (len > net_buf_tailroom(nb))
    {
        smp_packet_free(nb);
        return -E2BIG;
    }
    net_buf_add_mem(nb, req, len);

    key = k_spin_lock(&s_lock);
    s_req_no++;
    tag       = s_req_no;
    s_waiting = true;
    s_rsp     = rsp;
    s_cap     = cap;
    s_rsp_len = 0U;
    s_rsp_rc  = -ETIMEDOUT;
    s_mtu     = (uint16_t)MIN(cap, (size_t)UINT16_MAX);
    k_sem_reset(&s_done);
    k_spin_unlock(&s_lock, key);

    (void)memcpy(net_buf_user_data(nb), &tag, sizeof(tag));
    smp_rx_req(&s_smpt, nb);

    (void)k_sem_take(&s_done, K_MSEC(DFU_SMP_TIMEOUT_MS));

    key = k_spin_lock(&s_lock);
    s_waiting = false;   /* a late reply is dropped */
    s_rsp     = NULL;
    rc        = s_rsp_rc;
    *rsp_len  = s_rsp_len;
    k_spin_unlock(&s_lock, key);

    if (rc == -ETIMEDOUT)
    {
        LOG_WRN("no SMP reply within %u ms", (unsigned int)DFU_SMP_TIMEOUT_MS);
    }
    return rc;
}
