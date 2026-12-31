/**
 * @file    ble_transport.h
 * @brief   BLE GATT transport for the command protocol (plan step 8,
 *          docs/protocol.md 3.2).
 *
 * One custom service, one frame per ATT write or notification:
 *
 * | Characteristic | Properties                       | Carries           |
 * | Command        | write without response, write    | Requests          |
 * | Response       | notify                           | Responses         |
 * | Preview        | notify                           | PREVIEW_* events  |
 * | Bulk           | notify                           | BULK_* events     |
 *
 * One connection at a time (the ZUBoard receiver, or a PC or phone for
 * tests). On connection the node asks for the 2M PHY, the largest data
 * length and the largest ATT MTU; the central decides.
 *
 * Notifications are flow-controlled: at most BLE_TX_SLOTS are queued in
 * the stack, so a sender never blocks inside the stack, and a full queue
 * is reported to the caller instead.
 */

#ifndef BLE_TRANSPORT_H
#define BLE_TRANSPORT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/kernel.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Notify characteristics. */
typedef enum
{
    BLE_CH_RESPONSE = 0,
    BLE_CH_PREVIEW  = 1,
    BLE_CH_BULK     = 2,
    BLE_CH_COUNT    = 3
} ble_channel_t;

/** Largest request accepted on the Command characteristic: ATT MTU 498 - 3,
 *  as the other direction (64 before step 10b-3, raised for DFU_SMP). */
#define BLE_RX_FRAME_MAX    (495U)

/**
 * Enable Bluetooth, register the service and start advertising as
 * "SISMO-<node_id>" ("SISMO" while node_id is 0). rx_sem is given when a
 * request arrives.
 * @return 0, or a negative errno value.
 */
int32_t ble_transport_init(struct k_sem *rx_sem, uint8_t node_id);

/** Take the next received request. Returns its length, 0 if none. */
size_t ble_transport_read(uint8_t *buf, size_t cap);

/** Largest frame for the current connection (ATT MTU - 3), 0 if none. */
size_t ble_transport_max_frame(void);

/** True if the central enabled notifications on this characteristic. */
bool ble_transport_subscribed(ble_channel_t ch);

/** True if a frame can be queued now (connected, subscribed, room). */
bool ble_transport_tx_ready(ble_channel_t ch);

/**
 * Queue one frame as a notification. Waits up to timeout for room.
 * @return 0, -ENOTCONN, -EACCES (not subscribed), -EMSGSIZE, -EAGAIN
 *         (no room in time) or a stack error.
 */
int32_t ble_transport_send(ble_channel_t ch, const uint8_t *frame,
                           size_t len, k_timeout_t timeout);

/** Wait until a queued notification has gone, or timeout. */
void ble_transport_wait_tx(k_timeout_t timeout);

/**
 * Ask the central for a short connection interval (7.5-15 ms) while a
 * download runs, and for the normal one (15-30 ms) after. The central
 * decides; the result is logged.
 */
void ble_transport_set_fast(bool fast);

/** New node ID: the advertised name follows when advertising restarts. */
void ble_transport_set_node_id(uint8_t node_id);

/** Restart advertising if not connected: the pairing window or the bonds
 *  changed (step 10a). */
void ble_transport_adv_refresh(void);

/** Security of the link now: PROTO_LINK_NONE (or no link), _ENCRYPTED or
 *  _BONDED (BOND_LIST, step 10a). */
uint8_t ble_transport_link_security(void);

#ifdef __cplusplus
}
#endif

#endif /* BLE_TRANSPORT_H */
