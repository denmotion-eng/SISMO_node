/**
 * @file    ble_security.h
 * @brief   BLE bonding with an accept list (step 10a, docs/security.md 3).
 *
 * LE Secure Connections, Just Works, bonds in settings (up to
 * PROTO_BONDS_MAX). Pairing only inside the pairing window (pair_window.c);
 * outside it the node connects only to its bonds (ble_transport.c
 * advertising). The proto_ops hooks PAIR_OPEN, BOND_LIST and UNPAIR are
 * here; the protocol refuses the changing ones over BLE (USB_ONLY).
 */

#ifndef BLE_SECURITY_H
#define BLE_SECURITY_H

#include <stdbool.h>
#include <stdint.h>

#include "proto_cmd.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Register the pairing callbacks. Before bt_enable(). */
int32_t ble_security_register(void);

/** After bt_enable() and the bonds are loaded: open the boot window if the
 *  node has no bond. */
void ble_security_start(void);

/** Close the window when its time is up (call every ~100 ms). */
void ble_security_tick(void);

/** True while the pairing window is open (advertising open to all). */
bool ble_security_window_open(void);

/** Number of bonds. */
uint8_t ble_security_bond_count(void);

/** Fill the controller's filter accept list with the bonds' addresses.
 *  Only while not advertising. Returns how many were added. */
uint8_t ble_security_fill_accept_list(void);

/* proto_ops_t hooks (ctx unused). */
int32_t ble_security_pair_open(void *ctx, uint16_t window_s, uint16_t *left);
int32_t ble_security_bond_list(void *ctx, proto_bonds_t *bonds);
int32_t ble_security_unpair(void *ctx, const uint8_t *addr, uint8_t *left);

#ifdef __cplusplus
}
#endif

#endif /* BLE_SECURITY_H */
