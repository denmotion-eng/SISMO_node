/**
 * @file    usb_transport.h
 * @brief   USB CDC-ACM byte transport for the command protocol (step 7).
 *
 * Raw bytes only: COBS framing is done by the protocol service. The UART
 * is the devicetree chosen node sismo,proto-uart (a zephyr,cdc-acm-uart
 * instance on the nRF5340 USB device). Interrupt driven, with one ring
 * buffer per direction; one reader thread and one writer thread.
 */

#ifndef USB_TRANSPORT_H
#define USB_TRANSPORT_H

#include <stddef.h>
#include <stdint.h>

#include <zephyr/kernel.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Start the transport. rx_sem is given whenever bytes arrive.
 * @return 0, or a negative errno value.
 */
int32_t usb_transport_init(struct k_sem *rx_sem);

/** Copy up to cap received bytes into buf. Returns the count. */
size_t usb_transport_read(uint8_t *buf, size_t cap);

/**
 * Queue len bytes for sending, waiting up to timeout for room.
 * @return 0 when all bytes are queued, -EAGAIN on timeout (part of the
 *         bytes may be queued: the receiver resyncs at the next 0x00).
 */
int32_t usb_transport_write(const uint8_t *buf, size_t len,
                            k_timeout_t timeout);

/** Free room in the transmit buffer, bytes. */
size_t usb_transport_tx_space(void);

/** Wait until the transmit buffer has room (or timeout). */
void usb_transport_wait_tx(k_timeout_t timeout);

#ifdef __cplusplus
}
#endif

#endif /* USB_TRANSPORT_H */
