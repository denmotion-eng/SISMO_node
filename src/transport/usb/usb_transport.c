/**
 * @file    usb_transport.c
 * @brief   USB CDC-ACM byte transport for the command protocol (step 7).
 *
 * usb_transport_init() starts the USB device (usb_device.c) with the SISMO
 * copy of the CDC-ACM class (sismo_cdc_acm.c). Bytes written before a host
 * opens the port wait in the ring buffer; a writer that finds it full
 * times out and the frame is lost, which the host handles by retrying.
 */

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/ring_buffer.h>

#include "usb_device.h"
#include "usb_transport.h"

LOG_MODULE_REGISTER(usb_transport, LOG_LEVEL_INF);

#define UT_NODE         DT_CHOSEN(sismo_proto_uart)

#if !DT_NODE_HAS_STATUS_OKAY(UT_NODE)
#error "Devicetree chosen node sismo,proto-uart is missing or disabled"
#endif

/* RX: two of the largest requests, an encoded DFU_SMP of 2,054 bytes (step
 * 10b): the host sends one at USB full speed, faster than the protocol
 * thread may get to it (1 KB lost bytes of the first upload chunk).
 * TX: two whole encoded BULK_DATA frames. */
#define UT_RX_RING_SIZE     (4096U)
#define UT_TX_RING_SIZE     (8704U)
#define UT_ISR_CHUNK        (64U)

static const struct device *const s_dev = DEVICE_DT_GET(UT_NODE);

RING_BUF_DECLARE(s_rx_ring, UT_RX_RING_SIZE);
RING_BUF_DECLARE(s_tx_ring, UT_TX_RING_SIZE);

static K_SEM_DEFINE(s_tx_sem, 0, 1);
static struct k_sem *s_rx_sem;

/* ---- Private helpers --------------------------------------------------- */

static void prv_isr(const struct device *dev, void *user)
{
    uint8_t  tmp[UT_ISR_CHUNK];
    uint8_t *p;
    uint32_t n;
    int      rd;
    int      sent;

    (void)user;

    while ((uart_irq_update(dev) > 0) && (uart_irq_is_pending(dev) > 0))
    {
        if (uart_irq_rx_ready(dev) > 0)
        {
            rd = uart_fifo_read(dev, tmp, (int)sizeof(tmp));
            if (rd > 0)
            {
                /* A full ring drops bytes: the COBS stream resyncs. */
                (void)ring_buf_put(&s_rx_ring, tmp, (uint32_t)rd);
                if (s_rx_sem != NULL)
                {
                    k_sem_give(s_rx_sem);
                }
            }
        }

        if (uart_irq_tx_ready(dev) > 0)
        {
            n = ring_buf_get_claim(&s_tx_ring, &p, UT_TX_RING_SIZE);
            if (n == 0U)
            {
                uart_irq_tx_disable(dev);
            }
            else
            {
                sent = uart_fifo_fill(dev, p, (int)n);
                (void)ring_buf_get_finish(&s_tx_ring,
                                          (sent > 0) ? (uint32_t)sent : 0U);
            }
            k_sem_give(&s_tx_sem);
        }
    }
}

/* ---- Public API -------------------------------------------------------- */

int32_t usb_transport_init(struct k_sem *rx_sem)
{
    int rc;

    if (!device_is_ready(s_dev))
    {
        LOG_ERR("CDC-ACM UART not ready");
        return -ENODEV;
    }

    s_rx_sem = rx_sem;
    rc = uart_irq_callback_user_data_set(s_dev, prv_isr, NULL);
    if (rc != 0)
    {
        LOG_ERR("IRQ callback failed (%d)", rc);
        return (int32_t)rc;
    }
    uart_irq_rx_enable(s_dev);

    rc = (int)usb_device_start();
    if (rc != 0)
    {
        return (int32_t)rc;
    }
    LOG_INF("protocol on %s", s_dev->name);

    return 0;
}

size_t usb_transport_read(uint8_t *buf, size_t cap)
{
    return (size_t)ring_buf_get(&s_rx_ring, buf, (uint32_t)cap);
}

int32_t usb_transport_write(const uint8_t *buf, size_t len,
                            k_timeout_t timeout)
{
    uint32_t put;
    int32_t  rc = 0;

    while ((len > 0U) && (rc == 0))
    {
        put  = ring_buf_put(&s_tx_ring, buf, (uint32_t)len);
        buf += put;
        len -= put;
        uart_irq_tx_enable(s_dev);
        if ((len > 0U) && (k_sem_take(&s_tx_sem, timeout) != 0))
        {
            rc = -EAGAIN;
        }
    }
    return rc;
}

size_t usb_transport_tx_space(void)
{
    return (size_t)ring_buf_space_get(&s_tx_ring);
}

void usb_transport_wait_tx(k_timeout_t timeout)
{
    uart_irq_tx_enable(s_dev);
    (void)k_sem_take(&s_tx_sem, timeout);
}
