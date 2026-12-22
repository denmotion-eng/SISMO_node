/**
 * @file    adxl313_port_zephyr.c
 * @brief   ADXL313 SPI transport and INT1 interrupt on Zephyr.
 *
 * SPI framing for the ADXL313 (same as adxl313_port_xspi.c):
 *   byte 0 : bit7 = 1 for read, bit6 = multi-byte (auto-increment),
 *            bits5..0 = register address
 *   byte 1+: data. On a read the master clocks out zeros and the byte
 *            received during the command byte is discarded.
 * CS is held low for the whole burst by the SPI driver (one transceive).
 */

#include <errno.h>
#include <string.h>

#include "adxl313_port_zephyr.h"

#define SPI_CMD_READ     (0x80U)
#define SPI_CMD_MULTI    (0x40U)
#define SPI_CMD_ADDR_MSK (0x3FU)

/* ---- Private helpers --------------------------------------------------- */

static uint8_t prv_make_cmd(uint8_t reg, bool is_read, size_t len)
{
    uint8_t cmd = (uint8_t)(reg & SPI_CMD_ADDR_MSK);

    if (is_read)
    {
        cmd = (uint8_t)(cmd | SPI_CMD_READ);
    }
    if (len > 1U)
    {
        cmd = (uint8_t)(cmd | SPI_CMD_MULTI);
    }

    return cmd;
}

static int32_t prv_bus_read(void *ctx, uint8_t reg, uint8_t *buf, size_t len)
{
    adxl313_port_zephyr_t *port = (adxl313_port_zephyr_t *)ctx;
    int32_t                rc   = -EINVAL;

    if ((port != NULL) && port->ready && (buf != NULL) && (len > 0U) &&
        (len <= ADXL313_PORT_ZEPHYR_MAX_DATA))
    {
        const struct spi_buf tx_buf = { .buf = port->tx, .len = len + 1U };
        const struct spi_buf_set tx = { .buffers = &tx_buf, .count = 1U };
        /* First received byte (during the command) is skipped. */
        struct spi_buf rx_bufs[2] =
        {
            { .buf = NULL, .len = 1U },
            { .buf = buf,  .len = len }
        };
        const struct spi_buf_set rx = { .buffers = rx_bufs, .count = 2U };

        (void)memset(port->tx, 0, len + 1U);
        port->tx[0] = prv_make_cmd(reg, true, len);

        rc = (int32_t)spi_transceive_dt(&port->spi, &tx, &rx);
    }

    return rc;
}

static int32_t prv_bus_write(void *ctx, uint8_t reg, const uint8_t *buf,
                             size_t len)
{
    adxl313_port_zephyr_t *port = (adxl313_port_zephyr_t *)ctx;
    int32_t                rc   = -EINVAL;

    if ((port != NULL) && port->ready && (buf != NULL) && (len > 0U) &&
        (len <= ADXL313_PORT_ZEPHYR_MAX_DATA))
    {
        const struct spi_buf tx_buf = { .buf = port->tx, .len = len + 1U };
        const struct spi_buf_set tx = { .buffers = &tx_buf, .count = 1U };

        port->tx[0] = prv_make_cmd(reg, false, len);
        (void)memcpy(&port->tx[1], buf, len);

        rc = (int32_t)spi_write_dt(&port->spi, &tx);
    }

    return rc;
}

static void prv_lock(void *ctx)
{
    adxl313_port_zephyr_t *port = (adxl313_port_zephyr_t *)ctx;

    (void)k_mutex_lock(&port->lock, K_FOREVER);
}

static void prv_unlock(void *ctx)
{
    adxl313_port_zephyr_t *port = (adxl313_port_zephyr_t *)ctx;

    (void)k_mutex_unlock(&port->lock);
}

static void prv_delay_ms(void *ctx, uint32_t ms)
{
    (void)ctx;
    (void)k_msleep((int32_t)ms);
}

static void prv_delay_us(void *ctx, uint32_t us)
{
    (void)ctx;
    k_busy_wait(us);
}

static void prv_int1_isr(const struct device *dev, struct gpio_callback *cb,
                         uint32_t pins)
{
    adxl313_port_zephyr_t *port =
        CONTAINER_OF(cb, adxl313_port_zephyr_t, int1_cb);

    (void)dev;
    (void)pins;

    if (port->int1_handler != NULL)
    {
        port->int1_handler(port->int1_user);
    }
}

/* ---- Public API -------------------------------------------------------- */

int32_t adxl313_port_zephyr_init(adxl313_port_zephyr_t *port,
                                 const struct spi_dt_spec *spi,
                                 const struct gpio_dt_spec *int1)
{
    int32_t rc;

    if ((port == NULL) || (spi == NULL) || (int1 == NULL))
    {
        return -EINVAL;
    }

    (void)memset(port, 0, sizeof(*port));
    port->spi  = *spi;
    port->int1 = *int1;

    if (!spi_is_ready_dt(&port->spi) || !gpio_is_ready_dt(&port->int1))
    {
        return -ENODEV;
    }

    rc = (int32_t)k_mutex_init(&port->lock);
    if (rc == 0)
    {
        rc = (int32_t)gpio_pin_configure_dt(&port->int1, GPIO_INPUT);
    }
    if (rc == 0)
    {
        gpio_init_callback(&port->int1_cb, prv_int1_isr,
                           BIT(port->int1.pin));
        rc = (int32_t)gpio_add_callback_dt(&port->int1, &port->int1_cb);
    }
    if (rc == 0)
    {
        port->ready = true;
    }

    return rc;
}

void adxl313_port_zephyr_get_bus(adxl313_port_zephyr_t *port,
                                 adxl313_bus_t *bus)
{
    if ((port != NULL) && (bus != NULL))
    {
        bus->read     = prv_bus_read;
        bus->write    = prv_bus_write;
        bus->lock     = prv_lock;
        bus->unlock   = prv_unlock;
        bus->delay_ms = prv_delay_ms;
        bus->delay_us = prv_delay_us;
        bus->ctx      = port;
    }
}

int32_t adxl313_port_zephyr_int1_enable(adxl313_port_zephyr_t *port,
                                        adxl313_port_zephyr_int1_handler_t
                                        handler,
                                        void *user)
{
    if ((port == NULL) || !port->ready || (handler == NULL))
    {
        return -EINVAL;
    }

    port->int1_handler = handler;
    port->int1_user    = user;

    return (int32_t)gpio_pin_interrupt_configure_dt(&port->int1,
                                                    GPIO_INT_EDGE_TO_ACTIVE);
}

int32_t adxl313_port_zephyr_int1_disable(adxl313_port_zephyr_t *port)
{
    if ((port == NULL) || !port->ready)
    {
        return -EINVAL;
    }

    return (int32_t)gpio_pin_interrupt_configure_dt(&port->int1,
                                                    GPIO_INT_DISABLE);
}

int32_t adxl313_port_zephyr_int1_get(const adxl313_port_zephyr_t *port)
{
    if ((port == NULL) || !port->ready)
    {
        return -EINVAL;
    }

    return (int32_t)gpio_pin_get_dt(&port->int1);
}
