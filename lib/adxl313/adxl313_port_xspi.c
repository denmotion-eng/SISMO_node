/**
 * @file    adxl313_port_xspi.c
 * @brief   ADXL313 SPI transport on the AMD AXI Quad SPI IP (polled).
 *
 * SPI framing for the ADXL313:
 *   byte 0 : bit7 = 1 for read, bit6 = multi-byte (auto-increment),
 *            bits5..0 = register address
 *   byte 1+: data (on a read, the sensor shifts data out while the
 *            master clocks zeros in)
 * The first received byte (during the command byte) is discarded.
 *
 * NOT COMPILED OR TESTED: verify against your Vitis BSP.
 */

#include <string.h>

#include "sleep.h"
#include "xspi_l.h"
#include "xstatus.h"
#include "adxl313_port_xspi.h"

#define SPI_CMD_READ     (0x80U)
#define SPI_CMD_MULTI    (0x40U)
#define SPI_CMD_ADDR_MSK (0x3FU)

/* Upper bound for the FIFO depth probe (the IP supports 16 or 256). */
#define SPI_FIFO_PROBE_MAX (1024U)

/* ---- Private helpers --------------------------------------------------- */

static int32_t prv_transfer(adxl313_port_xspi_t *port, size_t nbytes)
{
    int status = XSpi_Transfer(&port->spi, port->tx, port->rx,
                               (unsigned int)nbytes);

    return (status == XST_SUCCESS) ? 0 : -1;
}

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
    adxl313_port_xspi_t *port = (adxl313_port_xspi_t *)ctx;
    int32_t              rc   = -1;

    if ((port != NULL) && (buf != NULL) && (len > 0U) &&
        (len <= ADXL313_PORT_XSPI_MAX_DATA))
    {
        (void)memset(port->tx, 0, len + 1U);
        port->tx[0] = prv_make_cmd(reg, true, len);

        rc = prv_transfer(port, len + 1U);
        if (rc == 0)
        {
            (void)memcpy(buf, &port->rx[1], len);
        }
    }

    return rc;
}

static int32_t prv_bus_write(void *ctx, uint8_t reg, const uint8_t *buf,
                             size_t len)
{
    adxl313_port_xspi_t *port = (adxl313_port_xspi_t *)ctx;
    int32_t              rc   = -1;

    if ((port != NULL) && (buf != NULL) && (len > 0U) &&
        (len <= ADXL313_PORT_XSPI_MAX_DATA))
    {
        port->tx[0] = prv_make_cmd(reg, false, len);
        (void)memcpy(&port->tx[1], buf, len);

        rc = prv_transfer(port, len + 1U);
    }

    return rc;
}

/* Bare-metal delay (standalone BSP). Replace with vTaskDelay on FreeRTOS. */
static void prv_delay_ms(void *ctx, uint32_t ms)
{
    (void)ctx;
    usleep((unsigned long)ms * 1000UL);
}

static void prv_delay_us(void *ctx, uint32_t us)
{
    (void)ctx;
    usleep((unsigned long)us);
}

/* ---- Public API -------------------------------------------------------- */

int32_t adxl313_port_xspi_init(adxl313_port_xspi_t *port,
                               adxl313_port_xspi_id_t id,
                               uint8_t slave_index)
{
    int32_t     rc = -1;
    XSpi_Config *cfg;
    int         status;

    if ((port == NULL) || (slave_index > 31U))
    {
        return rc;
    }

    cfg = XSpi_LookupConfig(id);
    if (cfg == NULL)
    {
        return rc;
    }

    status = XSpi_CfgInitialize(&port->spi, cfg, cfg->BaseAddress);
    if (status != XST_SUCCESS)
    {
        return rc;
    }

    /*
     * Master, SPI mode 3 (CPOL=1, CPHA=1), manual slave select: the XSpi
     * driver asserts CS once for the whole XSpi_Transfer() and releases it
     * at the end, so CS stays low across a multi-byte burst. Same setup as
     * the peripheral_tests_a53 bring-up code.
     */
    status = XSpi_SetOptions(&port->spi,
                             XSP_MASTER_OPTION |
                             XSP_MANUAL_SSELECT_OPTION |
                             XSP_CLK_ACTIVE_LOW_OPTION |
                             XSP_CLK_PHASE_1_OPTION);
    if (status != XST_SUCCESS)
    {
        return rc;
    }

    status = XSpi_SetSlaveSelect(&port->spi, (u32)(1UL << slave_index));
    if (status != XST_SUCCESS)
    {
        return rc;
    }

    /* Polled operation: start the core, then keep interrupts disabled. */
    status = XSpi_Start(&port->spi);
    if (status != XST_SUCCESS)
    {
        return rc;
    }
    XSpi_IntrGlobalDisable(&port->spi);

    return 0;
}

void adxl313_port_xspi_get_bus(adxl313_port_xspi_t *port,
                               adxl313_bus_t *bus)
{
    if ((port != NULL) && (bus != NULL))
    {
        bus->read     = prv_bus_read;
        bus->write    = prv_bus_write;
        bus->lock     = NULL;
        bus->unlock   = NULL;
        bus->delay_ms = prv_delay_ms;
        bus->delay_us = prv_delay_us;
        bus->ctx      = port;
    }
}

uint32_t adxl313_port_xspi_fifo_depth(adxl313_port_xspi_t *port)
{
    UINTPTR  base;
    uint32_t cr;
    uint32_t depth = 0U;

    if (port == NULL)
    {
        return 0U;
    }

    base = port->spi.BaseAddr;
    cr   = XSpi_ReadReg(base, XSP_CR_OFFSET);

    /* Inhibit the master so nothing is shifted out, start from empty. */
    XSpi_WriteReg(base, XSP_CR_OFFSET,
                  cr | XSP_CR_TRANS_INHIBIT_MASK | XSP_CR_TXFIFO_RESET_MASK);

    while ((depth < SPI_FIFO_PROBE_MAX) &&
           ((XSpi_ReadReg(base, XSP_SR_OFFSET) & XSP_SR_TX_FULL_MASK) == 0U))
    {
        XSpi_WriteReg(base, XSP_DTR_OFFSET, 0U);
        depth++;
    }

    /* Drop the dummy bytes and restore the original control register. */
    XSpi_WriteReg(base, XSP_CR_OFFSET,
                  cr | XSP_CR_TRANS_INHIBIT_MASK |
                  XSP_CR_TXFIFO_RESET_MASK | XSP_CR_RXFIFO_RESET_MASK);
    XSpi_WriteReg(base, XSP_CR_OFFSET, cr);

    return depth;
}
