/**
 * @file    adxl313_port_xspi.h
 * @brief   ADXL313 SPI transport for the AMD AXI Quad SPI IP (XSpi driver).
 *
 * Polled operation, SPI mode 3 (CPOL=1, CPHA=1), 4-wire, manual slave
 * select (CS held low for the whole transfer by the XSpi driver).
 *
 * Requirements on the AXI Quad SPI IP in the block design:
 *   - Standard SPI mode (not dual/quad), master.
 *   - FIFO enabled with depth 16 (or 256). The default maximum burst here
 *     is 15 data bytes + 1 command byte = 16, i.e. one FIFO fill.
 *   - SCLK within the sensor's maximum (check the datasheet).
 *
 * NOT COMPILED OR TESTED: verify the XSpi calls against the BSP of your
 * Vitis version.
 */

#ifndef ADXL313_PORT_XSPI_H
#define ADXL313_PORT_XSPI_H

#include <stdint.h>

#include "xspi.h"
#include "adxl313.h"

/** Largest data payload per transaction (command byte not included). */
#define ADXL313_PORT_XSPI_MAX_DATA  (15U)

/** XSpi_LookupConfig() takes a device ID in the classic flow and a base
 *  address in the SDT flow (Vitis 2024.1 and later). */
#ifndef SDT
typedef uint16_t adxl313_port_xspi_id_t;
#else
typedef UINTPTR  adxl313_port_xspi_id_t;
#endif

/** Port instance. Allocate statically; it owns the transfer buffers. */
typedef struct
{
    XSpi    spi;
    uint8_t tx[ADXL313_PORT_XSPI_MAX_DATA + 1U];
    uint8_t rx[ADXL313_PORT_XSPI_MAX_DATA + 1U];
} adxl313_port_xspi_t;

/**
 * Initialise the XSpi instance for the ADXL313.
 *
 * @param port        Port instance to initialise.
 * @param id          Device ID or base address of the AXI Quad SPI.
 * @param slave_index Index of the slave-select line wired to the ADXL313 CS.
 * @return 0 on success, non-zero on failure.
 */
int32_t adxl313_port_xspi_init(adxl313_port_xspi_t *port,
                               adxl313_port_xspi_id_t id,
                               uint8_t slave_index);

/**
 * Fill in a bus descriptor for adxl313_attach(). lock/unlock are left NULL
 * (bare-metal); delay_ms and delay_us use usleep(). Override them for
 * FreeRTOS (mutex, vTaskDelay).
 */
void adxl313_port_xspi_get_bus(adxl313_port_xspi_t *port,
                               adxl313_bus_t *bus);

/**
 * Measure the TX FIFO depth of the AXI Quad SPI in the loaded bitstream:
 * inhibit the master, write dummy bytes until TX_FULL, then reset the
 * FIFOs. Nothing is sent on the bus. Call after adxl313_port_xspi_init()
 * and not during a transfer.
 *
 * @return Number of entries (16 or 256 expected), 0 on bad parameter.
 */
uint32_t adxl313_port_xspi_fifo_depth(adxl313_port_xspi_t *port);

#endif /* ADXL313_PORT_XSPI_H */
