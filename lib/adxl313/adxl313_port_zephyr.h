/**
 * @file    adxl313_port_zephyr.h
 * @brief   ADXL313 SPI transport and INT1 interrupt on Zephyr.
 *
 * Replaces adxl313_port_xspi.* (Vitis). The driver core (adxl313.c) is
 * unchanged: this file only fills in adxl313_bus_t.
 *
 * The port takes its SPI bus and INT1 pin as devicetree specs from the
 * caller, so it holds no pin or bus numbers. SPI mode 3 and the clock
 * come from the devicetree node (spi-cpol, spi-cpha, spi-max-frequency).
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#ifndef ADXL313_PORT_ZEPHYR_H
#define ADXL313_PORT_ZEPHYR_H

#include <stdint.h>

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>

#include "adxl313.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Largest register burst the core issues (6 data bytes, 4 ID bytes). */
#define ADXL313_PORT_ZEPHYR_MAX_DATA    (8U)

/** INT1 handler, called in interrupt context on each INT1 rising edge. */
typedef void (*adxl313_port_zephyr_int1_handler_t)(void *user);

/** Port state. Allocated by the caller (static), never heap. */
typedef struct
{
    struct spi_dt_spec   spi;
    struct gpio_dt_spec  int1;
    struct gpio_callback int1_cb;
    struct k_mutex       lock;
    adxl313_port_zephyr_int1_handler_t int1_handler;
    void                *int1_user;
    uint8_t              tx[ADXL313_PORT_ZEPHYR_MAX_DATA + 1U];
    bool                 ready;
} adxl313_port_zephyr_t;

/**
 * Bind the port to its SPI device and INT1 pin and configure INT1 as an
 * input. The interrupt stays off until adxl313_port_zephyr_int1_enable().
 *
 * @return 0 on success, negative errno otherwise.
 */
int32_t adxl313_port_zephyr_init(adxl313_port_zephyr_t *port,
                                 const struct spi_dt_spec *spi,
                                 const struct gpio_dt_spec *int1);

/** Fill in the bus interface for adxl313_attach(). */
void adxl313_port_zephyr_get_bus(adxl313_port_zephyr_t *port,
                                 adxl313_bus_t *bus);

/**
 * Enable the INT1 interrupt on the rising edge (pin goes active). The
 * edge uses a GPIOTE IN channel, so its event can also drive DPPI.
 *
 * @return 0 on success, negative errno otherwise.
 */
int32_t adxl313_port_zephyr_int1_enable(adxl313_port_zephyr_t *port,
                                        adxl313_port_zephyr_int1_handler_t
                                        handler,
                                        void *user);

/** Disable the INT1 interrupt. @return 0 or negative errno. */
int32_t adxl313_port_zephyr_int1_disable(adxl313_port_zephyr_t *port);

/** Current INT1 level: 1 active, 0 inactive, negative errno on error. */
int32_t adxl313_port_zephyr_int1_get(const adxl313_port_zephyr_t *port);

#ifdef __cplusplus
}
#endif

#endif /* ADXL313_PORT_ZEPHYR_H */
