/**
 * @file    adxl313.h
 * @brief   ADXL313 driver, public API (bus access, device ID, init and
 *          polled data reads).
 *
 * The core is bus-agnostic. All access goes through adxl313_bus_t, which
 * the application fills in from a port (SPI today, I2C later).
 *
 * Style: BARR-C naming, MISRA-inspired subset (fixed-width types, no
 * dynamic allocation, explicit casts, every function returns a status).
 */

#ifndef ADXL313_H
#define ADXL313_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "adxl313_regs.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Driver status codes. Zero is success, negative is failure. */
typedef enum
{
    ADXL313_OK        =  0,
    ADXL313_ERR_PARAM = -1,  /**< NULL pointer, bad length, ...        */
    ADXL313_ERR_BUS   = -2,  /**< The bus callback reported a failure  */
    ADXL313_ERR_ID    = -3,  /**< Device ID does not match an ADXL313  */
    ADXL313_ERR_STATE = -4   /**< Handle not attached to a bus         */
} adxl313_status_t;

/**
 * Transport interface. One instance per physical bus connection.
 *
 * read/write: transfer len bytes starting at register reg. For len > 1 the
 *             port must use the sensor's auto-increment (SPI multi-byte
 *             bit, I2C auto-increment). Return 0 on success, non-zero on
 *             failure.
 * lock/unlock: optional (may be NULL). Called around every register access
 *             so an RTOS mutex can protect the bus and the port buffers.
 * delay_ms:   required by adxl313_init() (reset, startup).
 * delay_us:   optional. Used for the short gap between FIFO pops; if NULL,
 *             delay_ms(1) is used instead (correct but slower).
 */
typedef struct
{
    int32_t (*read)(void *ctx, uint8_t reg, uint8_t *buf, size_t len);
    int32_t (*write)(void *ctx, uint8_t reg, const uint8_t *buf, size_t len);
    void    (*lock)(void *ctx);
    void    (*unlock)(void *ctx);
    void    (*delay_ms)(void *ctx, uint32_t ms);
    void    (*delay_us)(void *ctx, uint32_t us);
    void    *ctx;
} adxl313_bus_t;

/** Identification registers as read from the device. */
typedef struct
{
    uint8_t devid_0;
    uint8_t devid_1;
    uint8_t part_id;
    uint8_t rev_id;
} adxl313_id_t;

/** Output data rate. Bandwidth = ODR / 2. Values are BW_RATE codes. */
typedef enum
{
    ADXL313_ODR_6_25HZ = ADXL313_RATE_6_25HZ,
    ADXL313_ODR_12_5HZ = ADXL313_RATE_12_5HZ,
    ADXL313_ODR_25HZ   = ADXL313_RATE_25HZ,
    ADXL313_ODR_50HZ   = ADXL313_RATE_50HZ,
    ADXL313_ODR_100HZ  = ADXL313_RATE_100HZ,
    ADXL313_ODR_200HZ  = ADXL313_RATE_200HZ,
    ADXL313_ODR_400HZ  = ADXL313_RATE_400HZ,
    ADXL313_ODR_800HZ  = ADXL313_RATE_800HZ,
    ADXL313_ODR_1600HZ = ADXL313_RATE_1600HZ,
    ADXL313_ODR_3200HZ = ADXL313_RATE_3200HZ
} adxl313_odr_t;

/** Measurement range (sensitivity). Values are DATA_FORMAT[1:0] codes. */
typedef enum
{
    ADXL313_RANGE_0_5G = 0,
    ADXL313_RANGE_1G   = 1,
    ADXL313_RANGE_2G   = 2,
    ADXL313_RANGE_4G   = 3
} adxl313_range_t;

/** FIFO mode. Values are FIFO_CTL[7:6] codes. */
typedef enum
{
    ADXL313_FIFO_BYPASS  = 0,  /**< No FIFO, data registers only          */
    ADXL313_FIFO_FIFO    = 1,  /**< Fill 32 samples, then stop            */
    ADXL313_FIFO_STREAM  = 2,  /**< Keep newest 32, oldest overwritten    */
    ADXL313_FIFO_TRIGGER = 3   /**< Not supported yet (needs motion cfg)  */
} adxl313_fifo_mode_t;

/** FIFO configuration. */
typedef struct
{
    adxl313_fifo_mode_t mode;
    uint8_t             watermark;  /**< 1..31 samples (ignored in bypass) */
} adxl313_fifo_cfg_t;

/**
 * Init configuration. Data is always right-justified. All interrupts are
 * disabled in INT_ENABLE (the INT1 pin stays idle); the WATERMARK and
 * OVERRUN bits of INT_SOURCE are still set and can be polled. Motion and
 * IRQ settings come in later phases.
 */
typedef struct
{
    adxl313_odr_t      odr;
    bool               low_power;    /**< Valid for 12.5..400 Hz only */
    adxl313_range_t    range;
    bool               full_res;     /**< true: 1024 LSB/g on all ranges */
    bool               i2c_disable;  /**< Set when the part is on SPI */
    adxl313_fifo_cfg_t fifo;
} adxl313_config_t;

/** One sample in raw counts (right-justified, sign-extended). */
typedef struct
{
    int16_t x;
    int16_t y;
    int16_t z;
} adxl313_raw_t;

/** One sample in mg. */
typedef struct
{
    int32_t x;
    int32_t y;
    int32_t z;
} adxl313_mg_t;

/** Driver handle. Allocated by the caller (static or stack), never heap. */
typedef struct
{
    adxl313_bus_t bus;       /**< Copy of the transport interface */
    bool          attached;
    uint16_t      lsb_per_g; /**< Scale set by adxl313_init(), 0 before */
} adxl313_t;

/** Bind a handle to a bus. Checks that read/write callbacks are present. */
adxl313_status_t adxl313_attach(adxl313_t *dev, const adxl313_bus_t *bus);

/** Read DEVID_0, DEVID_1, PARTID and REVID (0x00..0x03) in one burst. */
adxl313_status_t adxl313_read_id(adxl313_t *dev, adxl313_id_t *id);

/** Read the ID registers and verify them. ADXL313_ERR_ID on mismatch. */
adxl313_status_t adxl313_probe(adxl313_t *dev);

/** Raw register access (each call is individually locked). */
adxl313_status_t adxl313_reg_read(adxl313_t *dev, uint8_t reg,
                                  uint8_t *buf, size_t len);
adxl313_status_t adxl313_reg_write(adxl313_t *dev, uint8_t reg,
                                   const uint8_t *buf, size_t len);

/** Read-modify-write of one register under a single lock. */
adxl313_status_t adxl313_reg_update(adxl313_t *dev, uint8_t reg,
                                    uint8_t mask, uint8_t value);

/**
 * Configure the sensor and start measuring. Sequence: validate, soft
 * reset + startup delay (needs bus.delay_ms), probe ID, standby, BW_RATE,
 * DATA_FORMAT, FIFO bypass, interrupts off, clear INT_SOURCE, measure.
 * Define ADXL313_VERIFY_WRITES to read back every configuration write.
 */
adxl313_status_t adxl313_init(adxl313_t *dev, const adxl313_config_t *cfg);

/**
 * Read X, Y, Z in one 6-byte burst (coherent sample), raw counts.
 * With the FIFO enabled, every read of the data registers pops one
 * sample: never read DATAX0..DATAZ1 with adxl313_reg_read() one byte at a
 * time, or the other bytes of that sample are lost (datasheet).
 */
adxl313_status_t adxl313_read_raw(adxl313_t *dev, adxl313_raw_t *raw);

/** Read X, Y, Z in mg. ADXL313_ERR_STATE if adxl313_init() did not run. */
adxl313_status_t adxl313_read_mg(adxl313_t *dev, adxl313_mg_t *mg);

/** Convert raw counts to mg with the scale set by adxl313_init(). */
adxl313_status_t adxl313_raw_to_mg(const adxl313_t *dev,
                                   const adxl313_raw_t *raw,
                                   adxl313_mg_t *mg);

/**
 * Read INT_SOURCE once. This clears the latched activity/inactivity bits.
 * DATA_READY, WATERMARK and OVERRUN are set even when INT_ENABLE is 0
 * (only the pin output is gated), and are not cleared by this read: they
 * clear when enough data has been read out (data sheet, INT_SOURCE).
 */
adxl313_status_t adxl313_int_source(adxl313_t *dev, uint8_t *src);

/** Number of samples waiting in the FIFO (FIFO_STATUS entries). */
adxl313_status_t adxl313_fifo_entries(adxl313_t *dev, uint8_t *entries);

/**
 * Drain the FIFO: read FIFO_STATUS, then pop min(entries, max) samples,
 * one 6-byte burst per sample (each burst pops exactly one sample), with
 * the required pause between pops.
 *
 * @param buf   Destination, at least max samples.
 * @param max   Capacity of buf (ADXL313_FIFO_MAX_ENTRIES drains it all).
 * @param count Number of samples actually stored in buf.
 */
adxl313_status_t adxl313_fifo_read(adxl313_t *dev, adxl313_raw_t *buf,
                                   size_t max, size_t *count);

#ifdef __cplusplus
}
#endif

#endif /* ADXL313_H */
