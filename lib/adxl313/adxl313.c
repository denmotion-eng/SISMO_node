/**
 * @file    adxl313.c
 * @brief   ADXL313 driver core. No SPI/I2C code in this file.
 */

#include "adxl313.h"

/* Wait after SOFT_RESET before talking to the part. The data sheet gives
 * no soft-reset time; 10 ms is a margin (turn-on is tau + 1.1 ms, about
 * 11 ms at 100 Hz, and only matters after MEASURE is set). */
#define ADXL313_RESET_DELAY_MS   (10U)

/* Full-resolution and +/-0.5 g 10-bit sensitivity (data sheet Table 1).
 * 10-bit mode halves it for each range step: 1024, 512, 256, 128. */
#define ADXL313_LSB_PER_G_MAX    (1024U)

#define ADXL313_DATA_LEN         (6U)
#define ADXL313_MG_PER_G         (1000)

/* Pause after a data read before the next FIFO pop or FIFO_STATUS read,
 * so the FIFO has moved the next sample into the data registers.
 * Datasheet: at least 5 us from the end of the data read (register 0x37
 * to 0x38 transition, or CS going high) to the next FIFO or FIFO_STATUS
 * read. */
#define ADXL313_FIFO_POP_DELAY_US (5U)

/* ---- Private helpers --------------------------------------------------- */

static void prv_lock(const adxl313_t *dev)
{
    if (dev->bus.lock != NULL)
    {
        dev->bus.lock(dev->bus.ctx);
    }
}

static void prv_unlock(const adxl313_t *dev)
{
    if (dev->bus.unlock != NULL)
    {
        dev->bus.unlock(dev->bus.ctx);
    }
}

/* Unlocked access: callers must hold the lock. */
static adxl313_status_t prv_read(const adxl313_t *dev, uint8_t reg,
                                 uint8_t *buf, size_t len)
{
    int32_t rc = dev->bus.read(dev->bus.ctx, reg, buf, len);

    return (rc == 0) ? ADXL313_OK : ADXL313_ERR_BUS;
}

static adxl313_status_t prv_write(const adxl313_t *dev, uint8_t reg,
                                  const uint8_t *buf, size_t len)
{
    int32_t rc = dev->bus.write(dev->bus.ctx, reg, buf, len);

    return (rc == 0) ? ADXL313_OK : ADXL313_ERR_BUS;
}

static bool prv_is_ready(const adxl313_t *dev)
{
    return (dev != NULL) && dev->attached;
}

static adxl313_status_t prv_validate(const adxl313_config_t *cfg)
{
    adxl313_status_t st = ADXL313_OK;

    if (((uint32_t)cfg->odr < (uint32_t)ADXL313_ODR_6_25HZ) ||
        ((uint32_t)cfg->odr > (uint32_t)ADXL313_ODR_3200HZ) ||
        ((uint32_t)cfg->range > (uint32_t)ADXL313_RANGE_4G))
    {
        st = ADXL313_ERR_PARAM;
    }
    else if (cfg->low_power &&
             (((uint32_t)cfg->odr < (uint32_t)ADXL313_ODR_12_5HZ) ||
              ((uint32_t)cfg->odr > (uint32_t)ADXL313_ODR_400HZ)))
    {
        st = ADXL313_ERR_PARAM;
    }
    else if ((uint32_t)cfg->fifo.mode > (uint32_t)ADXL313_FIFO_STREAM)
    {
        /* Trigger mode needs the activity config (later phase). */
        st = ADXL313_ERR_PARAM;
    }
    else if ((cfg->fifo.mode != ADXL313_FIFO_BYPASS) &&
             ((cfg->fifo.watermark == 0U) ||
              (cfg->fifo.watermark > ADXL313_FIFO_CTL_SAMPLES_MSK)))
    {
        st = ADXL313_ERR_PARAM;
    }
    else
    {
        /* Valid. */
    }

    return st;
}

/* Single-byte write, optionally read back and compared. */
static adxl313_status_t prv_write_u8(adxl313_t *dev, uint8_t reg,
                                     uint8_t val)
{
    adxl313_status_t st = adxl313_reg_write(dev, reg, &val, 1U);

#ifdef ADXL313_VERIFY_WRITES
    if (st == ADXL313_OK)
    {
        uint8_t rb = 0U;

        st = adxl313_reg_read(dev, reg, &rb, 1U);
        if ((st == ADXL313_OK) && (rb != val))
        {
            st = ADXL313_ERR_BUS;
        }
    }
#endif

    return st;
}

static void prv_delay_us(const adxl313_t *dev, uint32_t us)
{
    if (dev->bus.delay_us != NULL)
    {
        dev->bus.delay_us(dev->bus.ctx, us);
    }
    else if (dev->bus.delay_ms != NULL)
    {
        dev->bus.delay_ms(dev->bus.ctx, 1U);
    }
    else
    {
        /* No delay available: SPI/I2C overhead is usually long enough. */
    }
}

/* Little-endian register pair to signed counts. */
static int16_t prv_le16(const uint8_t *p)
{
    uint16_t u = (uint16_t)((uint16_t)((uint16_t)p[1] << 8U) |
                            (uint16_t)p[0]);

    return (int16_t)u;
}

/* ---- Public API -------------------------------------------------------- */

adxl313_status_t adxl313_attach(adxl313_t *dev, const adxl313_bus_t *bus)
{
    adxl313_status_t st = ADXL313_ERR_PARAM;

    if ((dev != NULL) && (bus != NULL) &&
        (bus->read != NULL) && (bus->write != NULL))
    {
        dev->bus       = *bus;
        dev->attached  = true;
        dev->lsb_per_g = 0U;
        st             = ADXL313_OK;
    }

    return st;
}

adxl313_status_t adxl313_reg_read(adxl313_t *dev, uint8_t reg,
                                  uint8_t *buf, size_t len)
{
    adxl313_status_t st;

    if (!prv_is_ready(dev))
    {
        st = ADXL313_ERR_STATE;
    }
    else if ((buf == NULL) || (len == 0U))
    {
        st = ADXL313_ERR_PARAM;
    }
    else
    {
        prv_lock(dev);
        st = prv_read(dev, reg, buf, len);
        prv_unlock(dev);
    }

    return st;
}

adxl313_status_t adxl313_reg_write(adxl313_t *dev, uint8_t reg,
                                   const uint8_t *buf, size_t len)
{
    adxl313_status_t st;

    if (!prv_is_ready(dev))
    {
        st = ADXL313_ERR_STATE;
    }
    else if ((buf == NULL) || (len == 0U))
    {
        st = ADXL313_ERR_PARAM;
    }
    else
    {
        prv_lock(dev);
        st = prv_write(dev, reg, buf, len);
        prv_unlock(dev);
    }

    return st;
}

adxl313_status_t adxl313_reg_update(adxl313_t *dev, uint8_t reg,
                                    uint8_t mask, uint8_t value)
{
    adxl313_status_t st;
    uint8_t          cur = 0U;

    if (!prv_is_ready(dev))
    {
        st = ADXL313_ERR_STATE;
    }
    else
    {
        prv_lock(dev);

        st = prv_read(dev, reg, &cur, 1U);
        if (st == ADXL313_OK)
        {
            cur = (uint8_t)((uint8_t)(cur & (uint8_t)(~mask)) |
                            (uint8_t)(value & mask));
            st = prv_write(dev, reg, &cur, 1U);
        }

        prv_unlock(dev);
    }

    return st;
}

adxl313_status_t adxl313_read_id(adxl313_t *dev, adxl313_id_t *id)
{
    adxl313_status_t st;
    uint8_t          raw[4] = { 0U, 0U, 0U, 0U };

    if (id == NULL)
    {
        st = ADXL313_ERR_PARAM;
    }
    else
    {
        /* DEVID_0, DEVID_1, PARTID, REVID are contiguous (0x00..0x03). */
        st = adxl313_reg_read(dev, ADXL313_REG_DEVID_0, raw,
                              sizeof(raw));
        if (st == ADXL313_OK)
        {
            id->devid_0 = raw[0];
            id->devid_1 = raw[1];
            id->part_id = raw[2];
            id->rev_id  = raw[3];
        }
    }

    return st;
}

adxl313_status_t adxl313_probe(adxl313_t *dev)
{
    adxl313_id_t     id;
    adxl313_status_t st = adxl313_read_id(dev, &id);

    if (st == ADXL313_OK)
    {
        if ((id.devid_0 != ADXL313_DEVID_0_VAL) ||
            (id.devid_1 != ADXL313_DEVID_1_VAL) ||
            (id.part_id != ADXL313_PART_ID_VAL))
        {
            st = ADXL313_ERR_ID;
        }
    }

    return st;
}

adxl313_status_t adxl313_init(adxl313_t *dev, const adxl313_config_t *cfg)
{
    adxl313_status_t st;
    uint8_t          pwr;
    uint8_t          bw;
    uint8_t          fmt;
    uint8_t          fifo;
    uint8_t          src = 0U;
    uint32_t         i;

    if (!prv_is_ready(dev))
    {
        return ADXL313_ERR_STATE;
    }
    if ((cfg == NULL) || (dev->bus.delay_ms == NULL))
    {
        return ADXL313_ERR_PARAM;
    }

    st = prv_validate(cfg);
    if (st != ADXL313_OK)
    {
        return st;
    }

    dev->lsb_per_g = 0U;

    /* Soft reset (not verified: the register does not read back). */
    {
        const uint8_t cmd = ADXL313_SOFT_RESET_CMD;

        st = adxl313_reg_write(dev, ADXL313_REG_SOFT_RESET, &cmd, 1U);
    }
    if (st != ADXL313_OK)
    {
        return st;
    }
    dev->bus.delay_ms(dev->bus.ctx, ADXL313_RESET_DELAY_MS);

    st = adxl313_probe(dev);
    if (st != ADXL313_OK)
    {
        return st;
    }

    pwr = cfg->i2c_disable ? (uint8_t)ADXL313_POWER_CTL_I2C_DISABLE :
                             (uint8_t)0U;

    bw = (uint8_t)((uint8_t)cfg->odr & ADXL313_BW_RATE_RATE_MSK);
    if (cfg->low_power)
    {
        bw = (uint8_t)(bw | ADXL313_BW_RATE_LOW_POWER);
    }

    fmt = (uint8_t)((uint8_t)cfg->range & ADXL313_DATA_FORMAT_RANGE_MSK);
    if (cfg->full_res)
    {
        fmt = (uint8_t)(fmt | ADXL313_DATA_FORMAT_FULL_RES);
    }

    /* Trigger bit left at 0 (INT1). Watermark only matters outside bypass. */
    fifo = (uint8_t)(((uint32_t)cfg->fifo.mode <<
                      ADXL313_FIFO_CTL_MODE_SHIFT) &
                     ADXL313_FIFO_CTL_MODE_MSK);
    if (cfg->fifo.mode != ADXL313_FIFO_BYPASS)
    {
        fifo = (uint8_t)(fifo | (uint8_t)(cfg->fifo.watermark &
                                          ADXL313_FIFO_CTL_SAMPLES_MSK));
    }

    /* Configure in standby (MEASURE = 0), then start measuring. */
    {
        const uint8_t regs[] =
        {
            ADXL313_REG_POWER_CTL,
            ADXL313_REG_BW_RATE,
            ADXL313_REG_DATA_FORMAT,
            ADXL313_REG_FIFO_CTL,
            ADXL313_REG_INT_ENABLE,    /* all off (polled) */
            ADXL313_REG_INT_MAP        /* all INT1         */
        };
        const uint8_t vals[] = { pwr, bw, fmt, fifo, 0U, 0U };

        for (i = 0U; (i < (uint32_t)sizeof(regs)) && (st == ADXL313_OK); i++)
        {
            st = prv_write_u8(dev, regs[i], vals[i]);
        }
    }

    /* Clear anything latched before the configuration. */
    if (st == ADXL313_OK)
    {
        st = adxl313_reg_read(dev, ADXL313_REG_INT_SOURCE, &src, 1U);
    }

    if (st == ADXL313_OK)
    {
        st = prv_write_u8(dev, ADXL313_REG_POWER_CTL,
                          (uint8_t)(pwr | ADXL313_POWER_CTL_MEASURE));
    }

    if (st == ADXL313_OK)
    {
        dev->lsb_per_g = cfg->full_res ?
            (uint16_t)ADXL313_LSB_PER_G_MAX :
            (uint16_t)(ADXL313_LSB_PER_G_MAX >> (uint32_t)cfg->range);
    }

    return st;
}

adxl313_status_t adxl313_read_raw(adxl313_t *dev, adxl313_raw_t *raw)
{
    adxl313_status_t st;
    uint8_t          d[ADXL313_DATA_LEN];

    if (raw == NULL)
    {
        return ADXL313_ERR_PARAM;
    }

    /* One burst so X, Y and Z come from the same sample. */
    st = adxl313_reg_read(dev, ADXL313_REG_DATAX0, d, sizeof(d));
    if (st == ADXL313_OK)
    {
        raw->x = prv_le16(&d[0]);
        raw->y = prv_le16(&d[2]);
        raw->z = prv_le16(&d[4]);
    }

    return st;
}

adxl313_status_t adxl313_raw_to_mg(const adxl313_t *dev,
                                   const adxl313_raw_t *raw,
                                   adxl313_mg_t *mg)
{
    int32_t lsb;

    if ((raw == NULL) || (mg == NULL))
    {
        return ADXL313_ERR_PARAM;
    }
    if (!prv_is_ready(dev) || (dev->lsb_per_g == 0U))
    {
        return ADXL313_ERR_STATE;
    }

    lsb   = (int32_t)dev->lsb_per_g;
    mg->x = ((int32_t)raw->x * ADXL313_MG_PER_G) / lsb;
    mg->y = ((int32_t)raw->y * ADXL313_MG_PER_G) / lsb;
    mg->z = ((int32_t)raw->z * ADXL313_MG_PER_G) / lsb;

    return ADXL313_OK;
}

adxl313_status_t adxl313_read_mg(adxl313_t *dev, adxl313_mg_t *mg)
{
    adxl313_status_t st;
    adxl313_raw_t    raw;

    if (mg == NULL)
    {
        return ADXL313_ERR_PARAM;
    }
    if (!prv_is_ready(dev) || (dev->lsb_per_g == 0U))
    {
        return ADXL313_ERR_STATE;
    }

    st = adxl313_read_raw(dev, &raw);
    if (st == ADXL313_OK)
    {
        st = adxl313_raw_to_mg(dev, &raw, mg);
    }

    return st;
}

adxl313_status_t adxl313_int_source(adxl313_t *dev, uint8_t *src)
{
    if (src == NULL)
    {
        return ADXL313_ERR_PARAM;
    }

    return adxl313_reg_read(dev, ADXL313_REG_INT_SOURCE, src, 1U);
}

adxl313_status_t adxl313_fifo_entries(adxl313_t *dev, uint8_t *entries)
{
    adxl313_status_t st;
    uint8_t          v = 0U;

    if (entries == NULL)
    {
        return ADXL313_ERR_PARAM;
    }

    st = adxl313_reg_read(dev, ADXL313_REG_FIFO_STATUS, &v, 1U);
    if (st == ADXL313_OK)
    {
        *entries = (uint8_t)(v & ADXL313_FIFO_STATUS_ENTRIES_MSK);
    }

    return st;
}

adxl313_status_t adxl313_fifo_read(adxl313_t *dev, adxl313_raw_t *buf,
                                   size_t max, size_t *count)
{
    adxl313_status_t st;
    uint8_t          entries = 0U;
    size_t           n;
    size_t           i;

    if ((buf == NULL) || (count == NULL) || (max == 0U))
    {
        return ADXL313_ERR_PARAM;
    }

    *count = 0U;

    st = adxl313_fifo_entries(dev, &entries);
    if (st == ADXL313_OK)
    {
        n = (size_t)entries;
        if (n > max)
        {
            n = max;  /* The rest stays in the FIFO for the next call. */
        }

        for (i = 0U; (i < n) && (st == ADXL313_OK); i++)
        {
            st = adxl313_read_raw(dev, &buf[i]);
            if (st == ADXL313_OK)
            {
                *count = i + 1U;
                prv_delay_us(dev, ADXL313_FIFO_POP_DELAY_US);
            }
        }
    }

    return st;
}
