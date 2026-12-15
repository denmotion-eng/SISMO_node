/**
 * @file    adxl313_regs.h
 * @brief   ADXL313 register map and bit masks.
 *
 * Bus-neutral: nothing SPI- or I2C-specific lives here.
 *
 * Checked against the ADXL313 data sheet Rev. D (Table 15 register map and
 * register definitions).
 */

#ifndef ADXL313_REGS_H
#define ADXL313_REGS_H

/* ---- Register addresses ------------------------------------------------ */
#define ADXL313_REG_DEVID_0         (0x00U)
#define ADXL313_REG_DEVID_1         (0x01U)
#define ADXL313_REG_PART_ID         (0x02U)
#define ADXL313_REG_REVID           (0x03U)  /* silicon revision */
#define ADXL313_REG_XID             (0x04U)  /* semi-unique serial number */
#define ADXL313_REG_SOFT_RESET      (0x18U)
#define ADXL313_REG_OFS_X           (0x1EU)
#define ADXL313_REG_OFS_Y           (0x1FU)
#define ADXL313_REG_OFS_Z           (0x20U)
#define ADXL313_REG_THRESH_ACT      (0x24U)
#define ADXL313_REG_THRESH_INACT    (0x25U)
#define ADXL313_REG_TIME_INACT      (0x26U)
#define ADXL313_REG_ACT_INACT_CTL   (0x27U)
#define ADXL313_REG_BW_RATE         (0x2CU)
#define ADXL313_REG_POWER_CTL       (0x2DU)
#define ADXL313_REG_INT_ENABLE      (0x2EU)
#define ADXL313_REG_INT_MAP         (0x2FU)
#define ADXL313_REG_INT_SOURCE      (0x30U)
#define ADXL313_REG_DATA_FORMAT     (0x31U)
#define ADXL313_REG_DATAX0          (0x32U)  /* DATAX0..DATAZ1 = 0x32..0x37 */
#define ADXL313_REG_FIFO_CTL        (0x38U)
#define ADXL313_REG_FIFO_STATUS     (0x39U)

/* ---- Expected identification values ------------------------------------ */
#define ADXL313_DEVID_0_VAL         (0xADU)
#define ADXL313_DEVID_1_VAL         (0x1DU)
#define ADXL313_PART_ID_VAL         (0xCBU)

/* ---- SOFT_RESET -------------------------------------------------------- */
#define ADXL313_SOFT_RESET_CMD      (0x52U)

/* ---- BW_RATE ----------------------------------------------------------- */
#define ADXL313_BW_RATE_RATE_MSK    (0x0FU)  /* ODR code, bandwidth = ODR/2 */
#define ADXL313_BW_RATE_LOW_POWER   (0x10U)

/* ODR codes for BW_RATE[3:0] (data sheet Table 7). Low power mode is
 * only useful for 12.5..400 Hz (Table 8). */
#define ADXL313_RATE_6_25HZ         (0x06U)
#define ADXL313_RATE_12_5HZ         (0x07U)
#define ADXL313_RATE_25HZ           (0x08U)
#define ADXL313_RATE_50HZ           (0x09U)
#define ADXL313_RATE_100HZ          (0x0AU)
#define ADXL313_RATE_200HZ          (0x0BU)
#define ADXL313_RATE_400HZ          (0x0CU)
#define ADXL313_RATE_800HZ          (0x0DU)
#define ADXL313_RATE_1600HZ         (0x0EU)
#define ADXL313_RATE_3200HZ         (0x0FU)

/* ---- POWER_CTL --------------------------------------------------------- */
#define ADXL313_POWER_CTL_WAKEUP_MSK  (0x03U)
#define ADXL313_POWER_CTL_SLEEP       (0x04U)
#define ADXL313_POWER_CTL_MEASURE     (0x08U)
#define ADXL313_POWER_CTL_AUTO_SLEEP  (0x10U)
#define ADXL313_POWER_CTL_LINK        (0x20U)
#define ADXL313_POWER_CTL_I2C_DISABLE (0x40U)  /* bit 6; bit 7 is reserved */

/* ---- DATA_FORMAT ------------------------------------------------------- */
#define ADXL313_DATA_FORMAT_RANGE_MSK (0x03U)
#define ADXL313_DATA_FORMAT_JUSTIFY   (0x04U)
#define ADXL313_DATA_FORMAT_FULL_RES  (0x08U)
#define ADXL313_DATA_FORMAT_INT_INVERT (0x20U)
#define ADXL313_DATA_FORMAT_SPI_3WIRE (0x40U)  /* keep 0: 4-wire only */
#define ADXL313_DATA_FORMAT_SELF_TEST (0x80U)

/* ---- INT_ENABLE / INT_MAP / INT_SOURCE (same bit positions) ------------ */
#define ADXL313_INT_OVERRUN         (0x01U)
#define ADXL313_INT_WATERMARK       (0x02U)
#define ADXL313_INT_INACTIVITY      (0x08U)
#define ADXL313_INT_ACTIVITY        (0x10U)
#define ADXL313_INT_DATA_READY      (0x80U)

/* ---- ACT_INACT_CTL ----------------------------------------------------- */
#define ADXL313_ACT_INACT_ACT_Z     (0x10U)
#define ADXL313_ACT_INACT_ACT_Y     (0x20U)
#define ADXL313_ACT_INACT_ACT_X     (0x40U)
#define ADXL313_ACT_INACT_ACT_AC    (0x80U)  /* 1 = AC-coupled, 0 = DC */

/* ---- FIFO_CTL / FIFO_STATUS -------------------------------------------- */
#define ADXL313_FIFO_CTL_SAMPLES_MSK  (0x1FU)  /* watermark, 0..31 */
#define ADXL313_FIFO_CTL_TRIGGER      (0x20U)  /* 0 = trigger on INT1 */
#define ADXL313_FIFO_CTL_MODE_MSK     (0xC0U)
#define ADXL313_FIFO_CTL_MODE_SHIFT   (6U)     /* 0 bypass, 1 FIFO,
                                                  2 stream, 3 trigger */
#define ADXL313_FIFO_STATUS_ENTRIES_MSK (0x3FU)
#define ADXL313_FIFO_STATUS_TRIGGER   (0x80U)
#define ADXL313_FIFO_DEPTH            (32U)    /* samples in the FIFO */
/* FIFO_STATUS can report up to 33: 32 in the FIFO plus 1 at the output
 * filter (data sheet, Entries bits). Size drain buffers with this. */
#define ADXL313_FIFO_MAX_ENTRIES      (33U)

#endif /* ADXL313_REGS_H */
