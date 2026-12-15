/**
 * @file    main_probe.c
 * @brief   ADXL313 bring-up: ID sanity check, then live data on the UART.
 *
 * Bare-metal, Cortex-A53, SDT flow. Called from helloworld.c (no main()
 * here). With no sensor connected, MISO floats high and the ID reads back
 * as 0xFF 0xFF 0xFF.
 */

#include "sleep.h"
#include "xil_printf.h"
#include "xiltimer.h"
#include "xparameters.h"

#include "adxl313.h"
#include "adxl313_port_xspi.h"
#include "main_probe.h"

#ifndef SDT
#define ADXL313_SPI_ID  XPAR_AXI_QUAD_SPI_0_DEVICE_ID
#else
#define ADXL313_SPI_ID  XPAR_AXI_QUAD_SPI_0_BASEADDR
#endif

#define ADXL313_SPI_SLAVE_INDEX  (0U)  /* SS line 0 wired to ADXL313 CS */
#define ADXL313_APP_WATERMARK    (16U) /* samples per batch */

/* Static allocation only. */
static adxl313_port_xspi_t g_port;
static adxl313_t           g_dev;
static adxl313_raw_t       g_fifo_buf[ADXL313_FIFO_MAX_ENTRIES];

/* Capture: 800 Hz, 4096 samples (~5.1 s, 24 KB). */
#define ADXL313_CAP_ODR_HZ       (800U)
static adxl313_raw_t       g_cap_buf[ADXL313_CAP_MAX_SAMPLES];

int32_t adxl313_probe_run(void)
{
    adxl313_bus_t    bus;
    adxl313_id_t     id;
    adxl313_status_t st;

    if (adxl313_port_xspi_init(&g_port, ADXL313_SPI_ID,
                               ADXL313_SPI_SLAVE_INDEX) != 0)
    {
        xil_printf("SPI init failed\r\n");
        return -1;
    }

    /* Measured on the loaded bitstream; xparameters.h says
     * XPAR_AXI_QUAD_SPI_0_FIFO_SIZE. */
    xil_printf("AXI Quad SPI TX FIFO depth: measured %u, BSP %u\r\n",
               (unsigned int)adxl313_port_xspi_fifo_depth(&g_port),
               (unsigned int)XPAR_AXI_QUAD_SPI_0_FIFO_SIZE);

    adxl313_port_xspi_get_bus(&g_port, &bus);

    st = adxl313_attach(&g_dev, &bus);
    if (st != ADXL313_OK)
    {
        xil_printf("attach failed: %d\r\n", (int)st);
        return -1;
    }

    st = adxl313_read_id(&g_dev, &id);
    if (st != ADXL313_OK)
    {
        xil_printf("read_id failed: %d\r\n", (int)st);
        return -1;
    }

    xil_printf("DEVID_0=0x%02x DEVID_1=0x%02x PARTID=0x%02x "
               "REVID=0x%02x\r\n",
               (unsigned int)id.devid_0, (unsigned int)id.devid_1,
               (unsigned int)id.part_id, (unsigned int)id.rev_id);
    xil_printf("(expected 0xad 0x1d 0xcb)\r\n");

    st = adxl313_probe(&g_dev);
    xil_printf("probe: %s (%d)\r\n",
               (st == ADXL313_OK) ? "ADXL313 found" : "FAILED", (int)st);

    return (st == ADXL313_OK) ? 0 : -1;
}

int32_t adxl313_stream_run(uint32_t period_ms)
{
    adxl313_config_t cfg;
    adxl313_mg_t     mg;
    adxl313_status_t st;

    cfg.odr         = ADXL313_ODR_100HZ;
    cfg.low_power   = false;
    cfg.range       = ADXL313_RANGE_4G;
    cfg.full_res    = true;
    cfg.i2c_disable = true;
    cfg.fifo.mode      = ADXL313_FIFO_BYPASS;
    cfg.fifo.watermark = 0U;

    st = adxl313_init(&g_dev, &cfg);
    if (st != ADXL313_OK)
    {
        xil_printf("init failed: %d\r\n", (int)st);
        return -1;
    }

    xil_printf("ADXL313 running: 100 Hz, +/-4 g, full res (%u LSB/g)\r\n",
               (unsigned int)g_dev.lsb_per_g);

    for (;;)
    {
        st = adxl313_read_mg(&g_dev, &mg);
        if (st != ADXL313_OK)
        {
            xil_printf("read failed: %d\r\n", (int)st);
            return -1;
        }

        xil_printf("X=%6d Y=%6d Z=%6d mg\r\n",
                   (int)mg.x, (int)mg.y, (int)mg.z);

        usleep((unsigned long)period_ms * 1000UL);
    }
}

int32_t adxl313_fifo_run(uint32_t poll_ms)
{
    adxl313_config_t cfg;
    adxl313_mg_t     mg;
    adxl313_status_t st;
    uint8_t          src = 0U;
    size_t           count = 0U;
    size_t           i;
    uint32_t         seq = 0U;
    uint32_t         batches = 0U;
    uint32_t         overruns = 0U;

    cfg.odr            = ADXL313_ODR_100HZ;
    cfg.low_power      = false;
    cfg.range          = ADXL313_RANGE_4G;
    cfg.full_res       = true;
    cfg.i2c_disable    = true;
    cfg.fifo.mode      = ADXL313_FIFO_STREAM;
    cfg.fifo.watermark = (uint8_t)ADXL313_APP_WATERMARK;

    st = adxl313_init(&g_dev, &cfg);
    if (st != ADXL313_OK)
    {
        xil_printf("init failed: %d\r\n", (int)st);
        return -1;
    }

    xil_printf("ADXL313 FIFO stream: 100 Hz, +/-4 g, full res, "
               "watermark %u, poll %u ms\r\n",
               (unsigned int)ADXL313_APP_WATERMARK, (unsigned int)poll_ms);

    for (;;)
    {
        /* Polled: INT_ENABLE is 0, but WATERMARK/OVERRUN still latch. */
        st = adxl313_int_source(&g_dev, &src);
        if (st != ADXL313_OK)
        {
            xil_printf("INT_SOURCE read failed: %d\r\n", (int)st);
            return -1;
        }

        if ((src & ADXL313_INT_OVERRUN) != 0U)
        {
            overruns++;
            /* Stream mode: set when the FIFO is full; older samples are
             * overwritten from then on, so a gap is likely here. */
            xil_printf("!!! OVERRUN: FIFO full, samples may be lost "
                       "before #%u\r\n", (unsigned int)seq);
        }

        if ((src & (uint8_t)(ADXL313_INT_WATERMARK |
                             ADXL313_INT_OVERRUN)) != 0U)
        {
            st = adxl313_fifo_read(&g_dev, g_fifo_buf,
                                   ADXL313_FIFO_MAX_ENTRIES, &count);
            if (st != ADXL313_OK)
            {
                xil_printf("FIFO read failed: %d\r\n", (int)st);
                return -1;
            }

            for (i = 0U; i < count; i++)
            {
                (void)adxl313_raw_to_mg(&g_dev, &g_fifo_buf[i], &mg);
                xil_printf("#%6u X=%6d Y=%6d Z=%6d mg\r\n",
                           (unsigned int)(seq + (uint32_t)i),
                           (int)mg.x, (int)mg.y, (int)mg.z);
            }

            seq += (uint32_t)count;
            batches++;
            xil_printf("--- batch %u: %u samples, total %u, "
                       "overruns %u\r\n",
                       (unsigned int)batches, (unsigned int)count,
                       (unsigned int)seq, (unsigned int)overruns);
        }

        usleep((unsigned long)poll_ms * 1000UL);
    }
}

int32_t adxl313_capture_run(uint32_t n_samples)
{
    adxl313_config_t cfg;
    adxl313_mg_t     mg;
    adxl313_status_t st;
    uint8_t          src = 0U;
    size_t           count = 0U;
    uint32_t         n = 0U;
    uint32_t         i;
    uint32_t         drains = 0U;
    XTime            t0 = 0U;
    XTime            t1 = 0U;
    XTime            timeout;
    uint64_t         elapsed_us;
    uint64_t         rate_mhz;

    if ((n_samples == 0U) || (n_samples > ADXL313_CAP_MAX_SAMPLES))
    {
        xil_printf("capture: n_samples must be 1..%u\r\n",
                   (unsigned int)ADXL313_CAP_MAX_SAMPLES);
        return -1;
    }

    cfg.odr            = ADXL313_ODR_800HZ;
    cfg.low_power      = false;
    cfg.range          = ADXL313_RANGE_4G;
    cfg.full_res       = true;
    cfg.i2c_disable    = true;
    cfg.fifo.mode      = ADXL313_FIFO_STREAM;
    cfg.fifo.watermark = (uint8_t)ADXL313_APP_WATERMARK;

    st = adxl313_init(&g_dev, &cfg);
    if (st != ADXL313_OK)
    {
        xil_printf("capture: init failed: %d\r\n", (int)st);
        return -1;
    }

    /* Abort if the capture takes more than twice its nominal time + 1 s
     * (sensor stopped, wiring problem, ...). */
    timeout = (XTime)(((uint64_t)n_samples * 2U *
                       (uint64_t)COUNTS_PER_SECOND) /
                      (uint64_t)ADXL313_CAP_ODR_HZ) +
              (XTime)COUNTS_PER_SECOND;

    xil_printf("capture: %u samples at %u Hz (~%u ms), no printing "
               "until done...\r\n",
               (unsigned int)n_samples, (unsigned int)ADXL313_CAP_ODR_HZ,
               (unsigned int)((n_samples * 1000U) / ADXL313_CAP_ODR_HZ));

    /*
     * Busy-poll, no printing and no sleep: the 32-sample FIFO fills in
     * 40 ms at 800 Hz and the watermark (16) fires every 20 ms; one drain
     * of 16 samples takes well under 1 ms of SPI time.
     */
    XTime_GetTime(&t0);
    while (n < n_samples)
    {
        st = adxl313_int_source(&g_dev, &src);
        if (st != ADXL313_OK)
        {
            xil_printf("capture: INT_SOURCE read failed: %d\r\n", (int)st);
            return -1;
        }

        if ((src & ADXL313_INT_OVERRUN) != 0U)
        {
            xil_printf("capture: OVERRUN after %u samples, data has a gap,"
                       " capture discarded\r\n", (unsigned int)n);
            return -1;
        }

        if ((src & ADXL313_INT_WATERMARK) != 0U)
        {
            st = adxl313_fifo_read(&g_dev, &g_cap_buf[n],
                                   (size_t)(n_samples - n), &count);
            if (st != ADXL313_OK)
            {
                xil_printf("capture: FIFO read failed: %d\r\n", (int)st);
                return -1;
            }
            n += (uint32_t)count;
            drains++;
        }

        XTime_GetTime(&t1);
        if ((t1 - t0) > timeout)
        {
            xil_printf("capture: timeout after %u samples\r\n",
                       (unsigned int)n);
            return -1;
        }
    }
    XTime_GetTime(&t1);

    /* Approximate: includes up to one watermark period of latency. */
    elapsed_us = ((uint64_t)(t1 - t0) * 1000000U) /
                 (uint64_t)COUNTS_PER_SECOND;
    rate_mhz   = (elapsed_us > 0U) ?
                 (((uint64_t)n * 1000000000U) / elapsed_us) : 0U;

    /* Dump. Format parsed by tools/plot_fft.py. */
    xil_printf("# ADXL313 capture\r\n");
    xil_printf("# odr_hz=%u range_g=4 lsb_per_g=%u samples=%u "
               "elapsed_us=%u drains=%u\r\n",
               (unsigned int)ADXL313_CAP_ODR_HZ,
               (unsigned int)g_dev.lsb_per_g, (unsigned int)n,
               (unsigned int)elapsed_us, (unsigned int)drains);
    xil_printf("# measured_rate_hz=%u.%03u (approximate)\r\n",
               (unsigned int)(rate_mhz / 1000U),
               (unsigned int)(rate_mhz % 1000U));
    xil_printf("BEGIN_CSV\r\n");
    xil_printf("n,x_mg,y_mg,z_mg\r\n");

    for (i = 0U; i < n; i++)
    {
        (void)adxl313_raw_to_mg(&g_dev, &g_cap_buf[i], &mg);
        xil_printf("%u,%d,%d,%d\r\n", (unsigned int)i,
                   (int)mg.x, (int)mg.y, (int)mg.z);
    }

    xil_printf("END_CSV\r\n");

    return 0;
}
