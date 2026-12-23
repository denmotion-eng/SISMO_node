/**
 * @file    cpu_clock.c
 * @brief   nRF5340 application core at 128 MHz (CONFIG_SISMO_CPU_CLOCK_128MHZ).
 *
 * The startup code leaves HFCLK divided by 2 (64 MHz, errata 42 workaround).
 * Set the divider to 1 before any driver starts, then refresh
 * SystemCoreClock: k_busy_wait() (nrfx_coredep_delay_us) and the SPIM
 * frequency check read it at run time.
 */

#include <zephyr/init.h>
#include <hal/nrf_clock.h>
#include <nrfx.h>  /* SystemCoreClock, SystemCoreClockUpdate() */

static int prv_cpu_clock_init(void)
{
    nrf_clock_hfclk_div_set(NRF_CLOCK, NRF_CLOCK_HFCLK_DIV_1);
    SystemCoreClockUpdate();

    return (SystemCoreClock == 128000000UL) ? 0 : -1;
}

SYS_INIT(prv_cpu_clock_init, PRE_KERNEL_1, 0);
