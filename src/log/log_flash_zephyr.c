/**
 * @file    log_flash_zephyr.c
 * @brief   Log flash backend on a Zephyr flash partition (step 6).
 *
 * Offsets from the log are relative to the partition. The flash map adds
 * the partition offset; the driver picks 64 KB block erases for aligned
 * 64 KB requests (nrf_qspi_nor), so the partition must start on a 64 KB
 * boundary (checked at build time).
 *
 * The QSPI driver needs 4-byte aligned addresses and lengths (except a
 * single write shorter than 4 bytes). Unaligned head and tail bytes are
 * padded with 0xFF, which programs nothing on NOR.
 */

#include <errno.h>
#include <string.h>

#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/storage/flash_map.h>

#include "log_flash_zephyr.h"

#define LOG_PART_NODE      DT_NODELABEL(sismo_log)

#if !DT_NODE_EXISTS(LOG_PART_NODE)
#error "Devicetree partition sismo_log is missing"
#endif

BUILD_ASSERT((DT_REG_ADDR(LOG_PART_NODE) % 65536U) == 0U,
             "sismo_log must start on a 64 KB boundary (RD-2)");
BUILD_ASSERT((DT_REG_SIZE(LOG_PART_NODE) % 4096U) == 0U,
             "sismo_log size must be a multiple of 4 KB");

#define LFZ_WORD           (4U)
#define LFZ_PAGE           (256U)   /* NOR page program size              */
#define LFZ_BIG_ERASE      (65536U)
#define LFZ_SMALL_ERASE    (4096U)

static const struct flash_area *s_fa;
static struct k_spinlock         s_lock;
static log_flash_stats_t         s_stats;

/* ---- Private helpers --------------------------------------------------- */

static uint32_t prv_now(void)
{
    return k_cycle_get_32();
}

static void prv_account(log_flash_timing_t *t, uint32_t start,
                        size_t bytes, int rc)
{
    uint32_t         us = k_cyc_to_us_floor32(k_cycle_get_32() - start);
    k_spinlock_key_t key = k_spin_lock(&s_lock);

    if (rc != 0)
    {
        s_stats.errors++;
    }
    else
    {
        if ((t->count == 0U) || (us < t->min_us))
        {
            t->min_us = us;
        }
        if (us > t->max_us)
        {
            t->max_us = us;
        }
        t->count++;
        t->total_us += (uint64_t)us;
        t->bytes    += (uint64_t)bytes;
    }
    k_spin_unlock(&s_lock, key);
}

/*
 * Write whole words (offset and len multiples of 4). The QSPI driver sends a
 * RAM, word-aligned source in one transfer; any other source goes through
 * its 4-byte stack buffer (CONFIG_NORDIC_QSPI_NOR_STACK_WRITE_BUFFER_SIZE),
 * one page program per word: measured 308 ms per 4 KB block. An unaligned
 * source is copied here into a word-aligned page buffer instead.
 */
static int prv_write_words(uint32_t offset, const uint8_t *buf, size_t len)
{
    uint32_t bounce[LFZ_PAGE / LFZ_WORD];
    size_t   n;
    int      rc = 0;

    if ((((uintptr_t)buf) % LFZ_WORD) == 0U)
    {
        rc = flash_area_write(s_fa, (off_t)offset, buf, len);
    }
    else
    {
        while ((rc == 0) && (len > 0U))
        {
            n = (len > LFZ_PAGE) ? LFZ_PAGE : len;
            (void)memcpy(bounce, buf, n);
            rc = flash_area_write(s_fa, (off_t)offset, bounce, n);
            offset += (uint32_t)n;
            buf    += n;
            len    -= n;
        }
    }

    return rc;
}

/* Program a run that may be unaligned: pad to whole words with 0xFF. */
static int prv_program_padded(uint32_t offset, const uint8_t *buf,
                              size_t len)
{
    uint8_t  word[LFZ_WORD];
    uint32_t head = offset % LFZ_WORD;
    size_t   n;
    size_t   mid;
    int      rc   = 0;

    if (head != 0U)
    {
        n = LFZ_WORD - head;
        if (n > len)
        {
            n = len;
        }
        (void)memset(word, 0xFF, sizeof(word));
        (void)memcpy(&word[head], buf, n);
        rc = flash_area_write(s_fa, (off_t)(offset - head), word,
                              sizeof(word));
        offset += (uint32_t)n;
        buf    += n;
        len    -= n;
    }

    mid = len - (len % LFZ_WORD);
    if ((rc == 0) && (mid > 0U))
    {
        rc = prv_write_words(offset, buf, mid);
        offset += (uint32_t)mid;
        buf    += mid;
        len    -= mid;
    }

    if ((rc == 0) && (len > 0U))
    {
        (void)memset(word, 0xFF, sizeof(word));
        (void)memcpy(word, buf, len);
        rc = flash_area_write(s_fa, (off_t)offset, word, sizeof(word));
    }

    return rc;
}

static int32_t prv_read(void *ctx, uint32_t offset, uint8_t *buf, size_t len)
{
    uint32_t t0 = prv_now();
    int      rc;

    (void)ctx;
    rc = flash_area_read(s_fa, (off_t)offset, buf, len);
    prv_account(&s_stats.read, t0, len, rc);

    return (int32_t)rc;
}

static int32_t prv_program(void *ctx, uint32_t offset, const uint8_t *buf,
                           size_t len)
{
    uint32_t t0 = prv_now();
    int      rc;

    (void)ctx;
    if (((offset % LFZ_WORD) == 0U) &&
        ((len % LFZ_WORD) == 0U))
    {
        rc = prv_write_words(offset, buf, len);
    }
    else
    {
        rc = prv_program_padded(offset, buf, len);
    }
    prv_account(&s_stats.program, t0, len, rc);

    return (int32_t)rc;
}

static int32_t prv_erase(void *ctx, uint32_t offset, size_t len)
{
    uint32_t t0;
    int      rc = 0;
    size_t   step;

    (void)ctx;

    /* One driver call per sector or block, so each is timed alone. */
    while ((len > 0U) && (rc == 0))
    {
        step = (((offset % LFZ_BIG_ERASE) == 0U) && (len >= LFZ_BIG_ERASE)) ?
               LFZ_BIG_ERASE : LFZ_SMALL_ERASE;
        t0 = prv_now();
        rc = flash_area_erase(s_fa, (off_t)offset, step);
        prv_account((step == LFZ_BIG_ERASE) ? &s_stats.erase_64k :
                    &s_stats.erase_4k, t0, step, rc);
        offset += (uint32_t)step;
        len    -= step;
    }

    return (int32_t)rc;
}

/* ---- Public API -------------------------------------------------------- */

int32_t log_flash_zephyr_init(log_flash_t *flash)
{
    int rc;

    if (flash == NULL)
    {
        return -EINVAL;
    }

    rc = flash_area_open(PARTITION_ID(sismo_log), &s_fa);
    if (rc != 0)
    {
        return (int32_t)rc;
    }
    if (!flash_area_device_is_ready(s_fa))
    {
        return -ENODEV;
    }

    flash->read    = prv_read;
    flash->program = prv_program;
    flash->erase   = prv_erase;
    flash->ctx     = NULL;
    flash->size    = (uint32_t)s_fa->fa_size;

    log_flash_zephyr_stats_reset();

    return 0;
}

void log_flash_zephyr_stats(log_flash_stats_t *stats)
{
    k_spinlock_key_t key;

    if (stats != NULL)
    {
        key    = k_spin_lock(&s_lock);
        *stats = s_stats;
        k_spin_unlock(&s_lock, key);
    }
}

void log_flash_zephyr_stats_reset(void)
{
    k_spinlock_key_t key = k_spin_lock(&s_lock);

    (void)memset(&s_stats, 0, sizeof(s_stats));
    k_spin_unlock(&s_lock, key);
}

uint32_t log_flash_zephyr_offset(void)
{
    return (s_fa != NULL) ? (uint32_t)s_fa->fa_off : 0U;
}

const char *log_flash_zephyr_device(void)
{
    return (s_fa != NULL) ? s_fa->fa_dev->name : "none";
}
