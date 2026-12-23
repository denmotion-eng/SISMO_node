/**
 * @file    flash_fake.c
 * @brief   In-memory NOR flash for host tests.
 */

#include <string.h>

#include "flash_fake.h"
#include "log_format.h"

#define FAKE_EIO   (-5)

static int32_t prv_read(void *ctx, uint32_t offset, uint8_t *buf, size_t len)
{
    flash_fake_t *f = (flash_fake_t *)ctx;

    if (f->dead || ((uint64_t)offset + len > f->size))
    {
        return FAKE_EIO;
    }
    (void)memcpy(buf, &f->mem[offset], len);
    return 0;
}

static int32_t prv_program(void *ctx, uint32_t offset, const uint8_t *buf,
                           size_t len)
{
    flash_fake_t *f = (flash_fake_t *)ctx;
    size_t        i;
    bool          counted = false;

    if (f->dead || ((uint64_t)offset + len > f->size))
    {
        return FAKE_EIO;
    }
    f->programs++;

    for (i = 0U; i < len; i++)
    {
        if (f->budget == 0)
        {
            f->dead = true;  /* power lost in the middle of the write */
            return FAKE_EIO;
        }
        if (f->budget > 0)
        {
            f->budget--;
        }
        if (((f->mem[offset + i] & buf[i]) != buf[i]) && !counted)
        {
            f->violations++;
            counted = true;
        }
        f->mem[offset + i] &= buf[i];
    }
    return 0;
}

static int32_t prv_erase(void *ctx, uint32_t offset, size_t len)
{
    flash_fake_t *f = (flash_fake_t *)ctx;

    if (f->dead || ((offset % LOG_BLOCK_SIZE) != 0U) ||
        ((len % LOG_BLOCK_SIZE) != 0U) || ((uint64_t)offset + len > f->size))
    {
        return FAKE_EIO;
    }
    if (f->budget == 0)
    {
        f->dead = true;
        return FAKE_EIO;
    }
    (void)memset(&f->mem[offset], 0xFF, len);
    f->erases += (uint32_t)(len / LOG_BLOCK_SIZE);
    f->erase_calls++;
    if (len == (16U * LOG_BLOCK_SIZE))
    {
        f->erase_64k++;
    }
    return 0;
}

void flash_fake_init(flash_fake_t *f, uint8_t *mem, uint32_t size,
                     log_flash_t *iface)
{
    (void)memset(f, 0, sizeof(*f));
    (void)memset(mem, 0xFF, size);
    f->mem    = mem;
    f->size   = size;
    f->budget = -1;

    iface->read    = prv_read;
    iface->program = prv_program;
    iface->erase   = prv_erase;
    iface->ctx     = f;
    iface->size    = size;
}

void flash_fake_power_loss_after(flash_fake_t *f, int64_t bytes)
{
    f->budget = bytes;
}

void flash_fake_power_on(flash_fake_t *f)
{
    f->dead   = false;
    f->budget = -1;
}
