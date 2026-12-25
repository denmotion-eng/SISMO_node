/**
 * @file    timebase.c
 * @brief   Time base stub until time sync exists (step 9): local time only.
 */

#include <stddef.h>

#include "timebase.h"

int64_t timebase_extend_us(int64_t guess_us, uint32_t low32)
{
    /* Signed difference of the low 32 bits: in -2^31..2^31-1 us (+-35.8 min). */
    const uint32_t diff = low32 - (uint32_t)((uint64_t)guess_us & 0xFFFFFFFFU);

    return guess_us + (int64_t)(int32_t)diff;
}

int64_t timebase_from_local(int64_t local_us, bool *synced)
{
    if (synced != NULL)
    {
        *synced = false;  /* TIME_SYNCED stays clear until step 9 */
    }
    return local_us;
}
