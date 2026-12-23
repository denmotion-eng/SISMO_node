/**
 * @file    timebase.c
 * @brief   Time base stub until time sync exists (step 9): local time only.
 */

#include <stddef.h>

#include "timebase.h"

int64_t timebase_from_local(int64_t local_us, bool *synced)
{
    if (synced != NULL)
    {
        *synced = false;  /* TIME_SYNCED stays clear until step 9 */
    }
    return local_us;
}
