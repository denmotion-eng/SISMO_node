/**
 * @file    anchor_ring.c
 * @brief   Recent anchor points by event counter (step 9b). See
 *          anchor_ring.h.
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#include <stddef.h>
#include <string.h>

#include "anchor_ring.h"

void anchor_ring_init(anchor_ring_t *r)
{
    if (r != NULL)
    {
        (void)memset(r, 0, sizeof(*r));
    }
}

void anchor_ring_add(anchor_ring_t *r, uint16_t counter, uint64_t anchor_us)
{
    if (r == NULL)
    {
        return;
    }
    r->counter[r->next]   = counter;
    r->anchor_us[r->next] = anchor_us;
    r->next               = (r->next + 1U) % ANCHOR_RING_N;
    if (r->n < ANCHOR_RING_N)
    {
        r->n++;
    }
}

bool anchor_ring_find(const anchor_ring_t *r, uint16_t counter,
                      uint64_t *anchor_us)
{
    uint32_t i;

    if ((r == NULL) || (anchor_us == NULL))
    {
        return false;
    }
    for (i = 1U; i <= r->n; i++)
    {
        uint32_t k = (r->next + ANCHOR_RING_N - i) % ANCHOR_RING_N;

        if (r->counter[k] == counter)
        {
            *anchor_us = r->anchor_us[k];
            return true;
        }
    }
    return false;
}
