/**
 * @file    anchor_ring.h
 * @brief   Recent connection anchor points, found by event counter (step
 *          9b, sync method D).
 *
 * A SYNC_BEACON says "event N was at receiver time T". The node keeps its
 * own anchor time of each recent event, so it can find event N and form
 * the pair (its time of N, T). The beacon uses an anchor at most about one
 * interval old and arrives within a few intervals, so a few seconds are
 * kept: ANCHOR_RING_N events is 7.7 s at 30 ms and 1.9 s at 7.5 ms.
 *
 * Pure code (host-tested, tests/anchor_ring).
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#ifndef ANCHOR_RING_H
#define ANCHOR_RING_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ANCHOR_RING_N   (256U)

typedef struct
{
    uint16_t counter[ANCHOR_RING_N];
    uint64_t anchor_us[ANCHOR_RING_N];
    uint32_t n;
    uint32_t next;
} anchor_ring_t;

/** Empty (also after a disconnection: counters restart per link). */
void anchor_ring_init(anchor_ring_t *r);

/** Add the anchor of one connection event. */
void anchor_ring_add(anchor_ring_t *r, uint16_t counter, uint64_t anchor_us);

/**
 * Find an event, newest first.
 * @return false if it is not in the ring (too old, or never reported: a
 *         report needs a packet received in that event).
 */
bool anchor_ring_find(const anchor_ring_t *r, uint16_t counter,
                      uint64_t *anchor_us);

#ifdef __cplusplus
}
#endif

#endif /* ANCHOR_RING_H */
