/**
 * @file    anchor.h
 * @brief   Connection anchor points and the controller clock on the app core
 *          (step 9, sync method D, RD-4 amendment 2026-12-29).
 *
 * The network core's SoftDevice Controller reports, for every connection
 * event with a packet received, its event counter and anchor time on the
 * controller clock (net core RTC0, us). The app core mirrors that clock on
 * its own RTC0, cleared through IPC channel 4 when the net core starts its
 * RTC0 (MPSL_TRIGGER_IPC_TASK_ON_RTC_START), as the NCS sample
 * conn_time_sync does (controller_time_nrf53_app.c).
 *
 * Style: BARR-C naming, MISRA-inspired subset.
 */

#ifndef ANCHOR_H
#define ANCHOR_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief  Register for the vendor HCI events and enable the anchor point
 *         reports. Call after bt_enable().
 * @return 0, or a negative error code.
 */
int32_t anchor_init(void);

/** The controller clock now, us, read on the app core's mirrored RTC0
 *  (30.5 us steps). */
uint64_t anchor_ctrl_time_us(void);

/**
 * @brief  Map a controller time (an anchor point, us) onto local time, the
 *         sample clock (TIMER2) of sampling_local_us(), through the tie
 *         fit (step 9a). Any thread.
 * @return false while the tie has too few pairs.
 */
bool anchor_to_local(uint64_t ctrl_us, int64_t *local_us);

/**
 * @brief  The anchor time (controller clock, us) of a recent connection
 *         event of the link (anchor_ring.h). Any thread.
 * @return false if that event is not among the recent ones.
 */
bool anchor_find(uint16_t event_counter, uint64_t *anchor_us);

/** Forget the anchors (the link closed; the next one counts from 0). */
void anchor_forget(void);

#endif /* ANCHOR_H */
