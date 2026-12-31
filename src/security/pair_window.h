/**
 * @file    pair_window.h
 * @brief   BLE pairing window (step 10a, docs/security.md 3, SEC-3).
 *
 * Pure logic, host-tested: the caller gives the uptime and the bond count.
 * The window opens for a PAIR_OPEN (USB) or for PW_BOOT_S after boot while
 * the node has no bond. It closes when its time is up, on PAIR_OPEN 0, or
 * after one new bond. Inside, any central may pair while the bond table has
 * room (a bonded central may pair again); outside, every pairing is refused.
 *
 * Not thread-safe: the caller serialises the calls.
 */

#ifndef PAIR_WINDOW_H
#define PAIR_WINDOW_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Open after boot while the node has no bond (SEC-3). */
#define PW_BOOT_S   (300U)

typedef enum
{
    PW_ACCEPT = 0,
    PW_REFUSE_CLOSED,   /**< Window closed                          */
    PW_REFUSE_FULL      /**< Window open, bond table full           */
} pw_verdict_t;

typedef struct
{
    bool     open;
    uint32_t until_ms;  /**< Uptime the window closes at, when open */
} pair_window_t;

/** At boot: open for PW_BOOT_S if bonds is 0, else closed. */
void pw_init(pair_window_t *pw, uint32_t now_ms, uint8_t bonds);

/** Open for window_s seconds from now (replacing any time left); 0 closes. */
void pw_open(pair_window_t *pw, uint32_t now_ms, uint16_t window_s);

/** Close the window when its time is up. Returns true if it closed now. */
bool pw_tick(pair_window_t *pw, uint32_t now_ms);

/** True while the window is open (its time not up yet). */
bool pw_is_open(const pair_window_t *pw, uint32_t now_ms);

/** Whole seconds left, rounded up; 0 when closed. */
uint16_t pw_left_s(const pair_window_t *pw, uint32_t now_ms);

/**
 * May this central pair now? bonded: it has a bond already (pairing again);
 * bonds and max: the bond table's use and size.
 */
pw_verdict_t pw_pairing(const pair_window_t *pw, uint32_t now_ms,
                        bool bonded, uint8_t bonds, uint8_t max);

/** A pairing ended with a bond; was_new: not a central bonded before. A new
 *  bond closes the window. Returns true if that closed it. */
bool pw_bonded(pair_window_t *pw, bool was_new);

#ifdef __cplusplus
}
#endif

#endif /* PAIR_WINDOW_H */
