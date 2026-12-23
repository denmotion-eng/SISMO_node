/**
 * @file    preview.h
 * @brief   Live preview in the firmware (plan step 8): sampling tap,
 *          preview thread, BLE preview notifications.
 *
 * The sampling thread copies each chunk into a queue (never waits) while
 * the preview is active. A low-priority thread runs the preview engine
 * (preview_engine.h) and sends the events on the BLE Preview
 * characteristic. Events that find no room in the BLE queue are dropped;
 * the event seq shows the loss to the receiver.
 *
 * Active = a central subscribed to Preview, mode not off, and no download
 * running (P-4, docs/protocol.md 3.2). The protocol thread decides it.
 */

#ifndef PREVIEW_H
#define PREVIEW_H

#include <stdbool.h>
#include <stdint.h>

#include "preview_engine.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint32_t emitted;       /**< Events sent                          */
    uint32_t dropped;       /**< Events with no room in the BLE queue */
    uint32_t queue_drops;   /**< Chunks lost before the engine        */
    uint32_t resets;        /**< Chain restarts (gaps, config)        */
    bool     active;
} preview_stats_t;

/** Start the preview thread and attach the sampling tap. */
int32_t preview_start(void);

/** New settings (SET_PREVIEW); applied by the preview thread. */
void preview_set_config(const pv_config_t *cfg);

/** Feed the engine or not. Turning it on restarts the windows. */
void preview_set_active(bool active);

void preview_stats_get(preview_stats_t *st);

#ifdef __cplusplus
}
#endif

#endif /* PREVIEW_H */
