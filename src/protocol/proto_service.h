/**
 * @file    proto_service.h
 * @brief   Firmware side of the command protocol (step 7): one thread that
 *          owns the protocol context, the persisted configuration and the
 *          transports (USB CDC-ACM now, BLE in step 8).
 */

#ifndef PROTO_SERVICE_H
#define PROTO_SERVICE_H

#include <stdint.h>

#include "proto_cmd.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Load the persisted configuration (Zephyr settings), or the defaults.
 * Call before sampling_start(), which needs the rate and range.
 */
int32_t proto_service_load_config(proto_config_t *cfg);

/**
 * Start the protocol thread and the USB transport. Call after
 * recorder_init(): commands work on the recorder's log store.
 */
int32_t proto_service_start(void);

#ifdef __cplusplus
}
#endif

#endif /* PROTO_SERVICE_H */
