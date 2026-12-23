/**
 * @file    temp_sensor.h
 * @brief   Enclosure temperature from the TMP1075 (one-shot), shared by the
 *          main loop and the protocol (GET_ENVIRONMENT, SELF_TEST).
 */

#ifndef TEMP_SENSOR_H
#define TEMP_SENSOR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * One-shot reading: the TMP1075 driver (shutdown-mode) starts a single
 * conversion and leaves the sensor in shutdown. Thread-safe.
 *
 * @param milli_c Receives the temperature in m°C.
 * @return 0, -ENODEV if the sensor is absent, or the driver's error.
 */
int32_t temp_sensor_read(int32_t *milli_c);

#ifdef __cplusplus
}
#endif

#endif /* TEMP_SENSOR_H */
