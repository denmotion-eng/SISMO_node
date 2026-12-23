/**
 * @file    temp_sensor.c
 * @brief   Enclosure temperature from the TMP1075 (one-shot).
 *
 * The sensor is the devicetree alias temp0; without it every read returns
 * -ENODEV.
 */

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>

#include "temp_sensor.h"

#define TEMP_NODE   DT_ALIAS(temp0)

#if DT_NODE_HAS_STATUS_OKAY(TEMP_NODE)
static const struct device *const s_dev = DEVICE_DT_GET(TEMP_NODE);
#else
static const struct device *const s_dev = NULL;
#endif

static K_MUTEX_DEFINE(s_lock);

int32_t temp_sensor_read(int32_t *milli_c)
{
    struct sensor_value val;
    int                 rc;

    if (milli_c == NULL)
    {
        return -EINVAL;
    }
    if ((s_dev == NULL) || !device_is_ready(s_dev))
    {
        return -ENODEV;
    }

    (void)k_mutex_lock(&s_lock, K_FOREVER);
    rc = sensor_sample_fetch(s_dev);
    if (rc == 0)
    {
        rc = sensor_channel_get(s_dev, SENSOR_CHAN_AMBIENT_TEMP, &val);
    }
    (void)k_mutex_unlock(&s_lock);

    if (rc == 0)
    {
        *milli_c = (int32_t)sensor_value_to_milli(&val);
    }
    return (int32_t)rc;
}
