/**
 * @file    usb_device.c
 * @brief   USB device bring-up: one CDC ACM function (SISMO copy of the class).
 *
 * Based on Zephyr's subsys/usb/device_next/app/cdc_acm_serial.c (Copyright
 * (c) 2024 Nordic Semiconductor ASA, SPDX-License-Identifier: Apache-2.0),
 * which only works with the upstream class. Registers the first instance of
 * "sismo,cdc-acm-uart" (class name sismo_cdc_0) and enables the device.
 */

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/logging/log.h>
#include <zephyr/usb/usbd.h>

#include "usb_device.h"

LOG_MODULE_REGISTER(usb_device, LOG_LEVEL_INF);

USBD_DEVICE_DEFINE(s_usbd, DEVICE_DT_GET(DT_NODELABEL(zephyr_udc0)),
                   CONFIG_SISMO_USB_VID, CONFIG_SISMO_USB_PID);

USBD_DESC_LANG_DEFINE(s_lang);
USBD_DESC_MANUFACTURER_DEFINE(s_mfr, CONFIG_SISMO_USB_MANUFACTURER);
USBD_DESC_PRODUCT_DEFINE(s_product, CONFIG_SISMO_USB_PRODUCT);
/* Serial number from the chip's device ID: tells the 4 nodes apart. */
USBD_DESC_SERIAL_NUMBER_DEFINE(s_sn);
USBD_DESC_CONFIG_DEFINE(s_fs_cfg_desc, "FS Configuration");
USBD_CONFIGURATION_DEFINE(s_fs_config, 0U, CONFIG_SISMO_USB_MAX_POWER,
                          &s_fs_cfg_desc);

int32_t usb_device_start(void)
{
    struct usbd_desc_node *const descs[] = { &s_lang, &s_mfr, &s_product,
                                             &s_sn };
    size_t i;
    int    rc = 0;

    for (i = 0U; (i < ARRAY_SIZE(descs)) && (rc == 0); i++)
    {
        rc = usbd_add_descriptor(&s_usbd, descs[i]);
    }
    if (rc == 0)
    {
        rc = usbd_add_configuration(&s_usbd, USBD_SPEED_FS, &s_fs_config);
    }
    if (rc == 0)
    {
        rc = usbd_register_class(&s_usbd, "sismo_cdc_0", USBD_SPEED_FS, 1U);
    }
    if (rc == 0)
    {
        /* Interface association: CDC ACM is a two-interface function. */
        rc = usbd_device_set_code_triple(&s_usbd, USBD_SPEED_FS,
                                         USB_BCC_MISCELLANEOUS, 0x02U, 0x01U);
    }
    if (rc == 0)
    {
        rc = usbd_init(&s_usbd);
    }
    if (rc == 0)
    {
        rc = usbd_enable(&s_usbd);
    }
    if (rc != 0)
    {
        LOG_ERR("USB device start failed (%d)", rc);
    }

    return (int32_t)rc;
}
