/**
 * @file    usb_device.h
 * @brief   USB device bring-up (descriptors, CDC ACM function, enable).
 */

#ifndef USB_DEVICE_H
#define USB_DEVICE_H

#include <stdint.h>

/**
 * @brief  Register the CDC ACM function and enable the USB device.
 * @return 0, or a negative errno from the USB device stack.
 */
int32_t usb_device_start(void);

#endif /* USB_DEVICE_H */
