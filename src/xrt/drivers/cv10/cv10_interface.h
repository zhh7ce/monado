// SPDX-License-Identifier: GPL-3.0-or-later
/*!
 * @file
 * @brief  Interface to @ref drv_cv10.
 * @ingroup drv_cv10
 */

#pragma once

#include "xrt/xrt_compiler.h"

#ifdef __cplusplus
extern "C" {
#endif

/*!
 * @defgroup drv_cv10 HUAWEI VR Glass CV10 driver
 * @ingroup drv
 *
 * @brief Driver for the HUAWEI VR Glass CV10 HMD.
 *
 * The headset is a DisplayPort sink plus USB device 12d1:107e (HUAWEI GLASS
 * HID). This driver provides the 3DoF HMD from the USB IMU, wear sensor,
 * optical/view parameters and the PCUI panel control channel.
 */

/* USB VID/PID (12d1:107e) are owned by the usb module. */

struct xrt_auto_prober;
struct xrt_device;

/*!
 * Create the CV10 HMD device (implemented in device/cv10_device.cpp).
 *
 * @ingroup drv_cv10
 * @returns NULL if the device cannot be opened.
 */
struct xrt_device *
cv10_device_create(void);

/*!
 * Create a probe for CV10 devices (implemented in probe/cv10_prober.cpp).
 *
 * @ingroup drv_cv10
 * @relates xrt_auto_prober
 */
struct xrt_auto_prober *
cv10_create_auto_prober(void);

/*!
 * @dir drivers/cv10
 *
 * @brief @ref drv_cv10 files.
 */

#ifdef __cplusplus
}
#endif
