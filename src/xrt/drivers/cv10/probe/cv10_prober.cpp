// SPDX-License-Identifier: GPL-3.0-or-later
/*!
 * @file
 * @brief  CV10 auto-prober: presence checks and HMD creation for Monado.
 * @ingroup drv_cv10
 *
 * Implements cv10_create_auto_prober() declared in cv10_interface.h. It asks
 * the usb module whether the device is present (Usb::devicePresent()), the
 * drm module for the HUAWEIAV03 connector (findCv10()), then creates the HMD
 * through cv10_device_create().
 */
#include "cv10_interface.h"

#include "cv10_drm.hpp"
#include "cv10_usb.hpp"

#include "util/u_logging.h"
#include "xrt/xrt_device.h"
#include "xrt/xrt_prober.h"

#include <new>

namespace cv10 {
namespace {

void
proberDestroy(xrt_auto_prober *p)
{
	delete p;
}

int
proberProbe(xrt_auto_prober *, cJSON *, bool no_hmds, xrt_prober *, xrt_device **out_xdevs)
{
	if (no_hmds) {
		return 0;
	}

	const bool usb = Usb::devicePresent();
	const auto connector = findCv10();
	if (!usb) {
		if (connector) {
			U_LOG_W("CV10: DRM connector %s (HUAWEIAV03) present but USB 12d1:107e not found",
			        connector->sysfs_name.c_str());
		}
		return 0;
	}
	if (!connector) {
		U_LOG_W("CV10: USB 12d1:107e present but DRM connector HUAWEIAV03 not found (display backend may fail)");
	} else {
		U_LOG_I("CV10: %s", describeDrmConnector(*connector).c_str());
	}

	xrt_device *xdev = cv10_device_create();
	if (xdev == nullptr) {
		return 0;
	}
	out_xdevs[0] = xdev;
	return 1;
}

} // namespace

xrt_auto_prober *
createAutoProber()
{
	auto *ap = new (std::nothrow) xrt_auto_prober{};
	if (ap == nullptr) {
		return nullptr;
	}
	ap->name = "CV10 HMD Auto-Prober";
	ap->destroy = proberDestroy;
	ap->lelo_dallas_autoprobe = proberProbe;
	return ap;
}

} // namespace cv10

extern "C" xrt_auto_prober *
cv10_create_auto_prober(void)
{
	return cv10::createAutoProber();
}
