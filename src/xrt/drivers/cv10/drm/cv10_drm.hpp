// SPDX-License-Identifier: GPL-3.0-or-later
/*!
 * @file
 * @brief  Read-only DRM connector / EDID discovery for the HUAWEI CV10.
 * @ingroup drv_cv10
 *
 * The CV10 appears as a DisplayPort sink whose EDID monitor-name descriptor
 * is "HUAWEIAV03". This module scans /sys/class/drm without needing a DRM
 * master and can read the currently active CRTC mode via libdrm.
 */
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace cv10 {

inline constexpr const char *kDrmProduct = "HUAWEIAV03";
inline constexpr int kDrmNativeWidth = 3200;
inline constexpr int kDrmNativeHeight = 1600;

/*! One display mode (from EDID DTD or active CRTC). */
struct DrmMode
{
	int width = 0;
	int height = 0;
	double refresh_hz = 0.0;
};

/*! Information about one DRM connector directory (/sys/class/drm/cardN-XXX). */
struct DrmConnector
{
	std::string sysfs_name;  //!< e.g. "card1-DP-1"
	std::string card;        //!< e.g. "card1"
	std::string connector;   //!< e.g. "DP-1"
	std::string status;      //!< "connected" / "disconnected" / ...
	bool connected = false;
	bool has_edid = false;
	std::string edid_product;
	std::vector<DrmMode> modes;
	int sysfs_mode_count = 0;
	bool has_sysfs_native = false;
};

/*! Human-readable one-line connector summary for driver logs. */
std::string
describeDrmConnector(const DrmConnector &connector);

/*! Scans /sys/class/drm connector directories. */
std::vector<DrmConnector>
scanDrm();

/*!
 * Finds a connector whose EDID product name is HUAWEIAV03 (prefers connected).
 */
std::optional<DrmConnector>
findCv10();

/*!
 * Reads the currently active CRTC mode of @p conn via libdrm.
 * Returns std::nullopt if unavailable (no CRTC, no libdrm, no permission).
 */
std::optional<DrmMode>
readCurrentMode(const DrmConnector &conn);

} // namespace cv10
