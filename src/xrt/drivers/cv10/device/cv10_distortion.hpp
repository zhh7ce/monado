// SPDX-License-Identifier: GPL-3.0-or-later
/*!
 * @file
 * @brief  CV10 optical parameters and RGB radial distortion.
 * @ingroup drv_cv10
 *
 * Ported from Android cv10_device.c. One panel pixel is 24 um.
 */
#pragma once

#include "xrt/xrt_defines.h"

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace cv10 {

inline constexpr float kEyePanelMeters = 0.0384f;
inline constexpr float kFovDegrees = 95.0f;
inline constexpr float kChartWidth = 0.86f;
inline constexpr float kChartHeight = (0.86f / 1.5f);
inline constexpr int kCalibrationMaxBytes = 1024;
inline constexpr int kCalibrationMaxOffset = 80;
inline constexpr std::string_view kCalibrationHeader = "CV10-CALIBRATION/1";

struct EyeCalibration
{
	int side = 0; //!< 0 = no control-point correction, 3 or 5 = grid size.
	std::array<int32_t, 50> offsets{};
};

/*! Reads a .cv10 calibration file (<= 1024 bytes) and parses it. */
bool
loadCalibrationFile(const std::string &path, EyeCalibration &out);

xrt_vec2
correctEyeUv(const EyeCalibration &cal, uint32_t view, xrt_vec2 uv);

void
sampleDistortion(const EyeCalibration &cal,
                 uint32_t view,
                 float u,
                 float v,
                 float angle_right,
                 xrt_uv_triplet &out);

} // namespace cv10
